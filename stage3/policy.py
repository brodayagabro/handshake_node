"""Stage 3 inference and a single measured-pose return."""
import hashlib
from pathlib import Path

import mujoco
import numpy as np
import torch

from envs.g1b_handshake_stage3_env import G1BHandshakeStage3Env
from arm_sdk import DT, command

ROOT = Path(__file__).resolve().parent
WEIGHTS = ROOT / 'g1b_stage3_actor.ts'
SHA256 = '94a5b5435dc3b3ffa88cc3f92bcae48f3a4f7f398ca561e1068900fb0d09e808'


def load_actor():
    if hashlib.sha256(WEIGHTS.read_bytes()).hexdigest() != SHA256:
        raise ValueError("Unexpected Stage 3 actor file")
    torch.set_num_threads(1)
    return torch.jit.load(str(WEIGHTS), map_location='cpu').eval()


@torch.inference_mode()
def predict(net, obs):
    if obs.shape != (35,) or not np.isfinite(obs).all():
        raise ValueError('Invalid Stage 3 observation')
    action = net(torch.from_numpy(obs)[None]).numpy()
    if action.shape != (1, 7) or not np.isfinite(action).all():
        raise ValueError('Invalid Stage 3 action')
    return action[0]


# Unitree G1 arm7, PR mode. FK uses the waist and right arm only.
MOTORS = [12, 13, 14, 22, 23, 24, 25, 26, 27, 28]
JOINTS = ['waist_yaw', 'waist_roll', 'waist_pitch', 'right_shoulder_pitch',
          'right_shoulder_roll', 'right_shoulder_yaw', 'right_elbow',
          'right_wrist_roll', 'right_wrist_pitch', 'right_wrist_yaw']


class Stage3:
    def __init__(self):
        self.env = G1BHandshakeStage3Env()
        self.env.reset(seed=0)
        joints = [self.env.model.joint(f'g1b_{name}_joint') for name in JOINTS]
        self.qids = [int(j.qposadr[0]) for j in joints]
        self.vids = [int(j.dofadr[0]) for j in joints]
        np.testing.assert_array_equal(self.qids[3:], self.env.qpos_ids)
        self.net = load_actor()
        pelvis = self.env.data.body('g1b_pelvis')
        self.pelvis_rotation = pelvis.xmat.reshape(3, 3).copy()
        self.default_target = self.pelvis_rotation.T @ (
            self.env.data.geom_xpos[self.env.a_geom] - pelvis.xpos)
        self.mount_origin = self.env.model.body('g1a_mount').pos.copy()

    def set_target(self, xyz):
        """Place the virtual partner's palm in G1-B pelvis coordinates, in metres."""
        xyz = np.asarray(xyz, dtype=np.float64)
        if xyz.shape != (3,) or not np.isfinite(xyz).all():
            raise ValueError('Для --target нужны три конечных числа в метрах')
        # Translate the partner from the original scene pose. Keep its rotation
        # and the seven reference angles of the policy unchanged.
        e = self.env
        shift = self.pelvis_rotation @ (xyz - self.default_target)
        e.model.body('g1a_mount').pos[:] = self.mount_origin + shift
        mujoco.mj_forward(e.model, e.data)

    def observation(self, msg):
        state = np.array([(msg.motor_state[i].q, msg.motor_state[i].dq) for i in MOTORS])
        if not np.isfinite(state).all():
            raise ValueError('Invalid policy feedback')
        self.env.data.qpos[self.qids] = state[:, 0]
        self.env.data.qvel[self.vids] = state[:, 1]
        return self.env._observation()


RAMP = 1.5
HOME_HOLD = 1.5
RETURN = 2.


def smoothstep(t):
    t = min(1., max(0., t))
    return t*t*(3.-2.*t)


class Cycle:
    """Stage 3 controls the approach. Other phases follow the JSON player."""
    def __init__(self, env, initial):
        self.env = env
        self.home = initial[12:29].copy()
        self.target = self.home.copy()
        self.weight = 0.
        self.return_reason = None
        self.transition('ramp')
        env.home = self.home[10:].copy()
        env.return_target = env.home.copy()
        env.phase = 0
        env.hold_count = 0

    def transition(self, phase):
        self.phase = phase
        self.frame = 0

    def finish(self, reason):
        if self.phase == 'ramp':
            # No approach yet. Keep the last blended pose at partial weight.
            self.return_reason = reason
            self.transition('release')
        elif self.phase in ('approach', 'hold'):
            self.return_reason = reason
            self.return_start = self.target.copy()
            self.env.phase = 2
            self.transition('return')

    def approach(self, obs, infer):
        # _palm_state returns position, rotation, then the four arguments
        # of _handshake_reached. Contact here is with the virtual partner.
        e = self.env
        if e._handshake_reached(*e._palm_state()[2:]):
            self.env.phase = 1
            self.transition('hold')
            return
        if self.frame > e.APPROACH_LIMIT:
            self.finish('approach_timeout')
            return

        # Same incremental position target as G1BHandshakeStage3Env.step.
        # Integrate from the last command, not the measured joint position.
        action = np.asarray(infer(obs), dtype=np.float64)
        if action.shape != (7,) or not np.isfinite(action).all():
            raise ValueError('Invalid Stage 3 action')
        delta = np.clip(action, -1., 1.) * e.max_action_step
        max_delta = e.APPROACH_TARGET_SPEED * DT
        delta = np.clip(delta, -max_delta, max_delta)
        self.target[10:] = np.clip(self.target[10:] + delta, e.lower, e.upper)

    def step(self, q=None, obs=None, infer=None):
        self.frame += 1
        elapsed = self.frame * DT
        if self.phase == 'ramp':
            self.weight = min(1., elapsed / RAMP)
            blend = smoothstep(self.weight)
            self.target[3:] = (1.-blend) * q[15:29] + blend * self.home[3:]
            if elapsed >= RAMP:
                self.transition('approach')
        elif self.phase == 'approach':
            if np.shape(obs) != (35,) or not np.isfinite(obs).all():
                raise ValueError('Invalid Stage 3 observation')
            self.approach(obs, infer)
        elif self.phase == 'hold':
            self.env.hold_count += 1
            if self.env.hold_count >= self.env.HOLD_STEPS:
                self.finish('hold_complete')
        elif self.phase == 'return':
            self.target = self.return_start + smoothstep(elapsed / RETURN) * (self.home - self.return_start)
            if elapsed >= RETURN:
                self.target = self.home.copy()
                self.transition('home_hold')
        elif self.phase == 'home_hold':
            if elapsed >= HOME_HOLD:
                self.transition('release')
        elif self.phase == 'release':
            self.weight = max(0., self.weight - DT / RAMP)
            if self.weight < 1e-10:
                self.weight = 0.
                self.transition('done')
        else:
            raise RuntimeError(f'Unexpected phase {self.phase}')
        return command(self.target, self.weight)

"""Offline plant from the Stage 3 regression test. No Unitree DDS channels."""
import mujoco
import numpy as np
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_

from arm_sdk import CRC32, KD, KP
from envs.g1b_handshake_stage3_env import G1BHandshakeStage3Env
from run import Feedback, cycle


class VirtualArm:
    def __init__(self):
        plant = self.plant = G1BHandshakeStage3Env()
        plant.reset(seed=0)
        # Only the observation scene contains a virtual partner.
        plant.model.opt.disableflags |= int(mujoco.mjtDisableBit.mjDSBL_CONTACT)
        plant.model.dof_damping[plant.dof_ids] += np.array(KD[10:])
        plant.data.qpos[:] = plant.base_qpos
        self.initial = np.deg2rad(list(plant.STANDARD_BODY_POSE_DEG.values()))
        self.msg = unitree_hg_msg_dds__LowState_()
        for motor, angle in zip(self.msg.motor_state, self.initial):
            motor.q = float(angle)

    def Read(self, timeout):
        self.msg.crc = CRC32.Crc(self.msg)
        return self.msg

    def Write(self, cmd, timeout):
        if cmd.crc != CRC32.Crc(cmd):
            raise ValueError('Bad command CRC')
        plant = self.plant
        d = plant.data
        target = np.array([motor.q for motor in cmd.motor_cmd[22:29]])
        for _ in range(plant.frame_skip):
            d.ctrl[plant.actuator_ids] = KP[10:] * (target - d.qpos[plant.qpos_ids])
            mujoco.mj_step(plant.model, d)
            plant._lock_non_arm()
        for motor, q, dq in zip(self.msg.motor_state[22:29],
                                d.qpos[plant.qpos_ids], d.qvel[plant.dof_ids]):
            motor.q, motor.dq = float(q), float(dq)
        return True


def run_simulation(model, stop_requested, on_phase):
    arm = VirtualArm()
    return cycle(Feedback(arm), model, arm, arm.initial, stop_requested, on_phase)

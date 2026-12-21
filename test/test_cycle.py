"""Offline regression tests. No DDS participant or live robot required."""
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_

import run
from arm_sdk import CRC32, DT
from simulation import VirtualArm
from envs.g1b_handshake_stage3_env import G1BHandshakeStage3Env
from policy import Cycle, Stage3, predict


class SimulatedArm:
    """Loop a command back into the next LowState with ideal tracking."""
    def __init__(self, q):
        self.msg = unitree_hg_msg_dds__LowState_()
        for motor, angle in zip(self.msg.motor_state, q):
            motor.q = float(angle)
        self.trace = []
        self.disconnect_at = None

    def Read(self, timeout):
        if len(self.trace) == self.disconnect_at:
            return None
        self.msg.crc = CRC32.Crc(self.msg)
        return self.msg

    def Write(self, cmd, timeout):
        if cmd.crc != CRC32.Crc(cmd):
            raise ValueError('Bad command CRC')
        self.trace.append([m.q for m in cmd.motor_cmd[12:30]])
        for m, target in zip(self.msg.motor_state[12:29], cmd.motor_cmd[12:29]):
            m.dq = (target.q - m.q) / DT
            m.q = target.q
        return True


@patch('run.time.sleep', lambda _: None)
class TestCycle(unittest.TestCase):
    def setUp(self):
        self.home = np.linspace(-.2, .2, 29)
        self.arm = SimulatedArm(self.home)
        self.state = run.Feedback(self.arm)
        env = SimpleNamespace(
            lower=np.full(7, -2.), upper=np.full(7, 2.),
            APPROACH_TARGET_SPEED=np.deg2rad(30.), max_action_step=.025,
            APPROACH_LIMIT=550, HOLD_STEPS=100,
            _palm_state=lambda: (None, None, .3, 0., 0., False),
            _handshake_reached=lambda *args: False,
        )
        obs = np.zeros(35)
        obs[23] = .3
        self.model = SimpleNamespace(env=env, observation=lambda msg: obs, net=None)

    def check_release(self):
        trace = np.array(self.arm.trace)
        self.assertAlmostEqual(trace[-1, -1], 0.)
        self.assertLessEqual(np.max(abs(np.diff(trace[:, -1]))), 1/75 + 1e-12)
        return trace

    def check_return(self):
        trace = self.check_release()
        start = trace[-251, :-1]
        t = np.arange(1, 101)[:, None] / 100
        expected = start + t*t*(3-2*t)*(self.home[12:] - start)
        np.testing.assert_allclose(trace[-250:-150, :-1], expected, atol=1e-12)
        np.testing.assert_allclose(trace[-150:, :-1], np.tile(self.home[12:], (150, 1)))
        np.testing.assert_allclose(trace[-250:-75, -1], 1.)
        np.testing.assert_allclose(trace[-75:, -1], np.arange(74, -1, -1)/75, atol=1e-12)

    def test_partner_target_is_absolute_and_only_changes_geometry(self):
        model = Stage3()
        e = model.env
        arm = SimulatedArm(np.deg2rad(list(e.STANDARD_BODY_POSE_DEG.values())))
        initial = model.observation(arm.msg)
        reference = e.target_arm.copy()
        orientation = e.data.geom_xmat[e.a_geom].copy()
        xyz = np.array([.456, -.068, .109])
        for _ in range(2):
            model.set_target(xyz)
            obs = model.observation(arm.msg)
            pelvis = e.data.body('g1b_pelvis')
            actual = pelvis.xmat.reshape(3, 3).T @ (e.data.geom_xpos[e.a_geom] - pelvis.xpos)
            np.testing.assert_allclose(actual, xyz, atol=1e-12, rtol=0.)
            np.testing.assert_array_equal(e.target_arm, reference)
            np.testing.assert_array_equal(e.data.geom_xmat[e.a_geom], orientation)
            fixed = np.r_[0:14, 17:23, 24:35]
            np.testing.assert_array_equal(obs[fixed], initial[fixed])
            self.assertFalse(np.allclose(obs[14:17], initial[14:17]))
            self.assertNotEqual(obs[23], initial[23])
            self.assertFalse(np.allclose(predict(model.net, obs), predict(model.net, initial)))
        model.set_target(model.default_target)
        np.testing.assert_array_equal(model.observation(arm.msg), initial)
        for bad in ([1., 2.], [0., np.nan, 0.], [0., 0., np.inf]):
            with self.assertRaises(ValueError):
                model.set_target(bad)

    def test_cancel_during_warmup_never_opens_writer(self):
        model = Stage3()
        model.set_target(run.DEFAULT_TARGET)
        with (patch('run.ChannelFactory') as factory, patch('run.ChannelPublisher') as publisher,
              patch('run.predict', wraps=predict) as infer):
            factory.return_value.CreateChannel.return_value.Read.side_effect = self.arm.Read
            reason = run.run_hardware(model, lambda: True, lambda _: None)
            self.assertEqual(reason, 'canceled')
            publisher.assert_not_called()
            self.assertTrue(infer.called)
            np.testing.assert_array_equal(infer.call_args.args[1], model.observation(self.arm.msg))

    def test_stage3_replay(self):
        # Replay an independent Gym episode as measured feedback. Compare all
        # network inputs and every incremental target before the contact switch.
        model = Stage3()
        ref = G1BHandshakeStage3Env()
        self.assertAlmostEqual(ref.model.opt.timestep * ref.frame_skip, DT)
        for seed in (0, 3, 4):
            with self.subTest(seed=seed):
                expected, _ = ref.reset(seed=seed)
                self.home = np.deg2rad(list(ref.STANDARD_BODY_POSE_DEG.values()))
                self.home[22:] = ref.data.qpos[ref.qpos_ids]
                arm = SimulatedArm(self.home)
                motion = Cycle(model.env, self.home)
                for _ in range(75):
                    motion.step(self.home)
                for _ in range(ref.APPROACH_LIMIT):
                    q = self.home.copy()
                    q[22:] = ref.data.qpos[ref.qpos_ids]
                    for m, angle, vel in zip(arm.msg.motor_state[22:29], q[22:], ref.data.qvel[ref.dof_ids]):
                        m.q, m.dq = float(angle), float(vel)
                    obs = model.observation(arm.msg)
                    if ref.phase == 1:
                        motion.step(q, obs)
                        break
                    np.testing.assert_array_equal(obs, expected)
                    cmd = motion.step(q, obs, lambda x: predict(model.net, x))
                    expected, *_ = ref.step(predict(model.net, expected))
                    if ref.phase == 0:
                        np.testing.assert_allclose([m.q for m in cmd.motor_cmd[22:29]],
                                                   ref.desired_arm, atol=1e-12, rtol=0.)
                self.assertEqual(motion.phase, 'hold')

    def test_mujoco_arm_without_partner_forces(self):
        model = Stage3()
        self.assertEqual(run.DEFAULT_TARGET, (0.446, -0.048, 0.089))
        model.set_target(run.DEFAULT_TARGET)
        arm = VirtualArm()
        self.home = arm.initial
        self.arm = SimulatedArm(self.home)
        phases = []

        def write(cmd, timeout):
            self.arm.Write(cmd, timeout)
            return arm.Write(cmd, timeout)

        with patch('run.ChannelFactory') as factory, patch('run.ChannelPublisher') as publisher:
            reason = run.cycle(run.Feedback(arm), model, SimpleNamespace(Write=write),
                               self.home, on_phase=phases.append)
            factory.assert_not_called()
            publisher.assert_not_called()
        self.assertEqual(reason, 'hold_complete')
        self.assertEqual(phases, ['ramp', 'approach', 'hold', 'return', 'home_hold', 'release', 'done'])
        self.check_return()

    def test_hold_and_return_timing(self):
        self.model.env._handshake_reached = lambda *args: len(self.arm.trace) >= 120
        with patch('run.predict', return_value=np.full(7, .2)):
            run.cycle(self.state, self.model, self.arm, self.home)
        self.check_return()
        trace = np.array(self.arm.trace)
        np.testing.assert_allclose(trace[:75, -1], np.arange(1, 76)/75)
        np.testing.assert_allclose(trace[:, :10], np.tile(self.home[12:22], (len(trace), 1)))
        np.testing.assert_allclose(trace[119, 10:17], self.home[22:] + 45 * .2 * .025)

    def test_no_contact_returns_without_success(self):
        self.model.env.APPROACH_LIMIT = 40
        with patch('run.predict', return_value=np.ones(7)) as infer:
            reason = run.cycle(self.state, self.model, self.arm, self.home)
            self.assertEqual(reason, 'approach_timeout')
        self.assertEqual(infer.call_count, 40)
        self.check_return()

    def test_hold_preserves_setpoint_with_tracking_error(self):
        motion = Cycle(self.model.env, self.home)
        for _ in range(75):
            motion.step(self.home)
        motion.target[10:] += .05
        before = motion.target.copy()
        self.model.env._handshake_reached = lambda *args: True
        motion.step(self.home, np.zeros(35))
        self.assertEqual(motion.phase, 'hold')
        for _ in range(100):
            motion.step(self.home)
            np.testing.assert_array_equal(motion.target, before)

    def test_interrupt_during_ramp(self):
        reason = run.cycle(self.state, self.model, self.arm, self.home,
                           stop_requested=lambda: len(self.arm.trace) >= 17)
        self.assertEqual(reason, 'canceled')
        trace = self.check_release()
        self.assertEqual(len(trace), 34)
        self.assertAlmostEqual(trace[:, -1].max(), 17/75)

    def test_interrupt_during_approach(self):
        with patch('run.predict', return_value=np.ones(7)):
            reason = run.cycle(self.state, self.model, self.arm, self.home,
                               stop_requested=lambda: len(self.arm.trace) >= 135)
        self.assertEqual(reason, 'canceled')
        self.check_return()

    def test_inference_error(self):
        with patch('run.predict', side_effect=[np.ones(7)]*50 + [ValueError('bad actor')]):
            with self.assertRaisesRegex(ValueError, 'bad actor'):
                run.cycle(self.state, self.model, self.arm, self.home)
        self.check_return()

    def test_feedback_loss(self):
        self.arm.disconnect_at = 135
        with patch('run.predict', return_value=np.ones(7)), self.assertRaises(RuntimeError):
            run.cycle(self.state, self.model, self.arm, self.home)
        trace = self.check_release()
        np.testing.assert_allclose(trace[-75:, :-1], np.tile(trace[-76, :-1], (75, 1)))

    def test_other_writer(self):
        self.state.other_writer(None)
        with self.assertRaises(RuntimeError):
            run.cycle(self.state, self.model, self.arm, self.home)
        self.assertFalse(self.arm.trace)

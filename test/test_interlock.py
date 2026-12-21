"""Check the robot-mode action gate without starting ROS or the Unitree SDK."""
from concurrent.futures import Future
from threading import Event, Lock
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from g1_interfaces.action import ExecuteMotion
from g1_interfaces.srv import ReserveArm
from handshake_node import HandshakeNode


class TestInterlock(unittest.TestCase):
    def setUp(self):
        self.node = SimpleNamespace(
            dry_run=False, standalone=False, busy=Lock(), stopping=Event(), tracker=Mock(), model=Mock(),
            get_node_names=Mock(return_value=['tracker']), get_logger=Mock())
        self.node.check_control = lambda rid: HandshakeNode.check_control(self.node, rid)
        self.goal = Mock(is_cancel_requested=False)
        self.goal.request = ExecuteMotion.Goal(motion_name='handshake', reservation_id='test')
        self.reply = Future()
        self.node.tracker.call_async.return_value = self.reply

    def execute(self):
        self.assertEqual(HandshakeNode.accept_goal(self.node, self.goal.request).name, 'ACCEPT')
        with patch('handshake_node.run_hardware', return_value='hold_complete') as motion:
            result = HandshakeNode.execute(self.node, self.goal)
        self.assertFalse(self.node.busy.locked())
        return result, motion

    def test_simulation_id_is_rejected(self):
        self.goal.request.reservation_id = 'simulation'
        for standalone in (False, True):
            self.node.standalone = standalone
            self.assertEqual(HandshakeNode.accept_goal(self.node, self.goal.request).name, 'REJECT')

    def test_standalone_without_tracker_runs_one_cycle(self):
        self.node.standalone = True
        self.node.get_node_names.return_value = []
        self.node.tracker.service_is_ready.return_value = False
        result, motion = self.execute()
        self.node.tracker.call_async.assert_not_called()
        motion.assert_called_once()
        self.assertEqual(result.status, 'completed')
        self.assertTrue(result.success)

    def test_standalone_rejects_a_visible_tracker(self):
        self.node.standalone = True
        self.node.tracker.service_is_ready.return_value = True
        result, motion = self.execute()
        self.assertEqual(result.status, 'controller_unavailable')
        motion.assert_not_called()
        self.node.tracker.call_async.assert_not_called()

    def test_missing_tracker_or_mock_blocks_hardware(self):
        for available in (False, True):
            self.node.tracker.service_is_ready.return_value = available
            self.node.get_node_names.return_value = ['mock_tracker'] if available else []
            result, motion = self.execute()
            self.assertEqual(result.status, 'controller_unavailable')
            motion.assert_not_called()
        self.node.tracker.call_async.assert_not_called()

    def test_tracker_refuses(self):
        self.reply.set_result(ReserveArm.Response(success=False))
        result, motion = self.execute()
        self.assertEqual(result.status, 'tracking_priority')
        motion.assert_not_called()

    def test_matching_reservation_runs_one_cycle(self):
        self.reply.set_result(ReserveArm.Response(success=True))
        result, motion = self.execute()
        self.node.tracker.call_async.assert_called_once_with(
            ReserveArm.Request(reservation_id='test', acquire=True))
        motion.assert_called_once()
        self.assertTrue(result.success)
        self.assertEqual(result.status, 'completed')
        self.goal.succeed.assert_called_once()

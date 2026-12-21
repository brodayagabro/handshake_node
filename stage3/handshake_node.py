"""One ExecuteMotion goal runs one fixed-target Stage 3 handshake."""
import signal
import time
from threading import Event, Lock

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rcl_interfaces.msg import ParameterDescriptor

from g1_interfaces.action import ExecuteMotion
from g1_interfaces.srv import ReserveArm

from policy import Stage3
from run import DEFAULT_TARGET, run_hardware
from simulation import run_simulation


def finish(goal, status, message=''):
    success = status in ('completed', 'simulated')
    if status == 'canceled':
        goal.canceled()
    elif success:
        goal.succeed()
    else:
        goal.abort()
    return ExecuteMotion.Result(success=success, status=status,
                                code=0 if success else -1, message=message)


class HandshakeNode(Node):
    def __init__(self):
        super().__init__('handshake_node')
        self.dry_run = self.declare_parameter(
            'dry_run', True, ParameterDescriptor(read_only=True)).value
        self.standalone = self.declare_parameter(
            'standalone', False, ParameterDescriptor(read_only=True)).value
        self.busy = Lock()
        self.stopping = Event()
        self.model = Stage3()
        self.model.set_target(DEFAULT_TARGET)
        group = ReentrantCallbackGroup()
        self.tracker = self.create_client(
            ReserveArm, '/loco/reserve_arm', callback_group=group)
        # Resolve the action prefix before Humble creates its internal services.
        action_name = self.resolve_topic_name('/arm_control/execute_motion')
        self.server = ActionServer(
            self, ExecuteMotion, action_name, self.execute,
            goal_callback=self.accept_goal,
            cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        if self.standalone and not self.dry_run:
            self.get_logger().warning(
                'Standalone hardware mode: no tracker handoff. Keep G1 stationary '
                'and stop other motion controllers before sending a goal.')
        self.get_logger().info(f'Ready: dry_run={self.dry_run}, standalone={self.standalone}, '
                               f'target={DEFAULT_TARGET}')

    def accept_goal(self, goal):
        if (self.stopping.is_set() or goal.motion_name != 'handshake'
                or not goal.reservation_id.strip()
                or (not self.dry_run and goal.reservation_id == 'simulation')
                or not self.busy.acquire(blocking=False)):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def check_control(self, reservation_id):
        if not self.dry_run and 'mock_tracker' in self.get_node_names():
            return 'controller_unavailable', 'Mock tracker present in hardware mode'
        if self.standalone:
            # Discovery only. Never issue an acquire or release in standalone mode.
            if not self.dry_run and self.tracker.service_is_ready():
                return 'controller_unavailable', 'ReserveArm detected, use standalone:=false'
            return None

        # MainLogic owns the reservation. Re-acquiring the same ID is idempotent.
        if not self.tracker.service_is_ready():
            return 'controller_unavailable', 'ReserveArm service unavailable'
        ready = Event()
        request = ReserveArm.Request(reservation_id=reservation_id, acquire=True)
        future = self.tracker.call_async(request)
        future.add_done_callback(lambda _: ready.set())
        if not ready.wait(4.0):
            self.tracker.remove_pending_request(future)
            return 'unconfirmed', 'ReserveArm timeout, check reservation'
        reply = future.result()
        if not reply.success:
            return 'tracking_priority', reply.message
        return None

    def execute(self, goal):
        def stop_requested():
            return self.stopping.is_set() or goal.is_cancel_requested

        def on_phase(phase):
            try:
                goal.publish_feedback(ExecuteMotion.Feedback(status=phase))
            except Exception:
                # A ROS failure must not interrupt the return/release sequence.
                self.stopping.set()

        try:
            rid = goal.request.reservation_id
            # This offline test ID never contacts a tracker or Unitree DDS.
            if not stop_requested() and not (self.dry_run and rid == 'simulation'):
                failure = self.check_control(rid)
                if failure:
                    return finish(goal, *failure)
            reason = 'stopped'
            if not stop_requested():
                runner = run_simulation if self.dry_run else run_hardware
                reason = runner(self.model, stop_requested, on_phase)
            if goal.is_cancel_requested:
                return finish(goal, 'canceled', 'Cycle stopped')
            if self.stopping.is_set():
                return finish(goal, 'stopped', 'Server shutting down')
            if reason != 'hold_complete':
                return finish(goal, reason, 'Stage 3 did not complete the hold')
            if self.dry_run:
                return finish(goal, 'simulated', 'MuJoCo cycle complete, no hardware command')
            return finish(goal, 'completed', 'Cycle complete, zero weight sent')
        except Exception as exc:
            self.get_logger().error(str(exc))
            return finish(goal, 'unconfirmed', str(exc))
        finally:
            self.busy.release()


def main(args=None):
    # Keep ROS alive until the controller finishes returning and fading weight.
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = HandshakeNode()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: node.stopping.set())
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        while not node.stopping.is_set() or node.busy.locked():
            executor.spin_once(timeout_sec=0.1)
        # Humble queues the GetResult response after execute() returns.
        # Keep servicing the executor briefly before destroying the action.
        deadline = time.monotonic() + 0.5
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.05)
    finally:
        node.stopping.set()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

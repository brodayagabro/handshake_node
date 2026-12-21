"""Run against the installed package in a dedicated local ROS domain."""
import os
from pathlib import Path
import signal
import subprocess
import time

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import SetBool

from g1_control.nodes.mock_tracker_node import MockTrackerNode
from g1_interfaces.action import ExecuteMotion
from g1_interfaces.srv import ReserveArm


def main():
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '89':
        raise RuntimeError('Use test/run.sh in an isolated test domain')
    # Never route a test goal to the production action name.
    prefix = f'/test_handshake_{os.getpid()}'
    remaps = ['--ros-args', '-r', '/arm_control/execute_motion:=' + prefix + '/motion',
              '-r', '/loco/reserve_arm:=' + prefix + '/reserve',
              '-r', '/loco/mock_tracking:=' + prefix + '/tracking']
    rclpy.init(args=remaps)
    client = rclpy.create_node('test_handshake')
    tracker = MockTrackerNode()
    executor = SingleThreadedExecutor()
    executor.add_node(tracker)
    executor.add_node(client)
    action = ActionClient(client, ExecuteMotion, prefix + '/motion')
    tracking = client.create_client(SetBool, '/loco/mock_tracking')
    reserve = client.create_client(ReserveArm, '/loco/reserve_arm')
    exe = Path(get_package_prefix('handshake_node')) / 'lib/handshake_node/arm_control'
    phases = []

    def wait(future, timeout=12):
        executor.spin_until_future_complete(future, timeout_sec=timeout)
        assert future.done(), 'ROS response timed out'
        return future.result()

    def send(rid='check', name='handshake'):
        goal = ExecuteMotion.Goal(motion_name=name, reservation_id=rid)
        return wait(action.send_goal_async(goal, lambda msg: phases.append(msg.feedback.status)))

    def until(phase):
        deadline = time.monotonic() + 10
        while phase not in phases:
            assert time.monotonic() < deadline, phases
            executor.spin_once(timeout_sec=0.1)

    def release():
        assert wait(reserve.call_async(ReserveArm.Request(
            reservation_id='check', acquire=False))).success

    server = subprocess.Popen([str(exe), *remaps, '-p', 'dry_run:=true'])
    try:
        assert action.wait_for_server(timeout_sec=25)
        assert tracking.wait_for_service(timeout_sec=5)
        assert reserve.wait_for_service(timeout_sec=5)
        assert not send(name='wave_under_head').accepted
        assert not send(rid='').accepted
        assert wait(tracking.call_async(SetBool.Request(data=True))).success
        busy = wait(send().get_result_async())
        assert busy.status == GoalStatus.STATUS_ABORTED, busy
        assert busy.result.status == 'tracking_priority', busy
        assert not phases
        print('OK: rejected invalid goals and respected tracker priority')

        assert wait(tracking.call_async(SetBool.Request(data=False))).success
        assert wait(reserve.call_async(ReserveArm.Request(
            reservation_id='check', acquire=True))).success
        goal = send()
        until('hold')
        assert not send(rid='other').accepted
        assert wait(goal.cancel_goal_async()).goals_canceling
        canceled = wait(goal.get_result_async())
        assert canceled.status == GoalStatus.STATUS_CANCELED, canceled
        assert canceled.result.status == 'canceled' and not canceled.result.success
        assert phases == ['ramp', 'approach', 'hold', 'return', 'home_hold', 'release', 'done'], phases
        assert tracker.reservation.owner == 'check'
        release()
        print('OK: one goal at a time, canceled after return and release')

        phases.clear()
        result = wait(send().get_result_async(), timeout=30)
        assert result.status == GoalStatus.STATUS_SUCCEEDED, result
        assert result.result.success and result.result.status == 'simulated'
        assert phases == ['ramp', 'approach', 'hold', 'return', 'home_hold', 'release', 'done'], phases
        release()
        print('OK: same server completed a new goal', phases)

        phases.clear()
        goal = send(rid='simulation')
        until('approach')
        server.send_signal(signal.SIGINT)
        stopped = wait(goal.get_result_async())
        assert stopped.status == GoalStatus.STATUS_ABORTED and stopped.result.status == 'stopped', stopped
        assert phases[-4:] == ['return', 'home_hold', 'release', 'done'], phases
        assert server.wait(timeout=10) == 0
        print('OK: SIGINT returned and released before server exit')

        phases.clear()
        # A normal request ID must work without the special simulation ID or a tracker.
        endpoint = prefix + '/standalone'
        action.destroy()
        action = ActionClient(client, ExecuteMotion, endpoint)
        server = subprocess.Popen([
            str(exe), '--ros-args', '-p', 'dry_run:=true', '-p', 'standalone:=true',
            '-r', '/arm_control/execute_motion:=' + endpoint,
            '-r', '/loco/reserve_arm:=' + prefix + '/no_tracker'])
        assert action.wait_for_server(timeout_sec=25)
        standalone = wait(send(rid='handshake-standalone').get_result_async(), timeout=30)
        assert standalone.status == GoalStatus.STATUS_SUCCEEDED, standalone
        assert standalone.result.success and standalone.result.status == 'simulated'
        assert phases == ['ramp', 'approach', 'hold', 'return', 'home_hold', 'release', 'done'], phases
        assert not tracker.reservation.owner
        print('OK: standalone, regular ID, no ReserveArm server', phases)
    finally:
        if server.poll() is None:
            server.terminate()
            server.wait(timeout=15)
        executor.shutdown()
        client.destroy_node()
        tracker.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

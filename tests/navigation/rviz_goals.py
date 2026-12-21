"""Exercise installed navigation controls on a dedicated local DDS domain."""
from pathlib import Path
import json
import os
import subprocess
import sys
import tempfile
import time
import rclpy
from geometry_msgs.msg import PoseStamped
from isolation import require_local_domain
from lifecycle_msgs.srv import GetState
from ros_interfaces.action import NavigateToPose
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.task import Future
from std_msgs.msg import Empty, String


def main():
    require_local_domain()
    script = Path(sys.argv[1] if len(sys.argv) > 1 else
                  'dist/sentry/share/sentry/ros/navigation_control.py').resolve()
    rclpy.init()
    node = rclpy.create_node('navigation_control_check')
    publisher = node.create_publisher(PoseStamped, '/sentry/rviz/goal_pose', 10)
    cancel = node.create_publisher(Empty, '/sentry/rviz/cancel', 10)
    status, pending, received, terminal = {}, {}, [], []
    node.create_subscription(String, '/sentry/navigation/status',
        lambda msg: status.update(json.loads(msg.data)),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def accept(request):
        received.append(request)
        if request.pose.pose.position.x == 50:
            time.sleep(.3)
        return GoalResponse.REJECT if request.pose.pose.position.x < 0 else GoalResponse.ACCEPT

    def queued(handle):
        assert not pending, 'Replacement sent before previous goal stopped'
        handle.test_result = Future()
        pending[bytes(handle.goal_id.uuid)] = handle
        handle.execute()

    async def execute(handle):
        return await handle.test_result

    def finish(handle, outcome):
        getattr(handle, outcome)()
        handle.test_result.set_result(NavigateToPose.Result())
        pending.pop(bytes(handle.goal_id.uuid))
        terminal.append(outcome)

    def cancellations():
        for handle in list(pending.values()):
            if handle.is_cancel_requested:
                finish(handle, 'canceled')

    timer = node.create_timer(.01, cancellations)
    server = lifecycle = process = None
    try:
        with tempfile.TemporaryFile(mode='w+') as log:
            def output():
                return os.pread(log.fileno(), os.fstat(log.fileno()).st_size, 0).decode()

            def until(condition):
                deadline = time.monotonic() + 8
                while not condition():
                    if process is not None and process.poll() is not None:
                        raise RuntimeError(output())
                    if time.monotonic() > deadline:
                        raise RuntimeError(f'Timed out: {status}\n{output()}')
                    rclpy.spin_once(node, timeout_sec=.01)

            deadline = time.monotonic() + .5
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            if publisher.get_subscription_count() or node.count_services('/navigate_to_pose/_action/send_goal'):
                raise RuntimeError('DDS domain already in use')
            process = subprocess.Popen([sys.executable, str(script), '--ros-args', '-p', 'use_sim_time:=true'],
                                       stdout=log, stderr=subprocess.STDOUT)
            until(lambda: publisher.get_subscription_count() == 1 and status.get('executor') == 'unavailable')

            def publish(x, frame='map'):
                pose = PoseStamped()
                pose.header.frame_id = frame
                pose.pose.position.x = float(x)
                pose.pose.position.y = 2.5
                pose.pose.orientation.w = 1.
                publisher.publish(pose)
                return pose

            publish(99)
            until(lambda: 'not queued' in status.get('message', ''))
            server = ActionServer(node, NavigateToPose, '/navigate_to_pose', execute,
                goal_callback=accept, handle_accepted_callback=queued,
                cancel_callback=lambda _: CancelResponse.ACCEPT)

            def lifecycle_state(_request, response):
                response.current_state.id = 3
                response.current_state.label = 'active'
                return response

            lifecycle = node.create_service(GetState, '/nav_executor/get_state', lifecycle_state)
            until(lambda: status.get('connected') and status.get('executor') == 'active')
            publish(1, 'odom')
            until(lambda: 'Goal rejected' in status.get('message', ''))
            assert not received
            publish(-1)
            until(lambda: status.get('state') == 'rejected')
            for i in range(25):
                pose = publish(i)
                until(lambda: len(received) == i+2 and status.get('state') == 'executing'
                      and status.get('goal', {}).get('x') == i)
                assert received[-1].pose == pose
            handle = next(iter(pending.values()))
            handle.publish_feedback(NavigateToPose.Feedback(distance_remaining=3.25))
            until(lambda: status.get('distance_remaining') == 3.25)
            finish(handle, 'succeed')
            until(lambda: status.get('state') == 'succeeded')
            assert terminal == ['canceled']*24 + ['succeed'], terminal
            assert status['result']['status'] == 4
            publish(50)
            until(lambda: status.get('state') == 'sending')
            cancel.publish(Empty())
            until(lambda: status.get('state') == 'canceled')
            assert not pending and not status['can_cancel']
            publish(60)
            until(lambda: status.get('state') == 'executing')
            finish(next(iter(pending.values())), 'abort')
            until(lambda: status.get('state') == 'failed')
            assert status['result']['status'] == 6
            lifecycle.destroy()
            lifecycle = None
            until(lambda: status.get('executor') == 'unavailable')
            server.destroy()
            server = None
            until(lambda: status.get('connected') is False)
            for error in ('Traceback', 'unexpected goal response', 'unexpected result response'):
                assert error not in output(), output()
            print('PASS: lifecycle/disconnect, validation/rejection, 24 serial replacements, feedback, '
                  'success/failure, cancellation before acceptance; simulation clock paused')
    finally:
        if process is not None:
            process.terminate()
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        if server is not None:
            server.destroy()
        if lifecycle is not None:
            lifecycle.destroy()
        node.destroy_timer(timer)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

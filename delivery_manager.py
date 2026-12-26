#!/usr/bin/env python3
"""Execute a simulated delivery between the marked stations using Nav2 Humble.

Run after office_final.launch.py and navigation_final.launch.py.
This script does not reset AMCL, publish cmd_vel, or alter Nav2 configuration.
"""
import argparse
import json
import math
import sys
import time

from delivery_logic import (DROPOFFS, PICKUPS, RETURNS, Mission, Outcome, Result,
                            run_mission)


def positive(value):
    number = float(value)
    if not math.isfinite(number) or number <= 0:
        raise argparse.ArgumentTypeError('must be a positive finite number')
    return number


def nonnegative(value):
    number = float(value)
    if not math.isfinite(number) or number < 0:
        raise argparse.ArgumentTypeError('must be a nonnegative finite number')
    return number


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--list', action='store_true', help='list stations without starting ROS')
    parser.add_argument('--pickup', choices=PICKUPS, default='printing')
    parser.add_argument('--dropoff', '--destination', dest='dropoff',
                        choices=DROPOFFS, default='admin')
    parser.add_argument('--return-to', choices=[*RETURNS, 'none'], default='home')
    parser.add_argument('--handling-seconds', type=nonnegative, default=2.0,
                        help='simulated seconds at each pickup and drop-off')
    parser.add_argument('--goal-timeout', type=positive, default=300.0,
                        help='maximum wall-clock seconds for each navigation leg')
    parser.add_argument('--nav-ready-timeout', type=positive, default=90.0,
                        help='wall-clock seconds to wait for Nav2 to become active')
    parser.add_argument('--clock-timeout', type=positive, default=30.0,
                        help='wall-clock seconds without simulated clock progress during handling')
    return parser.parse_args(argv)


def list_stations():
    for title, stations in [('PICKUP', PICKUPS), ('DROPOFF', DROPOFFS), ('RETURN', RETURNS)]:
        print(title)
        for key, station in stations.items():
            x, y, yaw = station.pose
            print(f'  {key:<12} {station.name:<20} (x={x:.2f}, y={y:.2f}, yaw={yaw:.2f})')
    print('  none         No return leg')


class RosDelivery:
    def __init__(self, node, mission, args):
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from nav2_msgs.action import NavigateToPose
        from lifecycle_msgs.srv import GetState
        from lifecycle_msgs.msg import State
        from action_msgs.msg import GoalStatus
        from std_msgs.msg import String
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener

        self.rclpy = rclpy
        self.node, self.args, self.mission = node, args, mission
        self.NavigateToPose, self.GetState = NavigateToPose, GetState
        self.State, self.GoalStatus, self.String = State, GoalStatus, String
        self.action = ActionClient(node, NavigateToPose, '/navigate_to_pose')
        self.lifecycle = node.create_client(GetState, '/bt_navigator/get_state')
        self.localization = node.create_client(GetState, '/amcl/get_state')
        self.tf_buffer = Buffer(node=node)
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.Time = Time
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = node.create_publisher(String, '/delivery/status', qos)
        self.send_future, self.handle, self.result_future = None, None, None
        self.feedback_at = 0.0

    def publish(self, status):
        message = {
            'state': status.state,
            'carrying': status.carrying,
            'target': status.target.key if status.target else None,
            'target_name': status.target.name if status.target else None,
            'pickup': self.mission.pickup.key,
            'dropoff': self.mission.dropoff.key,
            'return_to': self.mission.return_station.key if self.mission.return_station else 'none',
            'detail': status.detail,
            'sim_time_s': self.node.get_clock().now().nanoseconds / 1e9,
        }
        self.status_pub.publish(self.String(data=json.dumps(message, ensure_ascii=False)))
        target = f' | {message["target_name"]}' if message['target_name'] else ''
        detail = f' | {status.detail}' if status.detail else ''
        line = f'{status.state}{target} | cargo={"LOADED" if status.carrying else "EMPTY"}{detail}'
        if status.state == 'FAILED':
            self.node.get_logger().error(line)
        else:
            self.node.get_logger().info(line)

    def _spin(self, wait=0.1):
        if not self.rclpy.ok():
            raise RuntimeError('ROS context is no longer active')
        self.rclpy.spin_once(self.node, timeout_sec=wait)

    def _wait(self, future, deadline):
        while not future.done():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                return False
            self._spin(min(0.1, remaining))
        return True

    def wait_ready(self):
        deadline = time.monotonic() + self.args.nav_ready_timeout
        clients = (self.lifecycle, self.localization)
        while time.monotonic() < deadline:
            if self.action.server_is_ready() and all(c.service_is_ready() for c in clients):
                active = True
                for client in clients:
                    future = client.call_async(self.GetState.Request())
                    if not self._wait(future, deadline):
                        active = False
                        break
                    response = future.result()
                    if response.current_state.id != self.State.PRIMARY_STATE_ACTIVE:
                        active = False
                        break
                if (active and self.node.get_clock().now().nanoseconds > 0
                        and self.tf_buffer.can_transform('map', 'base_link', self.Time())):
                    return Outcome(Result.SUCCEEDED)
            self._spin(0.25)
        return Outcome(Result.FAILED,
                       'Readiness timeout; check Nav2, AMCL, /clock and map -> base_link TF')

    def _feedback(self, msg):
        now = time.monotonic()
        if now - self.feedback_at >= 5.0:
            self.feedback_at = now
            feedback = msg.feedback
            self.node.get_logger().info(
                f'Navigation: remaining={feedback.distance_remaining:.2f} m, '
                f'recoveries={feedback.number_of_recoveries}')

    def _clear_goal(self):
        self.send_future = self.handle = self.result_future = None

    def _receive_handle(self):
        self.handle = self.send_future.result()
        self.send_future = None
        if self.handle.accepted:
            self.result_future = self.handle.get_result_async()
        else:
            self._clear_goal()

    def navigate(self, station):
        if self.send_future is not None or self.handle is not None:
            return Outcome(Result.FAILED, 'Previous goal not resolved')
        if not self.action.server_is_ready():
            return Outcome(Result.FAILED, 'NavigateToPose action unavailable')
        x, y, yaw = station.pose
        goal = self.NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

        deadline = time.monotonic() + self.args.goal_timeout
        self.feedback_at = 0.0
        self.send_future = self.action.send_goal_async(goal, feedback_callback=self._feedback)
        if not self._wait(self.send_future, min(deadline, time.monotonic() + 15.0)):
            # Keep send_future so cancel_active can resolve and cancel a late acceptance.
            return Outcome(Result.FAILED, 'Goal acceptance timeout')
        self._receive_handle()
        if self.handle is None:
            return Outcome(Result.FAILED, 'Nav2 rejected goal')
        if not self._wait(self.result_future, deadline):
            return Outcome(Result.FAILED, 'Navigation leg timed out')
        code = self.result_future.result().status
        self._clear_goal()
        if code == self.GoalStatus.STATUS_SUCCEEDED:
            return Outcome(Result.SUCCEEDED)
        if code == self.GoalStatus.STATUS_CANCELED:
            return Outcome(Result.CANCELED, 'Goal canceled by Nav2/operator')
        return Outcome(Result.FAILED, f'Nav2 goal ended with status {code}')

    def cancel_active(self):
        if self.send_future is not None:
            if not self._wait(self.send_future, time.monotonic() + 5.0):
                return False, 'Goal acceptance still unknown'
            self._receive_handle()
        if self.handle is None:
            return True, ''
        if not self.result_future.done():
            cancel = self.handle.cancel_goal_async()
            self._wait(cancel, time.monotonic() + 5.0)
            if not self._wait(self.result_future, time.monotonic() + 10.0):
                return False, 'Nav2 did not confirm a terminal result'
        code = self.result_future.result().status
        terminal = code in (self.GoalStatus.STATUS_SUCCEEDED,
                            self.GoalStatus.STATUS_CANCELED,
                            self.GoalStatus.STATUS_ABORTED)
        if terminal:
            self._clear_goal()
        return terminal, f'Nav2 terminal status: {code}'

    def hold(self, seconds):
        start = previous = self.node.get_clock().now().nanoseconds
        last_progress = time.monotonic()
        while seconds > 0:
            now = self.node.get_clock().now().nanoseconds
            if now < previous:
                return Outcome(Result.FAILED, 'Simulation clock reset during cargo handling')
            if now > previous:
                previous = now
                last_progress = time.monotonic()
            if now - start >= seconds * 1e9:
                break
            if time.monotonic() - last_progress >= self.args.clock_timeout:
                return Outcome(Result.FAILED, 'Simulation clock stopped during cargo handling')
            self._spin()
        return Outcome(Result.SUCCEEDED)


def main(argv=None):
    args = parse_args(argv)
    if args.list:
        list_stations()
        return 0
    mission = Mission.create(args.pickup, args.dropoff, args.return_to, args.handling_seconds)
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    # Preserve Python's Ctrl+C until a best-effort action cancellation is done.
    rclpy.init(args=[sys.argv[0], '--ros-args', '-p', 'use_sim_time:=true'],
               signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('delivery_manager')
    try:
        backend = RosDelivery(node, mission, args)
        status = run_mission(mission, backend)
        return 0 if status.state == 'COMPLETED' else 130 if status.state == 'CANCELED' else 1
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())

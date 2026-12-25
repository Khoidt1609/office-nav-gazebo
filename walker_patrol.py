#!/usr/bin/env python3
"""Make one simulated person walk back and forth along a straight lane.

The person is a model in office_dynamic.world driven by the Gazebo plugin
libgazebo_ros_planar_move, which listens on /<name>/cmd_vel and publishes
/<name>/odom. This node publishes the velocity commands.

Example (office_dynamic.launch.py already starts both walkers for you):
    python3 walker_patrol.py --name walker_1 --axis y --distance 2.0 --speed 0.3

The lane starts where the model is spawned and extends `distance` metres along
`axis` (negative distance = the other way). The person pauses `pause` seconds
at each end.

Position feedback comes from /<name>/odom (taken relative to the first message
received). If no odometry arrives, the node falls back to integrating its own
commands, so the patrol still works.
"""
import argparse
import sys


class Patrol:
    """Pure patrol logic, no ROS inside, so it can be tested on its own."""

    def __init__(self, length, speed, pause):
        self.length = abs(length)
        self.speed = abs(speed)
        self.pause = pause
        self.direction = 1          # +1 = away from the start, -1 = back
        self.pause_left = 0.0

    def step(self, dt, progress):
        """progress = metres walked from the start end along the lane.
        Returns the signed speed (m/s) along the lane for the next dt."""
        if self.pause_left > 0.0:
            self.pause_left -= dt
            return 0.0
        if self.direction > 0 and progress >= self.length:
            self.direction = -1
            self.pause_left = self.pause
            return 0.0
        if self.direction < 0 and progress <= 0.0:
            self.direction = 1
            self.pause_left = self.pause
            return 0.0
        return self.direction * self.speed


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--name', required=True, help='model name, e.g. walker_1')
    ap.add_argument('--axis', choices=['x', 'y'], required=True)
    ap.add_argument('--distance', type=float, required=True)
    ap.add_argument('--speed', type=float, default=0.3)
    ap.add_argument('--pause', type=float, default=1.0)
    args, _ = ap.parse_known_args()

    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    # Gazebo publishes /clock, so every node must follow simulation time.
    rclpy.init(args=[sys.argv[0], '--ros-args', '-p', 'use_sim_time:=true'])
    node = rclpy.create_node('patrol_' + args.name)
    pub = node.create_publisher(Twist, f'/{args.name}/cmd_vel', 10)

    patrol = Patrol(args.distance, args.speed, args.pause)
    sign = 1.0 if args.distance >= 0 else -1.0
    state = {'odom0': None, 'odom_progress': None, 'dead_reckoned': 0.0,
             'last_t': None, 'last_cmd': 0.0, 'warned': False, 'moved_check_t': None,
             'start_progress': None}

    def on_odom(msg):
        p = msg.pose.pose.position
        v = p.x if args.axis == 'x' else p.y
        if state['odom0'] is None:
            state['odom0'] = v
        state['odom_progress'] = sign * (v - state['odom0'])

    node.create_subscription(Odometry, f'/{args.name}/odom', on_odom, 10)

    def tick():
        now = node.get_clock().now().nanoseconds * 1e-9
        if state['last_t'] is None:
            state['last_t'] = now
            return
        dt = now - state['last_t']
        state['last_t'] = now
        if dt <= 0.0:                       # simulation not running yet
            return
        dt = min(dt, 0.5)

        state['dead_reckoned'] += state['last_cmd'] * dt
        progress = (state['odom_progress'] if state['odom_progress'] is not None
                    else state['dead_reckoned'])

        cmd = patrol.step(dt, progress)
        state['last_cmd'] = cmd

        msg = Twist()
        along = sign * cmd
        if args.axis == 'x':
            msg.linear.x = along
        else:
            msg.linear.y = along
        pub.publish(msg)

        # One-time sanity check: warn if we commanded motion but nothing moved.
        if state['odom_progress'] is not None and not state['warned']:
            if state['moved_check_t'] is None and cmd != 0.0:
                state['moved_check_t'] = now
                state['start_progress'] = progress
            elif state['moved_check_t'] is not None and now - state['moved_check_t'] > 5.0:
                if abs(progress - state['start_progress']) < 0.05:
                    node.get_logger().warn(
                        f'{args.name}: commanded to move but odometry shows no motion. '
                        'Check that the model is non-static and the plugin loaded.')
                state['warned'] = True

    node.create_timer(0.05, tick)
    node.get_logger().info(
        f'{args.name}: patrolling {abs(args.distance):.1f} m along {args.axis} '
        f'at {args.speed} m/s')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            pub.publish(Twist())            # stand still on exit
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()

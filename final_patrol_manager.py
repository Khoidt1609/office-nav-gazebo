#!/usr/bin/env python3
"""Drive the five independently moving obstacles, using midterm Patrol logic."""
import math
from final_layout import LANES
from walker_patrol import Patrol

class LaneController:
    def __init__(self, lane):
        self.lane = lane
        self.axis = 0 if lane.start[0] != lane.end[0] else 1
        delta = lane.end[self.axis]-lane.start[self.axis]
        self.sign = 1 if delta > 0 else -1
        self.patrol = Patrol(abs(delta), lane.speed, lane.pause)
        self.origin = None
        self.progress = None
        self.stamp = None
        self.state = None
        self.blocked = 0.0

    def observe(self, position, stamp):
        if not math.isfinite(position):
            return
        # Start the manager with a freshly spawned world, as in the midterm.
        if self.origin is None:
            self.origin = position
        self.progress = self.sign*(position-self.origin)
        self.stamp = stamp

    def step(self, now, dt, connected, robot=None):
        if not connected or self.stamp is None:
            return 0., 'WAIT_ODOM'
        if not -.2 <= now-self.stamp <= .65:
            return 0., 'STALE_ODOM'
        length = self.patrol.length
        eps = .025
        q = length if self.progress >= length-eps else 0. if self.progress <= eps else self.progress
        speed = self.patrol.step(dt, q)
        if speed and robot is not None:
            pos = list(self.lane.start)
            pos[self.axis] += self.sign*self.progress
            dx, dy = robot[0]-pos[0], robot[1]-pos[1]
            ahead = (dx, dy)[self.axis]*self.sign*speed > 0
            if ahead and math.hypot(dx, dy) < self.lane.radius + 0.22 + 0.35:
                self.blocked += dt
                if self.blocked >= 2.0:
                    self.patrol.direction *= -1   # quay đầu
                    self.blocked = 0.0
                return 0., 'YIELD'
        if speed:
            self.blocked = 0.0
        # Slow only at the endpoint, limiting numerical overshoot.
        if speed:
            remaining = length-self.progress if speed > 0 else self.progress
            speed = math.copysign(min(abs(speed), max(.035, remaining/.35)), speed)
        return self.sign*speed, 'READY'

def main():
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init()
    node = rclpy.create_node('final_patrol_manager')
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    controllers = [LaneController(s) for s in LANES]
    pubs = {}
    subs = []
    def callback(lane):
        def received(msg):
            p = msg.pose.pose.position
            t = msg.header.stamp.sec + msg.header.stamp.nanosec*1e-9
            lane.observe((p.x,p.y)[lane.axis],t)
        return received
    for lane in controllers:
        name=lane.lane.name
        pubs[name]=node.create_publisher(Twist,f'/{name}/cmd_vel',10)
        subs.append(node.create_subscription(Odometry,f'/{name}/odom',callback(lane),qos_profile_sensor_data))
    last=None
    def tick():
        nonlocal last
        now=node.get_clock().now().nanoseconds*1e-9
        if now <= 0:
            return
        if last is not None and now == last:
            return  # Same simulation timestamp: don't alternate READY/WAIT_CLOCK.
        if last is not None and now < last:
            for lane in controllers:
                lane.__init__(lane.lane)
                pubs[lane.lane.name].publish(Twist())
            last=now
            return
        dt=.05 if last is None else min(.2,now-last)
        last=now
        try:
            t = buffer.lookup_transform('map', 'base_link', Time()).transform.translation
            robot = (t.x, t.y)
        except TransformException:
            robot = None
        for lane in controllers:
            pub=pubs[lane.lane.name]
            v,state=lane.step(now,dt,pub.get_subscription_count()>0,robot)
            msg=Twist()
            if lane.axis==0: msg.linear.x=v
            else: msg.linear.y=v
            pub.publish(msg)
            if lane.state != state:
                node.get_logger().info(f'{lane.lane.name}: {state}')
                lane.state=state
    node.create_timer(.05,tick)
    node.get_logger().info('Five obstacle patrols: waiting for fresh Gazebo odometry and clock.')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            for pub in pubs.values(): pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__ == '__main__':
    main()

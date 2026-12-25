#!/usr/bin/env python3
"""ROS 2 adapter: /cmd_vel -> /cmd_vel_guarded; /scan -> distance cap."""
import argparse
import math
import sys
from speed_guard_logic import Limits, Decision, limit_velocity

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--adaptive',choices=('true','false'),default='true')
    args,ros_args=parser.parse_known_args()
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from geometry_msgs.msg import Twist
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String, Float32
    from tf2_ros import Buffer, TransformListener, TransformException
    rclpy.init(args=[sys.argv[0], *ros_args])
    node=rclpy.create_node('speed_guard')
    enabled=args.adaptive=='true'
    cfg=Limits()
    pub=node.create_publisher(Twist,'/cmd_vel_guarded',10)
    states=node.create_publisher(String,'/speed_guard/state',10)
    distances=node.create_publisher(Float32,'/speed_guard/nearest_distance',10)
    buffer=Buffer(node=node)
    listener=TransformListener(buffer,node)
    cmd=None
    cmd_t=None
    scan_t=None
    scan_received=None
    points=None
    last=None
    last_state=None

    def now(): return node.get_clock().now().nanoseconds*1e-9
    def on_cmd(msg):
        nonlocal cmd,cmd_t
        cmd=msg
        cmd_t=now()

    def on_scan(msg):
        nonlocal points,scan_t,scan_received
        points=None
        scan_t=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        scan_received=now()
        if not msg.ranges or not msg.header.frame_id:
            return
        try:
            tf=buffer.lookup_transform('base_link',msg.header.frame_id,Time()).transform
        except TransformException:
            return
        q=tf.rotation
        yaw=math.atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z))
        good=0
        pts=[]
        for i,r in enumerate(msg.ranges):
            if math.isinf(r) and r>0:
                good+=1
            elif math.isfinite(r) and msg.range_min<=r<=msg.range_max:
                good+=1
                a=msg.angle_min+i*msg.angle_increment+yaw
                pts.append((tf.translation.x+r*math.cos(a),tf.translation.y+r*math.sin(a)))
        if good >= len(msg.ranges)*.5:
            points=pts

    node.create_subscription(Twist,'/cmd_vel',on_cmd,10)
    node.create_subscription(LaserScan,'/scan',on_scan,qos_profile_sensor_data)

    def tick():
        nonlocal last,cmd,cmd_t,scan_t,scan_received,points,last_state
        t=now()
        if last is not None and t < last:
            cmd=cmd_t=scan_t=scan_received=points=None
        last=t
        if t<=0 or cmd is None or cmd_t is None or not 0<=t-cmd_t<=.5:
            dec=Decision(0.,0.,'WAIT_CMD',math.inf)
        elif not enabled:
            dec=Decision(cmd.linear.x,cmd.angular.z,'BYPASS',math.inf)
        elif (points is None or scan_t is None or scan_received is None
              or not -.15<=t-scan_t<=.5 or not 0<=t-scan_received<=.5):
            dec=Decision(0.,0.,'WAIT_SCAN',math.inf)
        else:
            dec=limit_velocity(cmd.linear.x,cmd.angular.z,points,cfg)
        out=Twist()
        if math.isfinite(dec.linear) and math.isfinite(dec.angular):
            out.linear.x=dec.linear
            out.angular.z=dec.angular
        pub.publish(out)
        states.publish(String(data=dec.state))
        distances.publish(Float32(data=float(dec.distance)))
        if dec.state!=last_state:
            node.get_logger().info(f'{dec.state}: distance={dec.distance:.2f} m')
            last_state=dec.state

    node.create_timer(.05,tick)
    node.get_logger().info(f'Distance speed limiter enabled={enabled}; output /cmd_vel_guarded')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok(): pub.publish(Twist())
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()

if __name__=='__main__':
    main()

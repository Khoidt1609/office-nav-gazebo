#!/usr/bin/env python3
"""Move only the visual parcel based on Stage 2 delivery status in Gazebo Classic."""
from dataclasses import dataclass
import json
import math
import time

from delivery_logic import PICKUPS, DROPOFFS
from showcase_scene import (BASE_FRAME, CARGO_NAME, CARGO_X, CARGO_Z, HIDDEN_POSE,
                            STATE_NAMESPACE, parcel_ground_pose)


@dataclass(frozen=True)
class ParcelCommand:
    mode: str
    frame: str
    pose: tuple


HIDDEN=ParcelCommand('HIDDEN','world',HIDDEN_POSE)
ON_ROBOT=ParcelCommand('ON_ROBOT',BASE_FRAME,(CARGO_X,0.,CARGO_Z,0.))
STATES={'WAITING_NAV2','GOING_TO_PICKUP','LOADING','LOADED','GOING_TO_DROPOFF',
        'UNLOADING','DELIVERED','RETURNING','COMPLETED','CANCELED','FAILED'}


class ParcelState:
    """Map real mission reports to a visual parcel position; no ROS or motion control."""
    def __init__(self):
        self.reset()

    def reset(self):
        self.mission=None
        self.delivered=False
        self.command=HIDDEN

    def update(self, msg):
        if not isinstance(msg,dict):
            return False
        state=msg.get('state')
        pickup,dropoff=msg.get('pickup'),msg.get('dropoff')
        carrying=msg.get('carrying')
        if (not isinstance(state,str) or state not in STATES or
            not isinstance(pickup,str) or pickup not in PICKUPS or
            not isinstance(dropoff,str) or dropoff not in DROPOFFS or
            not isinstance(carrying,bool)):
            return False
        key=(pickup,dropoff)
        if state in ('WAITING_NAV2','GOING_TO_PICKUP','LOADING') or self.mission!=key:
            self.delivered=False
            self.mission=key
        if state in ('DELIVERED','RETURNING','COMPLETED'):
            self.delivered=True
        if carrying:
            self.command=ON_ROBOT
        elif self.delivered:
            self.command=ParcelCommand('AT_DROPOFF','world',
                                       parcel_ground_pose(DROPOFFS[dropoff].pose))
        else:
            self.command=ParcelCommand('AT_PICKUP','world',
                                       parcel_ground_pose(PICKUPS[pickup].pose))
        return True


def main():
    import rclpy
    from rclpy.qos import QoSProfile,ReliabilityPolicy,DurabilityPolicy
    from std_msgs.msg import String
    from gazebo_msgs.srv import SetEntityState

    rclpy.init()
    node=rclpy.create_node('cargo_visual')
    qos=QoSProfile(depth=1,reliability=ReliabilityPolicy.RELIABLE,
                   durability=DurabilityPolicy.TRANSIENT_LOCAL)
    state=ParcelState()
    client=node.create_client(SetEntityState,STATE_NAMESPACE+'/set_entity_state')
    pub=node.create_publisher(String,'/cargo_visual/state',qos)
    pending=None
    sent_command=None
    confirmed_command=None
    last_clock=None
    request_time=0.
    last_warn=-math.inf
    last_send=-math.inf
    last_state=None

    def on_status(msg):
        try:
            state.update(json.loads(msg.data))
        except (ValueError,TypeError):
            pass

    sub=node.create_subscription(String,'/delivery/status',on_status,qos)

    def report(value):
        nonlocal last_state
        if last_state!=value:
            node.get_logger().info(value)
            pub.publish(String(data=value))
            last_state=value

    def tick():
        nonlocal pending,sent_command,confirmed_command,last_clock,request_time,last_warn,last_send
        now=node.get_clock().now().nanoseconds
        if now<=0:
            return
        if last_clock is not None and now<last_clock:
            state.reset()
            confirmed_command=None
            last_send=-math.inf
        last_clock=now
        wall=time.monotonic()
        if pending is not None:
            if pending.done():
                try:
                    response=pending.result()
                    if response is not None and response.success:
                        confirmed_command=sent_command
                        report(confirmed_command.mode)
                    else:
                        confirmed_command=None
                        if wall-last_warn>3.:
                            node.get_logger().warn('Gazebo did not accept parcel pose; retrying')
                            last_warn=wall
                        report('POSE_NOT_CONFIRMED')
                except Exception as exc:
                    confirmed_command=None
                    if wall-last_warn>3.:
                        node.get_logger().warn(f'Parcel pose request failed: {exc}')
                        last_warn=wall
                    report('POSE_NOT_CONFIRMED')
                pending=None
            elif wall-request_time>2.:
                pending.cancel()
                pending=None
                confirmed_command=None
                report('POSE_NOT_CONFIRMED')
                # Back off instead of flooding a stalled Gazebo service.
                last_send=wall
            else:
                return
        if not client.service_is_ready():
            report('WAIT_GAZEBO_STATE')
            return
        cmd=state.command
        # Fixed stations need no continuous writes; follow robot at up to 12.5 Hz.
        # Periodically reassert a fixed pose in case the world state changes.
        interval=.08 if cmd.mode=='ON_ROBOT' else 1.0
        if cmd==confirmed_command and wall-last_send<interval:
            return
        if confirmed_command is None and cmd==sent_command and wall-last_send<.25:
            return
        req=SetEntityState.Request()
        req.state.name=CARGO_NAME  # Never send a state request to the robot itself.
        req.state.reference_frame=cmd.frame
        x,y,z,yaw=cmd.pose
        req.state.pose.position.x=x
        req.state.pose.position.y=y
        req.state.pose.position.z=z
        req.state.pose.orientation.z=math.sin(yaw/2.)
        req.state.pose.orientation.w=math.cos(yaw/2.)
        sent_command=cmd
        last_send=request_time=wall
        pending=client.call_async(req)

    timer=node.create_timer(.05,tick)
    node.get_logger().info('Visual parcel: waiting for delivery status and Gazebo state service')
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__=='__main__':
    main()

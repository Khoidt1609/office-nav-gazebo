#!/usr/bin/env python3
"""Final Gazebo launch, based on office_nav.launch.py (ROS 2 Humble)."""
import os
import sys
from pathlib import Path
import tempfile
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from final_layout import SPAWN
from final_robot_model import guarded_model

def setup(context):
    dynamic=LaunchConfiguration('dynamic').perform(context).lower()
    adaptive=LaunchConfiguration('adaptive').perform(context).lower()
    if dynamic not in ('true','false') or adaptive not in ('true','false'):
        raise RuntimeError('dynamic and adaptive must be true or false')
    if os.environ.get('TURTLEBOT3_MODEL')!='waffle':
        raise RuntimeError('Run export TURTLEBOT3_MODEL=waffle first')
    tb=Path(get_package_share_directory('turtlebot3_gazebo'))
    gz=Path(get_package_share_directory('gazebo_ros'))
    fd,path=tempfile.mkstemp(prefix='office_waffle_',suffix='.sdf')
    os.close(fd)
    try:
        guarded_model(tb/'models/turtlebot3_waffle/model.sdf',path)
    except BaseException:
        os.unlink(path)
        raise
    def clean(_context):
        Path(path).unlink(missing_ok=True)
        return []
    world=HERE/('office_final_dynamic.world' if dynamic=='true' else 'office_final.world')
    actions=[
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=clean)])),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz/'launch/gzserver.launch.py')),
                                 launch_arguments={'world':str(world)}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz/'launch/gzclient.launch.py'))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(tb/'launch/robot_state_publisher.launch.py')),
                                 launch_arguments={'use_sim_time':'true'}.items()),
        Node(package='gazebo_ros',executable='spawn_entity.py',output='screen',
             arguments=['-entity','waffle','-file',path,'-x',str(SPAWN[0]),'-y',str(SPAWN[1]),'-Y',str(SPAWN[2])]),
        ExecuteProcess(cmd=['python3',str(HERE/'speed_guard.py'),'--adaptive',adaptive,
                            '--ros-args','-p','use_sim_time:=true'],output='screen')
    ]
    if dynamic=='true':
        actions.append(ExecuteProcess(cmd=['python3',str(HERE/'final_patrol_manager.py'),
                                           '--ros-args','-p','use_sim_time:=true'],output='screen'))
    return actions

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dynamic',default_value='true'),
        DeclareLaunchArgument('adaptive',default_value='true'),
        OpaqueFunction(function=setup),
    ])

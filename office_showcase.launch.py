#!/usr/bin/env python3
"""Optional visual-only showcase launch, keeping the existing final launch untouched."""
import os
import shutil
import sys
import tempfile
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            LogInfo, OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit, OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE))
from final_layout import SPAWN
from final_robot_model import guarded_model
from showcase_scene import add_visual_tray, make_showcase_world


def setup(context):
    flags={}
    for name in ('dynamic','adaptive','navigation','cargo','gui'):
        value=LaunchConfiguration(name).perform(context).lower()
        if value not in ('true','false'):
            raise RuntimeError(f'{name} must be true or false')
        flags[name]=value=='true'
    if os.environ.get('TURTLEBOT3_MODEL')!='waffle':
        raise RuntimeError('Run export TURTLEBOT3_MODEL=waffle first')
    tb=Path(get_package_share_directory('turtlebot3_gazebo'))
    gz=Path(get_package_share_directory('gazebo_ros'))

    temp=Path(tempfile.mkdtemp(prefix='office_showcase_'))
    world=temp/'showcase.world'
    robot=temp/'waffle.sdf'
    original=HERE/('office_final_dynamic.world' if flags['dynamic'] else 'office_final.world')
    try:
        make_showcase_world(original,world,cargo=flags['cargo'])
        guarded_model(tb/'models/turtlebot3_waffle/model.sdf',robot)
        if flags['cargo']:
            add_visual_tray(robot)
    except BaseException:
        shutil.rmtree(temp,ignore_errors=True)
        raise

    def clean(_context):
        shutil.rmtree(temp,ignore_errors=True)
        return []

    spawn=Node(package='gazebo_ros',executable='spawn_entity.py',output='screen',
               arguments=['-entity','waffle','-file',str(robot),'-x',str(SPAWN[0]),
                          '-y',str(SPAWN[1]),'-Y',str(SPAWN[2])])

    def after_spawn(event,_context):
        if event.returncode!=0:
            return [LogInfo(msg='Waffle spawn failed; cargo and automatic Nav2 not started.')]
        actions=[LogInfo(msg='Waffle spawned successfully. Starting showcase services.')]
        if flags['cargo']:
            actions.append(ExecuteProcess(cmd=['python3',str(HERE/'cargo_visual.py'),
                                               '--ros-args','-p','use_sim_time:=true'],
                                          output='screen'))
        if flags['navigation']:
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(HERE/'navigation_final.launch.py'))))
        return actions

    actions=[
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=clean)])),
        RegisterEventHandler(OnProcessExit(target_action=spawn,on_exit=after_spawn)),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(gz/'launch/gzserver.launch.py')),
                                 launch_arguments={'world':str(world)}.items()),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(tb/'launch/robot_state_publisher.launch.py')),
                                 launch_arguments={'use_sim_time':'true'}.items()),
        ExecuteProcess(cmd=['python3',str(HERE/'speed_guard.py'),'--adaptive',
                            'true' if flags['adaptive'] else 'false',
                            '--ros-args','-p','use_sim_time:=true'],output='screen'),
    ]
    if flags['gui']:
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(gz/'launch/gzclient.launch.py'))))
    if flags['dynamic']:
        actions.append(ExecuteProcess(cmd=['python3',str(HERE/'final_patrol_manager.py'),
                                           '--ros-args','-p','use_sim_time:=true'],output='screen'))
    actions.append(spawn)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('dynamic',default_value='true'),
        DeclareLaunchArgument('adaptive',default_value='true'),
        DeclareLaunchArgument('navigation',default_value='true'),
        DeclareLaunchArgument('cargo',default_value='true'),
        DeclareLaunchArgument('gui',default_value='true'),
        OpaqueFunction(function=setup),
    ])

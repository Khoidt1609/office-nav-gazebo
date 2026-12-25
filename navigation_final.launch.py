#!/usr/bin/env python3
"""The original TurtleBot3/Nav2 bringup, pointed at the new final map."""
from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE=Path(__file__).resolve().parent

def generate_launch_description():
    launch=Path(get_package_share_directory('turtlebot3_navigation2'))/'launch/navigation2.launch.py'
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch)),
            launch_arguments={
                'use_sim_time':'true',
                'map':str(HERE/'map/office_final.yaml'),
                'params_file':str(HERE/'nav2_final.yaml'),
            }.items()),
    ])

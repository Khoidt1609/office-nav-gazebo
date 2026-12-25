#!/usr/bin/env python3
"""Office world with two people walking around, plus the nodes that drive them.

Run:
    export TURTLEBOT3_MODEL=waffle
    ros2 launch ~/office_demo/office_dynamic.launch.py

It reuses office_nav.launch.py (Gazebo + TurtleBot3) with office_dynamic.world.
The lanes below are measured from where each walker model is spawned in
office_dynamic.world, so if you move a walker there, its lane moves with it.
"""
import os

from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource

HERE = os.path.dirname(os.path.realpath(__file__))

# name, axis, distance (m), speed (m/s), pause at each end (s)
WALKERS = [
    ('walker_1', 'y', 2.0, 0.30, 1.5),
    ('walker_2', 'x', 5.7, 0.35, 1.0),
]


def generate_launch_description():
    office = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(HERE, 'office_nav.launch.py')),
        launch_arguments={'world': os.path.join(HERE, 'office_dynamic.world')}.items())

    actions = [office]
    for name, axis, dist, speed, pause in WALKERS:
        actions.append(ExecuteProcess(
            cmd=['python3', os.path.join(HERE, 'walker_patrol.py'),
                 '--name', name, '--axis', axis, '--distance', str(dist),
                 '--speed', str(speed), '--pause', str(pause)],
            output='screen'))
    return LaunchDescription(actions)

#!/usr/bin/env python3
"""Launch Gazebo with the office world + TurtleBot3 (same pieces as
turtlebot3_world.launch.py, but the world file is ours).

Run:
    export TURTLEBOT3_MODEL=waffle
    ros2 launch ~/office_demo/office_nav.launch.py
Optional arguments:
    world:=/path/to/other.world   x_pose:=-5.0   y_pose:=-0.3
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    tb3_launch_dir = os.path.join(
        get_package_share_directory('turtlebot3_gazebo'), 'launch')
    gazebo_ros_dir = get_package_share_directory('gazebo_ros')

    default_world = os.path.join(
        os.path.dirname(os.path.realpath(__file__)), 'office.world')

    world = LaunchConfiguration('world')
    x_pose = LaunchConfiguration('x_pose')
    y_pose = LaunchConfiguration('y_pose')
    use_sim_time = LaunchConfiguration('use_sim_time')

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzserver.launch.py')),
        launch_arguments={'world': world}.items())

    gzclient = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros_dir, 'launch', 'gzclient.launch.py')))

    robot_state_publisher = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'robot_state_publisher.launch.py')),
        launch_arguments={'use_sim_time': use_sim_time}.items())

    spawn_turtlebot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(tb3_launch_dir, 'spawn_turtlebot3.launch.py')),
        launch_arguments={'x_pose': x_pose, 'y_pose': y_pose}.items())

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value=default_world),
        DeclareLaunchArgument('x_pose', default_value='-5.0'),
        DeclareLaunchArgument('y_pose', default_value='-0.3'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gzserver,
        gzclient,
        robot_state_publisher,
        spawn_turtlebot,
    ])

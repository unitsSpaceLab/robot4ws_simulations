#!/usr/bin/env python3
import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, GroupAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from robot4ws_simulations.utils import find_colcon_package_share

def generate_launch_description():
    pkg_share = FindPackageShare('robot4ws_description')
    pkg_sim = FindPackageShare('robot4ws_simulations')
    pkg_gz_terramechanics = find_colcon_package_share('gz_terramechanics')

    terramechanics_config_default = (
        os.path.join(pkg_gz_terramechanics, 'config')
        if pkg_gz_terramechanics is not None
        else ''
    )

    # Declare arguments
    args = [
        DeclareLaunchArgument('use_joystick', default_value='false',
                    description='Use teleop joystick [true/false]'),
        DeclareLaunchArgument('use_keyboard', default_value='true',
                    description='Use teleop keyboard [true/false]'),
        DeclareLaunchArgument('p314_env', default_value=os.environ.get('PYTHON_VENV', os.path.join(os.path.expanduser('~'), 'p314Venv/bin/python3')),
                    description='Path to the Python virtual environment'),
        DeclareLaunchArgument('model', default_value=PathJoinSubstitution([pkg_share, 'urdf', 'rover.urdf.xacro']),
                    description='Path to the robot XACRO file'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                    description='Use simulation time [true/false]'),
        DeclareLaunchArgument('bridge_config_file', default_value='',
                    description='Optional path to a ROS-Gazebo bridge YAML configuration'),
        DeclareLaunchArgument('use_rviz', default_value='false',
                    description='Start RViz [true/false]'),
        DeclareLaunchArgument('world_name', default_value='empty_world.world',
                    description='Name of the Gazebo world to load'),
        DeclareLaunchArgument('gz_sim_args', default_value='',
                    description='Additional arguments for Gazebo simulation'),
        DeclareLaunchArgument('include_plugins', default_value='true',
                    description='Include Gazebo plugins [true/false]'),
        DeclareLaunchArgument('use_dynamixel_msg', default_value='false',
                    description='Use Dynamixel (true) or Actuators (false) message type for motor commands'),
        DeclareLaunchArgument('pos_x', default_value='0.0',
                    description='Initial X position of the robot in the world [m]'),
        DeclareLaunchArgument('pos_y', default_value='0.0',
                    description='Initial Y position of the robot in the world [m]'),
        DeclareLaunchArgument('pos_z', default_value='0.17',
                    description='Initial Z position of the robot in the world [m]'),
        DeclareLaunchArgument('pos_roll', default_value='0.0',
                    description='Initial roll angle of the robot in the world [rad]'),
        DeclareLaunchArgument('pos_pitch', default_value='0.0',
                    description='Initial pitch angle of the robot in the world [rad]'),
        DeclareLaunchArgument('pos_yaw', default_value='0.0',
                    description='Initial yaw angle of the robot in the world [rad]'),
        DeclareLaunchArgument('include_realsense_camera', default_value='true',
                    description='Include RealSense camera [true/false]'),
        DeclareLaunchArgument('rocker_differential', default_value='false',
                    description='Include rocker differential [true/false]'),
        DeclareLaunchArgument('include_terrain_slip_plugin', default_value='false',
                    description='Include terrain slip plugin [true/false]'),
        DeclareLaunchArgument('add_velodyneHDL32E', default_value='false',
                    description='Add Velodyne HDL-32E LiDAR [true/false]'),
        DeclareLaunchArgument('lidar_organize_cloud', default_value='false',
                    description='Organize LiDAR cloud [true/false]'),
        DeclareLaunchArgument('include_wheels_terramechanic_model', default_value='false',
                    description='Include wheel terramechanics plugin [true/false]'),
        DeclareLaunchArgument('terramechanics_config_path', default_value=terramechanics_config_default,
                    description='Path to terramechanics plugin config directory')
    ]

    # Include main gazebo simulation with kinematics
    gazebo_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([pkg_sim, 'launch', 'archimede_gazebo_simulation_with_kinematics.launch.py'])
        ]),
        launch_arguments={
            'p314_env': LaunchConfiguration('p314_env'),
            'model': LaunchConfiguration('model'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'bridge_config_file': LaunchConfiguration('bridge_config_file'),
            'use_rviz': LaunchConfiguration('use_rviz'),
            'world_name': LaunchConfiguration('world_name'),
            'gz_sim_args': LaunchConfiguration('gz_sim_args'),
            'include_plugins': LaunchConfiguration('include_plugins'),
            'use_dynamixel_msg': LaunchConfiguration('use_dynamixel_msg'),
            'pos_x': LaunchConfiguration('pos_x'),
            'pos_y': LaunchConfiguration('pos_y'),
            'pos_z': LaunchConfiguration('pos_z'),
            'pos_roll': LaunchConfiguration('pos_roll'),
            'pos_pitch': LaunchConfiguration('pos_pitch'),
            'pos_yaw': LaunchConfiguration('pos_yaw'),
            'include_realsense_camera': LaunchConfiguration('include_realsense_camera'),
            'rocker_differential': LaunchConfiguration('rocker_differential'),
            'include_terrain_slip_plugin': LaunchConfiguration('include_terrain_slip_plugin'),
            'add_velodyneHDL32E': LaunchConfiguration('add_velodyneHDL32E'),
            'lidar_organize_cloud': LaunchConfiguration('lidar_organize_cloud'),
            'include_wheels_terramechanic_model': LaunchConfiguration('include_wheels_terramechanic_model'),
            'terramechanics_config_path': LaunchConfiguration('terramechanics_config_path'),
        }.items()
    )

    # Joystick teleop (conditional)
    joystick_teleop = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_joystick')),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('robot4ws-teleop-joystick'),
                        'launch',
                        'controller.launch.py'
                    ])
                ]),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'ns_joystick': 'Archimede'
                }.items()
            )
        ]
    )

    # Keyboard teleop (conditional)
    keyboard_teleop = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_keyboard')),
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([
                    PathJoinSubstitution([
                        FindPackageShare('robot4ws_teleop_keyboard'),
                        'launch',
                        'teleop.launch.py'
                    ])
                ]),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'env': LaunchConfiguration('p314_env'),
                    'ns_keyboard': 'Archimede'
                }.items()
            )
        ]
    )

    return LaunchDescription(
        args + [
            gazebo_sim,
            joystick_teleop,
            keyboard_teleop
        ]
    )

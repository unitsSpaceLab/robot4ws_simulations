#!/usr/bin/env python3
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, ExecuteProcess, SetEnvironmentVariable, OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, EnvironmentVariable
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.descriptions import ParameterValue
from robot4ws_simulations.utils import generate_temp_world_with_xacro, find_world_file, find_colcon_package_share
import os
import subprocess
import shlex


def setup_world(context, *args, **kwargs):
    # resolve context values at run time
    base_world = find_world_file(
        LaunchConfiguration('world_name').perform(context),
        context.environment.get('GZ_SIM_RESOURCE_PATH', '')
    )

    gz_sim_args = LaunchConfiguration('gz_sim_args').perform(context)

    include_terramechanics = LaunchConfiguration(
        'include_wheels_terramechanic_model'
    ).perform(context).lower() == 'true'

    terramechanics_config_path = LaunchConfiguration(
        'terramechanics_config_path'
    ).perform(context)

    if include_terramechanics and not os.path.isdir(terramechanics_config_path):
        raise RuntimeError(
            'include_wheels_terramechanic_model is true, but terramechanics '
            f'config directory [{terramechanics_config_path}] does not exist.'
        )

    urdf_xml = subprocess.check_output(
        [
            "xacro", LaunchConfiguration('model').perform(context),
            f"include_plugins:={LaunchConfiguration('include_plugins').perform(context)}",
            f"use_dynamixel_msg:={LaunchConfiguration('use_dynamixel_msg').perform(context)}",
            f"include_realsense_camera:={LaunchConfiguration('include_realsense_camera').perform(context)}",
            f"rocker_differential:={LaunchConfiguration('rocker_differential').perform(context)}",
            f"include_terrain_slip_plugin:={LaunchConfiguration('include_terrain_slip_plugin').perform(context)}",
            f"add_velodyneHDL32E:={LaunchConfiguration('add_velodyneHDL32E').perform(context)}",
            f"lidar_organize_cloud:={LaunchConfiguration('lidar_organize_cloud').perform(context)}",
            f"include_wheels_terramechanic_model:={LaunchConfiguration('include_wheels_terramechanic_model').perform(context)}",
            f"terramechanics_config_path:={LaunchConfiguration('terramechanics_config_path').perform(context)}"
        ],
        text=True,
        env=dict(context.environment)
    )

    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': ParameterValue(urdf_xml, value_type=str),
            'use_sim_time': LaunchConfiguration('use_sim_time')
        }],
        remappings=[('/joint_states', '/Archimede/joint_states')],
        output='screen'
    )

    init_pose = (f"{LaunchConfiguration('pos_x').perform(context)}"
                f" {LaunchConfiguration('pos_y').perform(context)}"
                f" {LaunchConfiguration('pos_z').perform(context)}"
                f" {LaunchConfiguration('pos_roll').perform(context)}"
                f" {LaunchConfiguration('pos_pitch').perform(context)}"
                f" {LaunchConfiguration('pos_yaw').perform(context)}")

    # Generate temporary world file (including our robot)
    world_path, world_name, cleanup = generate_temp_world_with_xacro(
        base_world_path = base_world,
        urdf_xml = urdf_xml,
        model_name = 'Archimede',
        pose = init_pose,
        env=dict(context.environment)
    )

    # Store world name
    context.launch_configurations['world_entity_name'] = world_name

    # Gazebo
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim'] + shlex.split(gz_sim_args) + [world_path],
        output='screen'
    )

    # Cleanup tmp world on shutdown
    def cleanup_temp_world(context):
        cleanup()
        return []

    cleanup_handler = RegisterEventHandler(
        OnProcessExit(
            target_action=gz_sim,
            on_exit=[
                OpaqueFunction(function=cleanup_temp_world)
            ]
        )
    )

    return [robot_state_publisher, cleanup_handler, gz_sim]


def setup_bridge(context, *args, **kwargs):

    bridge_config_file = LaunchConfiguration(
        'bridge_config_file'
    ).perform(context)

    bridge_params = [{'use_sim_time': LaunchConfiguration('use_sim_time')}]

    bridge_remappings = []

    if bridge_config_file:
        # Use yaml bridge mapping
        if not os.path.isfile(bridge_config_file):
            raise RuntimeError(f'Bridge config file not found: [{bridge_config_file}]')

        bridge_params.append({'config_file': bridge_config_file})
        bridge_arguments = []

    else:
        # Use default bridge mapping

        # Retrieve world name
        world_name = context.launch_configurations['world_entity_name']

        bridge_arguments = [
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            '/Archimede/pose_ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/Archimede/joint_states@sensor_msgs/msg/JointState[gz.msgs.Model',
            '/Archimede/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/Archimede/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            f'/world/{world_name}/control@ros_gz_interfaces/srv/ControlWorld' # pause/unpause sim with 
                # $ ros2 service call /world/<world_name>/control ros_gz_interfaces/srv/ControlWorld "{world_control: {pause: false}}"
        ]

        if LaunchConfiguration('use_dynamixel_msg').perform(context).lower() == 'false':
            bridge_arguments.append('/Archimede/cmd_vel_motors@actuator_msgs/msg/Actuators]gz.msgs.Actuators')

        if LaunchConfiguration('include_realsense_camera').perform(context).lower() == 'true':
            bridge_arguments.extend([
                '/Archimede/rs_camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo',
                '/Archimede/rs_camera/depth_image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/Archimede/rs_camera/image@sensor_msgs/msg/Image[gz.msgs.Image',
                '/Archimede/rs_camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked'
            ])

        if LaunchConfiguration('add_velodyneHDL32E').perform(context).lower() == 'true':
            bridge_arguments.append('/Archimede/velodyne/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked')
            bridge_remappings.append(('/Archimede/velodyne/points', '/Archimede/velodyne_points'))

        if LaunchConfiguration('include_wheels_terramechanic_model').perform(context).lower() == 'true':
            bridge_arguments.extend([
                'terra/Archimede_bl_wheel_link/forces@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_br_wheel_link/forces@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_fl_wheel_link/forces@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_fr_wheel_link/forces@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_bl_wheel_link/state@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_br_wheel_link/state@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_fl_wheel_link/state@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V',
                'terra/Archimede_fr_wheel_link/state@ros_gz_interfaces/msg/Float32Array[gz.msgs.Float_V'
            ])
            bridge_remappings.extend([
                ('terra/Archimede_bl_wheel_link/forces', 'Archimede/bl_wheel_link_terramech_forces'),
                ('terra/Archimede_br_wheel_link/forces', 'Archimede/br_wheel_link_terramech_forces'),
                ('terra/Archimede_fl_wheel_link/forces', 'Archimede/fl_wheel_link_terramech_forces'),
                ('terra/Archimede_fr_wheel_link/forces', 'Archimede/fr_wheel_link_terramech_forces'),
                ('terra/Archimede_bl_wheel_link/state', 'Archimede/bl_wheel_link_terramech_state'),
                ('terra/Archimede_br_wheel_link/state', 'Archimede/br_wheel_link_terramech_state'),
                ('terra/Archimede_fl_wheel_link/state', 'Archimede/fl_wheel_link_terramech_state'),
                ('terra/Archimede_fr_wheel_link/state', 'Archimede/fr_wheel_link_terramech_state')
            ])

    # ROS-Gazebo bridge
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=bridge_params,
        arguments=bridge_arguments,
        remappings=bridge_remappings,
        output='screen'
    )

    return [bridge]


def generate_launch_description():
    pkg_share = FindPackageShare('robot4ws_description')
    pkg_plugins = FindPackageShare('robot4ws_gazebo_plugins')
    pkg_gz_terramechanics = find_colcon_package_share('gz_terramechanics')

    # Set Gazebo environment variables
    gz_resource_path = SetEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        [EnvironmentVariable('GZ_SIM_RESOURCE_PATH', default_value=''),
         os.pathsep,
         PathJoinSubstitution([pkg_share, '..']),
         os.pathsep,
         PathJoinSubstitution([pkg_share,'urdf','worlds'])]
    )

    gz_plugin_path_parts = [
        EnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', default_value=''),
        os.pathsep,
        PathJoinSubstitution([pkg_plugins, '..', '..', 'lib']),
    ]

    if pkg_gz_terramechanics is not None:
        gz_plugin_path_parts.extend([
            os.pathsep,
            os.path.join(pkg_gz_terramechanics, '..', '..', 'lib'),
        ])

    gz_plugin_path = SetEnvironmentVariable(
        'GZ_SIM_SYSTEM_PLUGIN_PATH',
        gz_plugin_path_parts
    )

    terramechanics_config_default = (
        os.path.join(pkg_gz_terramechanics, 'config')
        if pkg_gz_terramechanics is not None
        else ''
    )

    # Declare arguments
    args = [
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

    # Static TF
    static_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0.158679999951',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'Archimede_footprint',
            '--child-frame-id', 'Archimede_base_link'
        ],
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )

    # RViz
    rviz = GroupAction(
        condition=IfCondition(LaunchConfiguration('use_rviz')),
        actions=[
            Node(
                package='rviz2',
                executable='rviz2',
                parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
                output='screen'
            )
        ]
    )

    launch_description = LaunchDescription([
        gz_resource_path,
        gz_plugin_path,
    ] + args + [
        OpaqueFunction(function=setup_world),
        OpaqueFunction(function=setup_bridge),
        static_tf,
        rviz
    ])

    return launch_description

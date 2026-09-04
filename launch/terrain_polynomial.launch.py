"""Inspect the crawler reference configuration at one pose on PCD terrain."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('crawler_configuration_prediction')
    robot_config = os.path.join(share, 'config', 'Robot', 'default.yaml')
    robot_xacro = os.path.join(share, 'xacro', 'basic_crawler.xacro')

    arguments = [
        DeclareLaunchArgument(
            'pcd_path',
            default_value=os.path.join(share, 'pcd', 'krails.pcd'),
            description='Absolute path to the PCD terrain file.'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument(
            'show_rqt_robot_steering',
            default_value='true',
            description='Start rqt_robot_steering for moving the reference pose.'),
        DeclareLaunchArgument('map_length', default_value='10.0'),
        DeclareLaunchArgument('map_width', default_value='10.0'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
    ]

    gridmap = Node(
        package='crawler_configuration_prediction',
        executable='gridmap_publisher',
        name='gridmap_publisher',
        output='screen',
        parameters=[{
            'resolution': ParameterValue(
                LaunchConfiguration('resolution'), value_type=float),
            'frame_id': 'map',
            'max_x': ParameterValue(
                LaunchConfiguration('map_length'), value_type=float),
            'max_y': ParameterValue(
                LaunchConfiguration('map_width'), value_type=float),
            'pcd_path': LaunchConfiguration('pcd_path'),
            'pcd_frame_id': 'map',
            'publish_loaded_pointcloud': True,
        }])

    reference_pose = Node(
        package='crawler_configuration_prediction',
        executable='twist_based_2d_nav_goal',
        name='twist_based_2d_nav_goal',
        output='screen')

    robot_steering = Node(
        package='rqt_robot_steering',
        executable='rqt_robot_steering',
        name='rqt_robot_steering',
        condition=IfCondition(
            LaunchConfiguration('show_rqt_robot_steering')),
        output='screen')

    terrain_polynomial = Node(
        package='crawler_configuration_prediction',
        executable='terrain_polynomial',
        name='terrain_polynomial',
        output='screen',
        parameters=[robot_config, {
            'reference_type': 1,
            'method_body': 0,
            'method_flipper': 0,
            'map_resolution': ParameterValue(
                LaunchConfiguration('resolution'), value_type=float),
        }])

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                Command(['xacro ', robot_xacro]), value_type=str),
            'publish_frequency': 50.0,
        }])

    robot_frame_attachment = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='reference_robot_frame_attachment',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link_search_point',
            '--child-frame-id', 'base_footprint',
        ],
        output='screen')

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('show_rviz')),
        arguments=['-d', os.path.join(share, 'config', 'rviz', 'costmap.rviz')],
        output='screen')

    return LaunchDescription(arguments + [
        gridmap,
        reference_pose,
        robot_steering,
        terrain_polynomial,
        robot_state_publisher,
        robot_frame_attachment,
        rviz,
    ])

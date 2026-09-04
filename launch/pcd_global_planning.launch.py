"""PCD terrain -> configuration costmap -> global lattice path -> RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('crawler_configuration_prediction')
    robot_config = os.path.join(share, 'config', 'Robot', 'default.yaml')

    arguments = [
        DeclareLaunchArgument(
            'pcd_path',
            default_value=os.path.join(share, 'pcd', 'krails.pcd'),
            description='Absolute path to a PCD terrain file.'),
        DeclareLaunchArgument('show_rviz', default_value='true'),
        DeclareLaunchArgument('map_length', default_value='10.0'),
        DeclareLaunchArgument('map_width', default_value='4.0'),
        DeclareLaunchArgument('resolution', default_value='0.05'),
        DeclareLaunchArgument('start_x', default_value='-3.0'),
        DeclareLaunchArgument('start_y', default_value='-0.6'),
        DeclareLaunchArgument('start_yaw', default_value='0.0'),
        DeclareLaunchArgument('goal_x', default_value='3.0'),
        DeclareLaunchArgument('goal_y', default_value='0.6'),
        DeclareLaunchArgument('goal_yaw', default_value='0.0'),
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

    costmap = Node(
        package='crawler_configuration_prediction',
        executable='global_costmap_builder',
        name='global_costmap_builder',
        output='screen',
        parameters=[robot_config, {
            'input_topic': '/grid_map',
            'output_topic': '/global/costmap',
            'height_layer': 'elevation',
            'auto_build_costmap': True,
            'xy_step': ParameterValue(
                LaunchConfiguration('resolution'), value_type=float),
            'yaw_bins': 12,
            'yaw_min': -90.0,
            'yaw_max': 90.0,
            'publish_rate': 0.0,
            'search_window.enable': True,
            'search_window.center_x': 0.0,
            'search_window.center_y': 0.0,
            'search_window.length': ParameterValue(
                LaunchConfiguration('map_length'), value_type=float),
            'search_window.width': ParameterValue(
                LaunchConfiguration('map_width'), value_type=float),
            'debug.enable': False,
            'debug.nav_goal_enable': False,
        }])

    planner = Node(
        package='crawler_configuration_prediction',
        executable='lattice_astar',
        name='gridmap_lattice_astar',
        output='screen',
        parameters=[{
            'input_topic': '/global/costmap',
            'goal_topic': '/move_base_simple/goal',
            'alternate_goal_topic': '/goal_pose',
            'use_odom_start': False,
            'use_parameter_goal': True,
            'best_effort_path': False,
            'replan_on_map_update': False,
            'start.x': ParameterValue(
                LaunchConfiguration('start_x'), value_type=float),
            'start.y': ParameterValue(
                LaunchConfiguration('start_y'), value_type=float),
            'start.yaw': ParameterValue(
                LaunchConfiguration('start_yaw'), value_type=float),
            'goal.x': ParameterValue(
                LaunchConfiguration('goal_x'), value_type=float),
            'goal.y': ParameterValue(
                LaunchConfiguration('goal_y'), value_type=float),
            'goal.yaw': ParameterValue(
                LaunchConfiguration('goal_yaw'), value_type=float),
            'elevation_layer': 'elevation_in',
            'max_pitch_angle_deg': 60.0,
            'max_roll_angle_deg': 40.0,
            'enforce_attitude_limits': True,
            'enforce_edge_zdiff': True,
            'zdiff_max': 0.50,
            'edge_sample': 0.05,
            'lattice.step': 0.10,
            'lattice.dyaw': 0.261799388,
            'lattice.yaw_bins': 12,
            'lattice.w_rot': 0.1,
            'lattice.goal_xy_tol': 0.10,
            'lattice.goal_yaw_tol': 0.27,
            'lattice.log_every': 0,
            'viz.enable': True,
            'viz.every': 5000,
            'path_interpolation_step': 0.05,
        }])

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        condition=IfCondition(LaunchConfiguration('show_rviz')),
        arguments=['-d', os.path.join(share, 'config', 'rviz', 'costmap.rviz')],
        output='screen')

    return LaunchDescription(arguments + [gridmap, costmap, planner, rviz])

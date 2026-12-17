from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value='config.yaml'),
        DeclareLaunchArgument('panel', default_value='true'),
        Node(
            package='calibration_manager',
            executable='calibration_manager',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='ifc',
            executable='calibration_panel',
            parameters=[params_file],
            output='screen',
            condition=IfCondition(LaunchConfiguration('panel')),
        ),
        Node(
            package='camera_estimator',
            executable='camera_estimator',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='delay_estimator',
            executable='delay_estimator',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='feature_tracker',
            executable='feature_tracker',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='horizon_detection',
            executable='horizon_detection',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='mavlink_bridge',
            executable='mavlink_bridge',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='stream_telemetry',
            executable='stream_telemetry',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='terrain_model',
            executable='terrain_model',
            parameters=[params_file],
            output='screen',
        ),
        Node(
            package='telemetry_synchronizer',
            executable='telemetry_synchronizer',
            parameters=[params_file],
            output='screen',
        ),
    ])

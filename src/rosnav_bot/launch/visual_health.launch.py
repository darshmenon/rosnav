"""Tracking-health speed mask: tracking_lost_monitor.py + visual_health_map.py.

ros2 launch rosnav_bot visual_health.launch.py image_topic:=/camera/image_raw state_path:=/tmp/health.npz
Point the Nav2 speed filter's mask topic at /gs/speed_filter_mask (the same topic camera_terrain_speed_mask.py uses).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    image = LaunchConfiguration('image_topic')
    state = LaunchConfiguration('state_path')
    return LaunchDescription([
        DeclareLaunchArgument('image_topic', default_value='/camera/image_raw'),
        DeclareLaunchArgument('state_path', default_value='', description='.npz file to load and save the learned grid'),
        Node(package='rosnav_bot', executable='tracking_lost_monitor.py', name='tracking_lost_monitor', output='screen'),
        Node(package='rosnav_bot', executable='visual_health_map.py', name='visual_health_map', output='screen',
             parameters=[{'image_topic': image, 'state_path': state}]),
    ])

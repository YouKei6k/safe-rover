"""순찰 노드 실행. Nav2(지도·위치 추정·navigate_to_pose)는 팀원 1의 방식으로 먼저 켠다.

ros2 launch safe_rover_patrol patrol.launch.py
ros2 launch safe_rover_patrol patrol.launch.py points:=/경로/다른_points.yaml
전체 실행: ros2 launch safe_rover_bringup demo.launch.py patrol:=real
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default = os.path.join(get_package_share_directory('safe_rover_patrol'), 'config', 'points.yaml')
    return LaunchDescription([
        DeclareLaunchArgument('points', default_value=default, description='지점 좌표 YAML'),
        Node(package='safe_rover_patrol', executable='patrol_node', name='safe_rover_patrol',
             output='screen', parameters=[LaunchConfiguration('points')]),
    ])

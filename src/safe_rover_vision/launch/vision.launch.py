"""SAFE ROVER 비전 쪽 실행: 탐지·위험 판단(detector) + 위험 시 정지(risk_stop) + 팔 자세 서비스(arm_pose).

ros2 launch safe_rover_vision vision.launch.py
ros2 launch safe_rover_vision vision.launch.py stop:=false            # 정지 노드 없이 (탐지만 시험)
ros2 launch safe_rover_vision vision.launch.py arm:=false             # 팔 자세 서비스 없이
ros2 launch safe_rover_vision vision.launch.py cmd_vel_topic:=/cmd_vel  # 바퀴 속도 토픽이 다를 때
전체 실행(bringup)에서는 이 파일을 IncludeLaunchDescription으로 포함하면 된다.
카메라(depth_camera.launch.py depth_registration:=true)와 controller.launch.py는 따로 켠다.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument('model_path', default_value='/home/ubuntu/share/tmp/saferover_models/ppe_v4_320.onnx'),
        DeclareLaunchArgument('threads', default_value='3', description='onnxruntime 스레드'),
        DeclareLaunchArgument('pose_gate', default_value='true', description='팔이 PATROL 자세일 때만 위험 판단'),
        DeclareLaunchArgument('idle_period', default_value='1.0', description='주행 중 탐지 간격(초), 0이면 매 프레임. 관리자 화면이 1.5초 넘은 상자를 지우므로 1.5 미만'),
        DeclareLaunchArgument('min_period', default_value='0.0', description='위험 판단 중(팔 PATROL) 탐지 최소 간격(초), 0이면 매 프레임'),
        DeclareLaunchArgument('ppe_confirm_frames', default_value='5', description='보호구 판정을 확정할 연속 프레임 수'),
        DeclareLaunchArgument('stop', default_value='true', description='위험 시 정지 노드(risk_stop) 실행'),
        DeclareLaunchArgument('stop_level', default_value='1', description='1: 주의부터 정지, 2: 위험만'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/controller/cmd_vel'),
        DeclareLaunchArgument('arm', default_value='true', description='팔 자세 서비스(/safe_rover/set_arm_pose) 실행'),
    ]
    c = LaunchConfiguration
    detector = Node(
        package='safe_rover_vision', executable='detector', name='safe_rover_detector', output='screen',
        parameters=[{
            'model_path': c('model_path'),
            'threads': c('threads'),
            'pose_gate': c('pose_gate'),
            'idle_period': c('idle_period'),
            'min_period': c('min_period'),
            'ppe_confirm_frames': c('ppe_confirm_frames'),
        }])
    stop = Node(
        package='safe_rover_vision', executable='risk_stop', name='safe_rover_risk_stop', output='screen',
        condition=IfCondition(c('stop')),
        parameters=[{
            'stop_level': c('stop_level'),
            'cmd_vel_topic': c('cmd_vel_topic'),
        }])
    arm = Node(
        package='safe_rover_vision', executable='arm_pose', name='safe_rover_arm_pose', output='screen',
        condition=IfCondition(c('arm')))
    return LaunchDescription(args + [detector, stop, arm])

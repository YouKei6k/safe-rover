"""SAFE ROVER 전체 실행 (중간 점검·시연용).

ros2 launch safe_rover_bringup demo.launch.py                    # 순찰 = 가짜 순찰 노드(Plan B)
ros2 launch safe_rover_bringup demo.launch.py patrol:=real       # 순찰 = 팀원 1 순찰 launch
ros2 launch safe_rover_bringup demo.launch.py camera:=false      # 이미 켜진 것은 false로 빼기

켜지는 것: 카메라(깊이 정렬) · controller(바퀴·팔·부저) · rosbridge(액션·서비스 별도 스레드) · web_video_server(관리자 영상 8080)
         · 부저 노드 · 비전(탐지 v4 + 위험 시 정지 + 팔 자세 서비스) · 순찰 노드
먼저 할 것(로봇 본체, 매번): sudo systemctl stop start_app_node.service
켠 뒤: 관리자 화면 ws://192.168.0.7:9090 연결 → 순찰 시작. 팔은 순찰 노드가 지점에서 PATROL로 올림
       (가짜 순찰 노드는 팔을 안 움직이므로 Plan B에서는 arm_patrol을 한 번 보냄)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition, LaunchConfigurationEquals
from launch.launch_description_sources import AnyLaunchDescriptionSource, PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def share(pkg, *path):
    return os.path.join(get_package_share_directory(pkg), *path)


def generate_launch_description():
    c = LaunchConfiguration
    args = [
        DeclareLaunchArgument('camera', default_value='true', description='깊이 카메라(depth_registration:=true)'),
        DeclareLaunchArgument('camera_fps', default_value='15', description='컬러·깊이 fps (기본 30 → 15, CPU 절약 12/11)'),
        DeclareLaunchArgument('camera_extra', default_value='false', description='점구름·적외선 켜기 (안 씀, 기본 끔)'),
        DeclareLaunchArgument('controller', default_value='true', description='controller.launch.py'),
        DeclareLaunchArgument('rosbridge', default_value='true', description='rosbridge 9090'),
        DeclareLaunchArgument('video', default_value='true', description='web_video_server 8080 (관리자 화면 영상, 12/15)'),
        DeclareLaunchArgument('alarm', default_value='true', description='부저 노드 field_alarm'),
        DeclareLaunchArgument('vision', default_value='true', description='탐지·위험 시 정지·팔 자세 서비스'),
        DeclareLaunchArgument('stop', default_value='true', description='위험 시 정지(risk_stop)'),
        DeclareLaunchArgument('model_path', default_value='/home/ubuntu/share/tmp/saferover_models/ppe_v4_320_int8.onnx',
                              description='탐지 모델. INT8(12/14, 로봇 131 ms) / 원래 FP32는 ppe_v4_320.onnx(272 ms)'),
        DeclareLaunchArgument('threads', default_value='2', description='탐지 onnxruntime 스레드'),
        DeclareLaunchArgument('min_period', default_value='1.0', description='위험 판단 중 탐지 최소 간격(초), 0이면 매 프레임'),
        DeclareLaunchArgument('idle_period', default_value='1.0', description='팔이 PATROL이 아닐 때 탐지 간격(초)'),
        DeclareLaunchArgument('ppe_confirm_frames', default_value='2', description='보호구 판정 확정 연속 프레임 수'),
        DeclareLaunchArgument('patrol', default_value='mock', description='mock(가짜 순찰, Plan B) / real(팀원 1) / none'),
        DeclareLaunchArgument('patrol_launch', default_value='patrol.launch.py',
                              description='patrol:=real일 때 safe_rover_patrol/launch 안의 파일 이름'),
        DeclareLaunchArgument('vision_delay', default_value='5.0', description='카메라·controller가 뜬 뒤 비전을 켤 때까지(초)'),
    ]

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('peripherals', 'launch', 'depth_camera.launch.py')),
        launch_arguments={'depth_registration': 'true', 'color_fps': c('camera_fps'), 'depth_fps': c('camera_fps'),
                          'enable_point_cloud': c('camera_extra'), 'enable_ir': c('camera_extra')}.items(),
        condition=IfCondition(c('camera')))
    controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('controller', 'launch', 'controller.launch.py')),
        condition=IfCondition(c('controller')))
    rosbridge = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(share('rosbridge_server', 'launch', 'rosbridge_websocket_launch.xml')),
        launch_arguments={'send_action_goals_in_new_thread': 'true',
                          'call_services_in_new_thread': 'true'}.items(),
        condition=IfCondition(c('rosbridge')))
    # 관리자 화면 영상: rosbridge(Python, base64) 대신 C++ 서버가 MJPEG로 바로 보냄 → 순찰 상태·버튼이 영상에 밀리지 않음
    video = Node(package='web_video_server', executable='web_video_server', name='web_video_server', output='screen',
                 parameters=[{'port': 8080}], condition=IfCondition(c('video')))
    alarm = Node(package='safe_rover_alert', executable='field_alarm', name='safe_rover_field_alarm',
                 output='screen', condition=IfCondition(c('alarm')))
    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(share('safe_rover_vision', 'launch', 'vision.launch.py')),
        launch_arguments={'stop': c('stop'), 'model_path': c('model_path'), 'threads': c('threads'), 'min_period': c('min_period'),
                          'idle_period': c('idle_period'), 'ppe_confirm_frames': c('ppe_confirm_frames')}.items(),
        condition=IfCondition(c('vision')))
    # 관리자 화면 순찰 버튼 → /safe_rover/patrol_cmd(글자) → 이 노드가 로봇 안에서 순찰 액션을 보냄 (rosbridge 액션 오류 회피, 12/15)
    patrol_cmd = Node(package='safe_rover_bringup', executable='patrol_cmd', name='safe_rover_patrol_cmd', output='screen')
    mock = Node(package='safe_rover_bringup', executable='mock_patrol', name='mock_patrol', output='screen',
                condition=LaunchConfigurationEquals('patrol', 'mock'))
    real = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([share('safe_rover_patrol'), '/launch/', c('patrol_launch')]),
        condition=LaunchConfigurationEquals('patrol', 'real'))

        # 팔 PATROL 자세. -w 2: controller와 detector가 둘 다 받을 준비가 된 뒤 보냄 (detector가 못 받으면 위험 판단을 안 함)
    arm_patrol = ExecuteProcess(
        cmd=['ros2', 'topic', 'pub', '--once', '-w', '2',
             '/ros_robot_controller/bus_servo/set_position', 'ros_robot_controller_msgs/msg/ServosPosition',
             '{duration: 3.0, position: [{id: 1, position: 500}, {id: 2, position: 600}, {id: 3, position: 250}, '
             '{id: 4, position: 317}, {id: 5, position: 500}]}'],
        output='screen', condition=IfCondition(c('vision')))

    later = TimerAction(period=c('vision_delay'), actions=[vision, mock, real, arm_patrol])
    return LaunchDescription(args + [camera, controller, rosbridge, video, alarm, patrol_cmd, later])

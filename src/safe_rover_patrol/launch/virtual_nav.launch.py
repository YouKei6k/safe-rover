"""Nav2 on the hand-drawn virtual_map, without AMCL.

The drawn walls do not match what the LiDAR sees, so the pose comes from odometry only:
put the robot on the taped start pose BEFORE launching, and relaunch after moving it by hand.
"""
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import LoadComposableNodes, Node
from launch_ros.descriptions import ComposableNode

MAP_YAML = '/home/ubuntu/ros2_ws/src/slam/maps/virtual_map_v4.yaml'
HERE = os.path.dirname(os.path.abspath(__file__))
LENGTH, WIDTH = 0.35, 0.28  # robot body [m]; measured 0.35 x 0.25, width has some margin
MAX_LINEAR, MAX_ANGULAR = 0.15, 0.6  # [m/s], [rad/s]


def edit_params(p, map_yaml, bt_xml):
    """Change the vendor Nav2 parameters in place."""
    def node(name):
        return p[name]['ros__parameters']

    x, y = LENGTH / 2, WIDTH / 2
    for name in ('local_costmap', 'global_costmap'):
        costmap = p[name][name]['ros__parameters']
        del costmap['robot_radius']  # vendor value is 0.05 m, far smaller than the robot
        costmap['footprint'] = f'[[{x}, {y}], [{x}, {-y}], [{-x}, {-y}], [{-x}, {y}]]'

    node('map_server')['yaml_filename'] = map_yaml
    node('planner_server')['GridBased']['allow_unknown'] = False
    # No recovery behaviors: the default tree spins 90 deg and backs up, but the rear LiDAR view is cut.
    node('bt_navigator')['default_nav_to_pose_bt_xml'] = bt_xml

    controller = node('controller_server')
    controller['progress_checker'].update(required_movement_radius=0.2, movement_time_allowance=20.0)
    # Any arrival heading is fine: patrol.py turns toward the next point itself.
    controller['general_goal_checker'].update(xy_goal_tolerance=0.15, yaw_goal_tolerance=6.28)
    follow = controller['FollowPath']
    follow.update(max_vel_x=MAX_LINEAR, max_speed_xy=MAX_LINEAR, max_vel_theta=MAX_ANGULAR, xy_goal_tolerance=0.15)
    follow['critics'] = ['ObstacleFootprint' if c == 'BaseObstacle' else c for c in follow['critics']]
    follow['ObstacleFootprint.scale'] = follow.pop('BaseObstacle.scale')

    node('velocity_smoother')['max_velocity'] = [MAX_LINEAR, 0.0, MAX_ANGULAR]
    node('velocity_smoother')['min_velocity'] = [-MAX_LINEAR, 0.0, -MAX_ANGULAR]
    node('behavior_server')['max_rotational_vel'] = MAX_ANGULAR
    return p


def write_params():
    config = os.path.join(share('navigation'), 'config')
    bt_xml = os.path.join(share('nav2_bt_navigator'), 'behavior_trees', 'navigate_w_replanning_time.xml')
    for path in (MAP_YAML, bt_xml):
        if not os.path.exists(path):
            raise FileNotFoundError(path)

    params = {}
    for name in ('nav2_params.yaml', 'nav2_controller_dwb.yaml'):
        with open(os.path.join(config, name), encoding='utf-8') as f:
            params.update(yaml.safe_load(f))
    with tempfile.NamedTemporaryFile('w', prefix='virtual_nav_', suffix='.yaml', delete=False) as f:
        yaml.safe_dump(edit_params(params, MAP_YAML, bt_xml), f)
    return f.name


def generate_launch_description():
    params = write_params()
    with open(os.path.join(HERE, 'patrol_points.yaml'), encoding='utf-8') as f:
        start = yaml.safe_load(f)['start']

    def component(package, plugin, name, remappings=()):
        return ComposableNode(package=package, plugin=plugin, name=name,
                              parameters=[params], remappings=list(remappings))

    nodes = [
        component('nav2_map_server', 'nav2_map_server::MapServer', 'map_server'),
        component('nav2_controller', 'nav2_controller::ControllerServer', 'controller_server',
                  [('cmd_vel', 'cmd_vel_nav')]),
        component('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
        component('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server'),
        component('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
        component('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother', 'velocity_smoother',
                  [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
    ]
    manager = ComposableNode(
        package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
        name='lifecycle_manager_navigation',
        parameters=[{'autostart': True, 'node_names': [
            'map_server', 'controller_server', 'planner_server',
            'behavior_server', 'bt_navigator', 'velocity_smoother']}])

    return LaunchDescription([
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share('slam'), 'launch/include/robot.launch.py')),
            launch_arguments={'sim': 'false', 'use_joy': 'false', 'robot_name': '/', 'master_name': '/'}.items()),
        ExecuteProcess(cmd=['python3', os.path.join(HERE, 'heading_hold.py'),
                            str(start['x']), str(start['y']), str(math.radians(start['yaw']))], output='screen'),
        # Same delay as the vendor launch: odometry and LiDAR must be up first.
        TimerAction(period=10.0, actions=[
            Node(package='rclcpp_components', executable='component_container_isolated',
                 name='nav2_container', parameters=[params], output='screen'),
            LoadComposableNodes(target_container='/nav2_container',
                                composable_node_descriptions=nodes + [manager]),
        ]),
    ])

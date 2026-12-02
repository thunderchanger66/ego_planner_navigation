"""Plan in FAST-LIO's continuous local frame using Gazebo simulation time."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    args = {
        'use_sim_time': 'true',
        'planning_frame': 'lidar',
        'drone_id': '0',
        'map_size_x': '80.0',
        'map_size_y': '80.0',
        'map_size_z': '10.5',
        'odom_topic': '/fastlio2/lio_odom',
        'cloud_topic': '/inspection/ego_cloud',
        'static_cloud_topic': '/inspection/ego_static_cloud',
        'wait_for_stable_px4': 'false',
        'max_vel': '1.0',
        'max_acc': '0.8',
        'max_jerk': '2.0',
        'lambda_smooth': '2.0',
        'planning_horizon': '7.5',
        'obstacle_inflation': '0.45',
        'collision_clearance': '0.65',
        'min_flight_height': '0.25',
        'goal_tolerance': '0.05',
        'replan_prediction_enabled': 'false',
        'replan_prediction_model': 'cv',
        'replan_switch_lead_sec': '0.20',
        'replan_max_switch_lateness_sec': '0.04',
        'replan_max_state_age_sec': '0.30',
        'replan_max_prediction_sec': '0.45',
        'replan_max_map_age_sec': '0.50',
        'replan_max_switch_position_error': '0.20',
        'replan_max_switch_velocity_error': '0.40',
    }
    cfg = {name: LaunchConfiguration(name) for name in args}
    advanced = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ego_planner'), 'launch', 'advanced_param.launch.py')),
        launch_arguments={
            'use_sim_time': cfg['use_sim_time'],
            'planning_frame': cfg['planning_frame'],
            'drone_id': cfg['drone_id'],
            'map_size_x_': cfg['map_size_x'],
            'map_size_y_': cfg['map_size_y'],
            'map_size_z_': cfg['map_size_z'],
            'odometry_topic': cfg['odom_topic'],
            'cloud_topic': cfg['cloud_topic'],
            'static_cloud_topic': cfg['static_cloud_topic'],
            'static_cloud_topic': cfg['static_cloud_topic'],
            'wait_for_stable_px4': cfg['wait_for_stable_px4'],
            'max_vel': cfg['max_vel'],
            'max_acc': cfg['max_acc'],
            'max_jerk': cfg['max_jerk'],
            'lambda_smooth': cfg['lambda_smooth'],
            'planning_horizon': cfg['planning_horizon'],
            'obstacle_inflation': cfg['obstacle_inflation'],
            'collision_clearance': cfg['collision_clearance'],
            'min_flight_height': cfg['min_flight_height'],
            'goal_tolerance': cfg['goal_tolerance'],
            **{name: cfg[name] for name in (
                'replan_prediction_enabled', 'replan_prediction_model',
                'replan_switch_lead_sec', 'replan_max_switch_lateness_sec',
                'replan_max_state_age_sec', 'replan_max_prediction_sec',
                'replan_max_map_age_sec', 'replan_max_switch_position_error',
                'replan_max_switch_velocity_error')},
            **{key: cfg[key] for key in (
                'replan_switch_lead_sec', 'replan_max_switch_lateness_sec',
                'replan_max_state_age_sec', 'replan_max_prediction_sec', 'replan_max_map_age_sec',
                'replan_max_switch_position_error', 'replan_max_switch_velocity_error')},
            'use_distinctive_trajs': 'True',
            'flight_type': '1',
        }.items(),
    )
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value) for name, value in args.items()],
        advanced,
        # The MID-360 is physically mounted at yaw pi, but the simulator plugin
        # applies output_yaw=pi to both ROS cloud and IMU. FAST-LIO's body frame
        # therefore already aligns with X500 base_link; only the 0.08 m offset remains.
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='mid360_body_to_base_link',
            arguments=['--x', '0', '--y', '0', '--z', '-0.08',
                       '--yaw', '0', '--pitch', '0', '--roll', '0',
                       '--frame-id', 'body', '--child-frame-id', 'base_link'],
            parameters=[{'use_sim_time': cfg['use_sim_time']}],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            name='mid360_body_to_livox_frame',
            arguments=['--frame-id', 'body', '--child-frame-id', 'livox_frame'],
            parameters=[{'use_sim_time': cfg['use_sim_time']}],
        ),
        Node(
            package='ego_planner', executable='traj_server',
            name=['drone_', cfg['drone_id'], '_traj_server'], output='screen',
            remappings=[
                ('position_cmd', ['drone_', cfg['drone_id'], '_planning/pos_cmd']),
                ('planning/bspline', ['drone_', cfg['drone_id'], '_planning/bspline']),
            ],
            parameters=[{'traj_server/time_forward': 1.0,
                         # ROS sensor axes are plugin-corrected into base_link.
                         'traj_server/initial_yaw': 0.0,
                         'use_sim_time': cfg['use_sim_time'],
                         'planning_frame': cfg['planning_frame']}],
        ),
    ])

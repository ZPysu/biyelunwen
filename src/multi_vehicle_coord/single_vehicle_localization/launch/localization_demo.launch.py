"""启动已知地图、车辆、Pure Pursuit 与单车粒子滤波定位。"""

import launch
import launch_ros
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    localization_share = get_package_share_directory('single_vehicle_localization')
    vehicle_share = get_package_share_directory('veh_model_description')

    # 地图元信息（分辨率/原点/阈值）来自 test_field.yaml，避免与地图发布器硬编码不一致。
    with open(vehicle_share + '/maps/test_field.yaml', 'r', encoding='utf-8') as stream:
        map_config = yaml.safe_load(stream)
    localization_yaml = localization_share + '/config/localization.yaml'

    arguments = [
        launch.actions.SetEnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE', launch.substitutions.EnvironmentVariable(
                'FASTRTPS_DEFAULT_PROFILES_FILE',
                default_value=localization_share + '/config/depth_transport.xml')),
        launch.actions.DeclareLaunchArgument(
            'world', default_value=vehicle_share + '/world/test_field.world'),
        launch.actions.DeclareLaunchArgument(
            'gps_noise_stddev', default_value='2.0',
            choices=['0.0', '0.5', '2.0', '5.0']),
        launch.actions.DeclareLaunchArgument(
            'use_lidar', default_value='true', choices=['true', 'false']),
        launch.actions.DeclareLaunchArgument(
            'gui', default_value='true', choices=['true', 'false']),
        launch.actions.DeclareLaunchArgument(
            'rviz', default_value='true', choices=['true', 'false']),
        launch.actions.DeclareLaunchArgument(
            'path_type', default_value='combined',
            choices=['straight', 'arc', 'combined']),
        launch.actions.DeclareLaunchArgument('particle_count', default_value='500'),
        launch.actions.DeclareLaunchArgument('random_seed', default_value='42'),
        launch.actions.DeclareLaunchArgument(
            'record_metrics', default_value='false', choices=['true', 'false']),
        launch.actions.DeclareLaunchArgument(
            'metrics_output', default_value='/tmp/localization_metrics.csv'),
        launch.actions.DeclareLaunchArgument(
            'enu_to_map_yaw_deg', default_value='0.0'),
    ]

    vehicle = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [vehicle_share, '/launch/gazebo_sim.launch.py']),
        launch_arguments={
            'world': launch.substitutions.LaunchConfiguration('world'),
            'gps_noise_stddev': launch.substitutions.LaunchConfiguration(
                'gps_noise_stddev'),
            'gui': launch.substitutions.LaunchConfiguration('gui'),
        }.items())

    map_to_odom = launch_ros.actions.Node(
        package='tf2_ros', executable='static_transform_publisher',
        name='map_to_odom',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'])

    map_publisher = launch_ros.actions.Node(
        package='single_vehicle_localization',
        executable='known_map_publisher',
        parameters=[{
            'use_sim_time': True,
            'map_file': vehicle_share + '/maps/test_field.pgm',
            'map_resolution': map_config['resolution'],
            'map_origin_x': map_config['origin'][0],
            'map_origin_y': map_config['origin'][1],
            'occupied_thresh': map_config['occupied_thresh'],
            'free_thresh': map_config['free_thresh'],
            'negate': map_config['negate'],
        }])

    gps_converter = launch_ros.actions.Node(
        package='single_vehicle_localization', executable='gps_to_local',
        parameters=[localization_yaml, {
            'use_sim_time': True,
            'enu_to_map_yaw_deg': launch.substitutions.LaunchConfiguration(
                'enu_to_map_yaw_deg'),
            'gps_noise_stddev': launch.substitutions.LaunchConfiguration(
                'gps_noise_stddev'),
        }])

    frontend = launch_ros.actions.Node(
        package='single_vehicle_localization', executable='motion_frontend',
        parameters=[localization_share + '/config/motion_gazebo.yaml'])

    particle_filter = launch_ros.actions.Node(
        package='single_vehicle_localization',
        executable='particle_filter_node',
        parameters=[localization_yaml, {
            'use_sim_time': True,
            'use_motion_window': True,
            'particle_count': launch.substitutions.LaunchConfiguration(
                'particle_count'),
            'random_seed': launch.substitutions.LaunchConfiguration('random_seed'),
            'use_lidar': launch.substitutions.LaunchConfiguration('use_lidar'),
        }])

    controller = launch_ros.actions.Node(
        package='pure_pursuit_controller', executable='pure_pursuit_node',
        parameters=[{'use_sim_time': True, 'wait_for_motion': True}])
    path_publisher = launch_ros.actions.Node(
        package='pure_pursuit_controller', executable='demo_path_publisher.py',
        parameters=[{
            'use_sim_time': True,
            'path_type': launch.substitutions.LaunchConfiguration('path_type'),
        }])

    metrics = launch_ros.actions.Node(
        package='single_vehicle_localization', executable='localization_metrics.py',
        parameters=[{
            'use_sim_time': True,
            'output_file': launch.substitutions.LaunchConfiguration(
                'metrics_output'),
            'gps_noise_stddev': launch.substitutions.LaunchConfiguration(
                'gps_noise_stddev'),
            'random_seed': launch.substitutions.LaunchConfiguration('random_seed'),
            'use_lidar': launch.substitutions.LaunchConfiguration('use_lidar'),
        }],
        condition=IfCondition(launch.substitutions.LaunchConfiguration('record_metrics')))

    rviz = launch_ros.actions.Node(
        package='rviz2', executable='rviz2',
        arguments=['-d', localization_share + '/rviz/localization.rviz'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(launch.substitutions.LaunchConfiguration('rviz')))

    return launch.LaunchDescription(arguments + [
        vehicle, map_to_odom, map_publisher, gps_converter, frontend, particle_filter,
        controller, path_publisher, metrics, rviz])

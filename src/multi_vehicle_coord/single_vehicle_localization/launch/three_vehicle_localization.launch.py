"""三车共享独立定位，各车在本地使用 UWB 修正，保留独立输出。"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


# test_field 空闲区域内的后轴中心起始位姿，单位 m、rad。
# 同一组已知先验同时配置生成位置与 PF 初值，运行中定位器不订阅真值。
STARTS = [('veh1', -7.0, -5.0, 0.0),
          ('veh2', -6.0, 0.0, 0.0),
          ('veh3', -7.0, 5.0, 0.0)]


def generate_launch_description():
    return build_fleet(STARTS)


def build_fleet(starts, gps_default='2.0', gps_output='gps/local_pose'):
    # 仅区域退化工况将转换结果先送至仿真辅助节点，普通入口继续直连 PF。
    gps_remaps = [] if gps_output == 'gps/local_pose' else [('gps/local_pose', gps_output)]
    package = 'single_vehicle_localization'
    local = Path(get_package_share_directory(package))
    vehicle = Path(get_package_share_directory('veh_model_description'))
    params = yaml.safe_load((local / 'config/localization.yaml').read_text(encoding='utf-8'))
    grid = yaml.safe_load((vehicle / 'maps/test_field.yaml').read_text(encoding='utf-8'))
    noise = LaunchConfiguration('gps_noise_stddev')
    ids = [name for name, *_ in starts]
    actions = [
        SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE', EnvironmentVariable(
            'FASTRTPS_DEFAULT_PROFILES_FILE', default_value=str(local / 'config/depth_transport.xml'))),
        DeclareLaunchArgument('simulate_uwb', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('range_stddev_m', default_value='0.10'),
        Node(package=package, executable='uwb_range_simulator',
             condition=IfCondition(LaunchConfiguration('simulate_uwb')),
             parameters=[{'use_sim_time': True, 'vehicle_ids': ids,
                          'range_stddev_m': ParameterValue(
                              LaunchConfiguration('range_stddev_m'), value_type=float)}]),
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('use_lidar', default_value='true', choices=['true', 'false']),
        DeclareLaunchArgument('gps_noise_stddev', default_value=gps_default,
                              choices=['0.0', '0.5', '2.0', '5.0']),
        Node(package=package, executable='known_map_publisher', parameters=[{
            'use_sim_time': True,
            'map_file': str(vehicle / 'maps' / grid['image']),
            'map_resolution': grid['resolution'],
            'map_origin_x': grid['origin'][0], 'map_origin_y': grid['origin'][1],
            'occupied_thresh': grid['occupied_thresh'], 'free_thresh': grid['free_thresh'],
            'negate': grid['negate'],
        }]),
    ]

    for index, (name, x, y, yaw) in enumerate(starts):
        # 单车 YAML 的节点选择器不匹配带命名空间的节点，逐车复制参数。
        gps = dict(params['gps_to_local']['ros__parameters'])
        gps.update(use_sim_time=True, gps_noise_stddev=ParameterValue(noise, value_type=float))
        pf = dict(params['particle_filter_node']['ros__parameters'])
        pf.update(use_sim_time=True, use_motion_window=True,
                  vehicle_id=name, peer_ids=[peer for peer in ids if peer != name],
                  initial_x=x, initial_y=y, initial_yaw=yaw,
                  random_seed=pf['random_seed'] + index,
                  use_lidar=ParameterValue(LaunchConfiguration('use_lidar'), value_type=bool))

        # 隔离 include 的启动参数，只有第一辆车启动共享仿真服务器。
        actions.append(GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(vehicle / 'launch/gazebo_sim.launch.py')),
                launch_arguments={
                    'start_gazebo': 'true' if index == 0 else 'false',
                    'gui': LaunchConfiguration('gui'),
                    'world': str(vehicle / 'world/test_field.world'),
                    'vehicle_name': name, 'vehicle_namespace': name, 'frame_prefix': name,
                    'spawn_x': str(x), 'spawn_y': str(y), 'spawn_yaw': str(yaw),
                    'with_motion_frontend': 'true', 'gps_noise_stddev': noise,
                }.items()),
            # Gazebo 世界型里程计与地图同原点，起点偏移已在模型位姿中。
            # 此 TF 仅供仿真展示，PF 不读取 odom 或 TF。
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=name, name='map_to_odom', parameters=[{'use_sim_time': True}],
                 arguments=['--frame-id', 'map', '--child-frame-id', name + '/odom']),
            Node(package=package, executable='gps_to_local', namespace=name,
                 parameters=[gps], remappings=gps_remaps, output='screen'),
            Node(package=package, executable='particle_filter_node', namespace=name,
                 parameters=[pf], output='screen'),
        ]))
    return LaunchDescription(actions)

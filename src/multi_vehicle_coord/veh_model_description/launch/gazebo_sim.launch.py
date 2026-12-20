import math
import re
import runpy
import zlib
from pathlib import Path

import launch
import launch_ros
import xacro
import yaml
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.parameter_descriptions import ParameterValue


def _vehicle(context, pkg_share):
    def arg(key):
        return LaunchConfiguration(key).perform(context)

    # 默认保持根命名空间。只指定车名或命名空间，也能派生互不冲突的实例名。
    name = arg('vehicle_name')
    ns = arg('vehicle_namespace').strip('/') or name
    prefix = arg('frame_prefix').strip('/') or ns
    for path in (ns, prefix):
        if path and not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', path):
            raise ValueError(f'Invalid vehicle namespace or TF prefix: {path}')
    name = name or ns.replace('/', '_') or 'thesis_vehicle'
    if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name):
        raise ValueError('Invalid vehicle_name')
    namespace = '/' + ns
    prefix = prefix + '/' if prefix else ''
    pose = [float(arg(k)) for k in ('spawn_x', 'spawn_y', 'spawn_z', 'spawn_yaw')]
    if not all(math.isfinite(v) for v in pose):
        raise ValueError('Non-finite vehicle pose')

    # 物理几何、编码器及驱动常量由 C++ 在构建时固化。拒绝只替换 URDF 的不一致配置。
    default = Path(pkg_share) / 'config/inspection_vehicle.yaml'
    profile = Path(arg('vehicle_profile')).expanduser().resolve()
    if profile != default.resolve():
        base = yaml.safe_load(default.read_text())
        custom = yaml.safe_load(profile.read_text())
        if custom.keys() != base.keys():
            raise ValueError('Vehicle profile sections differ from build configuration')
        for group, values in base.items():
            if group not in ('mass', 'inertial', 'wheel_contact') and custom[group] != values:
                raise ValueError(f'{group} is compiled into the vehicle packages, rebuild first')
            if custom[group].keys() != values.keys():
                raise ValueError(f'Unexpected keys in {group}')
        validator = runpy.run_path(str(Path(pkg_share) / 'generate_vehicle_profile.py'))
        validator['validate_profile'](custom)

    mappings = {k: arg(k) for k in ('gps_noise_stddev', 'steering_pid_p', 'steering_pid_d',
                                    'linear_velocity_pid_p', 'linear_velocity_pid_d')}
    mappings.update(vehicle_namespace=namespace, frame_prefix=prefix, vehicle_profile=str(profile))
    # 只展开一次。spawn 从本车状态发布器读取描述，无临时文件争用。
    description = xacro.process_file(arg('model'), mappings=mappings).documentElement.toxml()
    node = launch_ros.actions.Node
    actions = [
        node(package='veh_model_description', executable='ackermann_cmd_adapter',
             namespace=namespace, name='ackermann_cmd_adapter', output='screen',
             parameters=[{'use_sim_time': True, 'command_timeout': 0.5}]),
        node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=namespace, parameters=[{
                 'use_sim_time': True, 'frame_prefix': ParameterValue(prefix, value_type=str),
                 'robot_description': ParameterValue(description, value_type=str)}]),
        node(package='gazebo_ros', executable='spawn_entity.py', namespace=namespace,
             arguments=['-topic', 'robot_description', '-entity', name,
                        '-x', str(pose[0]), '-y', str(pose[1]), '-z', str(pose[2]),
                        '-Y', str(pose[3]), '-timeout', '120'], output='screen'),
    ]
    if arg('with_motion_frontend') == 'true':
        # 可选前端。显式读取节点参数，避免 YAML 的单车节点名在命名空间下失配。
        share = Path(get_package_share_directory('single_vehicle_localization'))
        params = yaml.safe_load((share / 'config/motion_gazebo.yaml').read_text())[
            'motion_frontend']['ros__parameters']
        seed = arg('imu_seed')
        if seed:
            params['imu_seed'] = int(seed)
        elif ns:
            params['imu_seed'] = zlib.crc32(ns.encode(), params['imu_seed'])
        if not 0 <= params['imu_seed'] <= 0xffffffff:
            raise ValueError('imu_seed must be uint32')
        params.update(motion_frame=prefix + 'base_link', imu_frame=prefix + 'imu_link')
        actions.append(node(package='single_vehicle_localization', executable='motion_frontend',
                            namespace=namespace, parameters=[params]))
    return actions


def generate_launch_description():
    pkg_share = get_package_share_directory('veh_model_description')
    default_model_path = pkg_share + '/urdf/veh/complete_vehicle.urdf.xacro'
    default_world_path = pkg_share + '/world/empty.world'
    # 声明参数
    action_declare_world = launch.actions.DeclareLaunchArgument(
        name='world', default_value=str(default_world_path), description='Gazebo世界文件路径')

    action_declare_model = launch.actions.DeclareLaunchArgument(
        name='model',
        default_value=str(default_model_path),
        description='车辆 URDF/XACRO 路径')

    action_declare_gps_noise = launch.actions.DeclareLaunchArgument(
        name='gps_noise_stddev',
        default_value='2.0',
        description='GPS位置噪声标准差(m): 0.0/0.5/2.0/5.0',
        choices=['0.0', '0.5', '2.0', '5.0'])

    action_declare_gui = launch.actions.DeclareLaunchArgument(
        name='gui',
        default_value='true',
        description='是否启动 Gazebo GUI',
        choices=['true', 'false'])

    action_declare_steering_pid_p = launch.actions.DeclareLaunchArgument(
        name='steering_pid_p', default_value='5.0',
        description='Ackermann 转向 PID 比例增益')
    action_declare_steering_pid_d = launch.actions.DeclareLaunchArgument(
        name='steering_pid_d', default_value='0.10',
        description='Ackermann 转向 PID 微分增益')
    action_declare_velocity_pid_p = launch.actions.DeclareLaunchArgument(
        name='linear_velocity_pid_p', default_value='0.02',
        description='Ackermann 线速度 PID 比例增益')
    action_declare_velocity_pid_d = launch.actions.DeclareLaunchArgument(
        name='linear_velocity_pid_d', default_value='0.0',
        description='Ackermann 线速度 PID 微分增益')

    declare = launch.actions.DeclareLaunchArgument
    return launch.LaunchDescription([
        action_declare_world, action_declare_model, action_declare_gps_noise, action_declare_gui,
        # 沿用 gazebo_ros 的参数名，保留显式传入自定义文件的用法。
        declare('params_file', default_value=pkg_share + '/config/gazebo_clock.yaml'),
        action_declare_steering_pid_p, action_declare_steering_pid_d,
        action_declare_velocity_pid_p, action_declare_velocity_pid_d,
        declare('vehicle_name', default_value=''),
        declare('vehicle_namespace', default_value=''),
        declare('frame_prefix', default_value=''),
        declare('vehicle_profile', default_value=pkg_share + '/config/inspection_vehicle.yaml'),
        declare('imu_seed', default_value=''),
        declare('with_motion_frontend', default_value='false', choices=['true', 'false']),
        declare('start_gazebo', default_value='true', choices=['true', 'false']),
        *[declare(k, default_value='0.0') for k in ('spawn_x', 'spawn_y', 'spawn_z', 'spawn_yaw')],
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                [get_package_share_directory('gazebo_ros'), '/launch', '/gazebo.launch.py']),
            condition=launch.conditions.IfCondition(LaunchConfiguration('start_gazebo')),
            launch_arguments={'world': LaunchConfiguration('world'), 'verbose': 'true',
                              'gui': LaunchConfiguration('gui'),
                              'params_file': LaunchConfiguration('params_file')}.items()),
        launch.actions.OpaqueFunction(function=_vehicle, args=[pkg_share]),
    ])

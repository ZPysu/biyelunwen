"""为现有定位仿真附加 EKF，参数取自同一 PF 配置。"""
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('single_vehicle_localization')
    with open(share + '/config/localization.yaml', encoding='utf-8') as stream:
        config = yaml.safe_load(stream)['particle_filter_node']['ros__parameters']
    keys = ['wheelbase', 'gps_antenna_offset', 'imu_accel_bias',
            'process_accel_stddev', 'process_steer_stddev', 'command_velocity_gain',
            'command_timeout', 'max_steer', 'initial_position_stddev',
            'initial_yaw_stddev', 'initial_velocity_stddev']
    parameters = {key: config[key] for key in keys if key in config}
    parameters['use_sim_time'] = True
    # 复用定位演示中的同一前端，不重复启动或扣偏。
    parameters['use_motion_imu'] = True
    return LaunchDescription([Node(
        package='single_vehicle_localization', executable='ekf_node',
        parameters=[parameters], output='screen')])

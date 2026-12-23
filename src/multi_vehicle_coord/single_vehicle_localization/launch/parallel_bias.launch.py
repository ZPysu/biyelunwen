"""test_field 区域卫星定位退化。仅此入口自动发车、停车并保存评价结果。"""

import os
from pathlib import Path
import runpy

from launch.actions import DeclareLaunchArgument, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # 后轴中心起点，朝向 +X，名义终点依次为 (5.5, 0)、(3, 3)、(1.5, 1.5)。
    starts = [('veh1', -4.5, 0.0, 0.0),
              ('veh2', -7.0, 3.0, 0.0),
              ('veh3', -8.5, 1.5, 0.0)]
    shared = Path(__file__).with_name('three_vehicle_localization.launch.py')
    build = runpy.run_path(str(shared))['build_fleet']
    description = build(starts, gps_default='0.5', gps_output='gps/unbiased_pose')
    # 显示与截图均按需启用，不改变无界面工况或定位输入。
    for option in ('rviz', 'capture'):
        description.add_action(DeclareLaunchArgument(
            option, default_value='false', choices=['true', 'false']))
    show = IfCondition(LaunchConfiguration('rviz'))
    description.add_action(Node(
        package='single_vehicle_localization', executable='fleet_view.py',
        parameters=[{'use_sim_time': True}], condition=show, output='screen'))
    description.add_action(Node(
        package='rviz2', executable='rviz2', condition=show, output='screen',
        arguments=['-d', str(Path(__file__).resolve().parents[1] / 'rviz/fleet.rviz')],
        parameters=[{'use_sim_time': True}]))
    description.add_action(Node(
        package='single_vehicle_localization', executable='fleet_capture.py',
        arguments=[str(os.getpid())], condition=IfCondition(LaunchConfiguration('capture')),
        output='screen'))
    description.add_action(Node(
        package='single_vehicle_localization', executable='parallel_bias.py',
        parameters=[{'use_sim_time': True}], output='screen',
        on_exit=[Shutdown(reason='三车区域退化工况节点已退出')]))
    return description

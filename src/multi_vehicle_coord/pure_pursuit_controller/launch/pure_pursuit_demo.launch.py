"""启动 Gazebo 阿克曼车辆和 Pure Pursuit 演示。"""

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    package_share = get_package_share_directory('pure_pursuit_controller')
    vehicle_share = get_package_share_directory('veh_model_description')

    gui = launch.actions.DeclareLaunchArgument(
        'gui', default_value='true', choices=['true', 'false'])
    rviz = launch.actions.DeclareLaunchArgument(
        'rviz', default_value='true', choices=['true', 'false'])
    world = launch.actions.DeclareLaunchArgument(
        'world', default_value=vehicle_share + '/world/empty.world')
    gps_noise = launch.actions.DeclareLaunchArgument('gps_noise_stddev', default_value='2.0')
    path_type = launch.actions.DeclareLaunchArgument(
        'path_type', default_value='combined',
        choices=['straight', 'arc', 'combined'])

    vehicle = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [vehicle_share, '/launch/gazebo_sim.launch.py']),
        launch_arguments={
            'gui': launch.substitutions.LaunchConfiguration('gui'),
            'world': launch.substitutions.LaunchConfiguration('world'),
            'gps_noise_stddev': launch.substitutions.LaunchConfiguration('gps_noise_stddev')
        }.items(),
    )
    controller = launch_ros.actions.Node(
        package='pure_pursuit_controller',
        executable='pure_pursuit_node',
        name='pure_pursuit_controller',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    path_publisher = launch_ros.actions.Node(
        package='pure_pursuit_controller',
        executable='demo_path_publisher.py',
        name='demo_path_publisher',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'path_type': launch.substitutions.LaunchConfiguration('path_type'),
        }],
    )
    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='pure_pursuit_rviz',
        arguments=['-d', package_share + '/rviz/pure_pursuit.rviz'],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(launch.substitutions.LaunchConfiguration('rviz')),
    )

    return launch.LaunchDescription([
        gui,
        rviz,
        world,
        gps_noise,
        path_type,
        vehicle,
        controller,
        path_publisher,
        rviz_node,
    ])

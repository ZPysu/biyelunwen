import os
import tempfile
import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    """
    Launch the vehicle simulation in Gazebo Classic.

    The native Ackermann plugin avoids ros2_control/controller_manager.
    The launch expands XACRO, starts Gazebo, spawns the vehicle, and accepts
    commands on /cmd_vel.
    """
    pkg_share = get_package_share_directory('veh_model_description')
    default_model_path = pkg_share + '/urdf/veh/complete_vehicle.urdf.xacro'
    default_world_path = pkg_share + '/world/empty.world'
    urdf_file = os.path.join(tempfile.gettempdir(), 'thesis_vehicle.urdf')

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
        name='linear_velocity_pid_p', default_value='5.0',
        description='Ackermann 线速度 PID 比例增益')
    action_declare_velocity_pid_d = launch.actions.DeclareLaunchArgument(
        name='linear_velocity_pid_d', default_value='0.20',
        description='Ackermann 线速度 PID 微分增益')

    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            [pkg_share + '/xacro_no_xmldecl.sh', ' ',
             launch.substitutions.LaunchConfiguration('model'),
             ' gps_noise_stddev:=',
             launch.substitutions.LaunchConfiguration('gps_noise_stddev'),
             ' steering_pid_p:=',
             launch.substitutions.LaunchConfiguration('steering_pid_p'),
             ' steering_pid_d:=',
             launch.substitutions.LaunchConfiguration('steering_pid_d'),
             ' linear_velocity_pid_p:=',
             launch.substitutions.LaunchConfiguration('linear_velocity_pid_p'),
             ' linear_velocity_pid_d:=',
             launch.substitutions.LaunchConfiguration('linear_velocity_pid_d')]),
        value_type=str)

    # 转角语义适配：外部 angular.z 为目标转角，插件内部接收车体角速度
    ackermann_adapter_node = launch_ros.actions.Node(
        package='veh_model_description',
        executable='ackermann_cmd_adapter',
        name='ackermann_cmd_adapter',
        output='screen',
        parameters=[{'wheelbase': 0.4, 'max_steer': 0.5236,
                     'max_speed': 5.0, 'command_timeout': 0.5}],
    )

    # robot_state_publisher: 发布 TF
    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description,
                     'use_sim_time': True}]
    )

    # 生成 URDF 文件（用于 spawn）
    # 使用 LaunchConfiguration 延迟求值，确保 model 参数生效
    generate_urdf = launch.actions.ExecuteProcess(
        cmd=['bash', '-c', [
            pkg_share + '/xacro_no_xmldecl.sh ',
            launch.substitutions.LaunchConfiguration('model'),
            ' gps_noise_stddev:=',
            launch.substitutions.LaunchConfiguration('gps_noise_stddev'),
            ' steering_pid_p:=',
            launch.substitutions.LaunchConfiguration('steering_pid_p'),
            ' steering_pid_d:=',
            launch.substitutions.LaunchConfiguration('steering_pid_d'),
            ' linear_velocity_pid_p:=',
            launch.substitutions.LaunchConfiguration('linear_velocity_pid_p'),
            ' linear_velocity_pid_d:=',
            launch.substitutions.LaunchConfiguration('linear_velocity_pid_d'),
            ' > ' + urdf_file
        ]],
        name='generate_urdf',
        output='screen'
    )

    # 启动 Gazebo
    launch_gazebo = launch.actions.IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [get_package_share_directory('gazebo_ros'), '/launch', '/gazebo.launch.py']),
        launch_arguments=[('world', launch.substitutions.LaunchConfiguration('world')), ('verbose', 'true'),
                          ('gui', launch.substitutions.LaunchConfiguration('gui'))]
    )

    # spawn 车辆
    spawn_entity = launch_ros.actions.Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-file', urdf_file,
            '-entity', 'thesis_vehicle',
            '-x', '0.0', '-y', '0.0', '-z', '0.0', '-Y', '0.0',
            '-timeout', '120',
        ],
        output='screen'
    )

    return launch.LaunchDescription([
        action_declare_world,
        action_declare_model,
        action_declare_gps_noise,
        action_declare_gui,
        action_declare_steering_pid_p,
        action_declare_steering_pid_d,
        action_declare_velocity_pid_p,
        action_declare_velocity_pid_d,
        ackermann_adapter_node,
        robot_state_publisher_node,
        launch_gazebo,
        generate_urdf,

        # URDF 生成完成 → spawn 车辆
        launch.actions.RegisterEventHandler(
            event_handler=launch.event_handlers.OnProcessExit(
                target_action=generate_urdf,
                on_exit=[spawn_entity],
            )
        ),
    ])

import launch
import launch_ros
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    """
    Launch the vehicle model in Rviz.

    This launch only loads the model for URDF/XACRO inspection and does
    not start Gazebo.
    """
    pkg_share = get_package_share_directory('veh_model_description')
    default_model_path = pkg_share + '/urdf/veh/complete_vehicle.urdf.xacro'

    action_declare_model = launch.actions.DeclareLaunchArgument(
        name='model',
        default_value=str(default_model_path),
        description='车辆 URDF/XACRO 的绝对路径')

    robot_description = launch_ros.parameter_descriptions.ParameterValue(
        launch.substitutions.Command(
            ['xacro ', launch.substitutions.LaunchConfiguration('model')]),
        value_type=str)

    robot_state_publisher_node = launch_ros.actions.Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )

    joint_state_publisher_node = launch_ros.actions.Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        parameters=[{'use_sim_time': False}]
    )

    rviz_node = launch_ros.actions.Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', pkg_share + '/rviz/display.rviz']
    )

    return launch.LaunchDescription([
        action_declare_model,
        robot_state_publisher_node,
        joint_state_publisher_node,
        rviz_node,
    ])

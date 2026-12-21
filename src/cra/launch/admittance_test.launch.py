from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer, LoadComposableNodes
from launch_ros.descriptions import ComposableNode
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    with_servo_arg = DeclareLaunchArgument(
        'with_servo',
        default_value='true',
        description='Load servo_component alongside feedback and admittance (set false for ros2 bag replay)',
    )

    container = ComposableNodeContainer(
        name='admittance_test_container',
        namespace='',
        package='rclcpp_components',
        executable='component_container_mt',
        composable_node_descriptions=[
            ComposableNode(
                package='motion',
                plugin='motion::FeedbackComponent',
                name='feedback_component',
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('cra'),
                        'config',
                        'feedback.yaml',
                    ])
                ],
                extra_arguments=[{'use_intra_process_comms': False}],
            ),
            ComposableNode(
                package='motion',
                plugin='motion::AdmittanceComponent',
                name='admittance_component',
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('cra'),
                        'config',
                        'admittance.yaml',
                    ])
                ],
                extra_arguments=[{'use_intra_process_comms': False}],
            ),
        ],
        output='screen',
    )

    load_servo = LoadComposableNodes(
        condition=IfCondition(LaunchConfiguration('with_servo')),
        target_container='admittance_test_container',
        composable_node_descriptions=[
            ComposableNode(
                package='servo',
                plugin='servo_driver::ServoComponent',
                name='servo_component',
                parameters=[
                    PathJoinSubstitution([
                        FindPackageShare('cra'),
                        'config',
                        'servo.yaml',
                    ])
                ],
                extra_arguments=[{'use_intra_process_comms': False}],
            ),
        ],
    )

    return LaunchDescription([
        with_servo_arg,
        container,
        load_servo,
    ])

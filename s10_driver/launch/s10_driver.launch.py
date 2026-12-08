from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """Launch the S10 driver under its namespace."""
    args = [
        DeclareLaunchArgument('namespace', default_value='s10'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('s10_driver'), 'config', 's10_driver.yaml'])),
        DeclareLaunchArgument('robot_ip', default_value='10.21.33.103'),
        DeclareLaunchArgument('transport', default_value='tls', description='tls | tcp'),
    ]

    driver = Node(
        package='s10_driver',
        executable='s10_driver_node',
        name='s10_driver',
        output='screen',
        emulate_tty=True,
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'robot_ip': LaunchConfiguration('robot_ip'),
                'transport': LaunchConfiguration('transport'),
            },
        ],
    )

    return LaunchDescription(args + [
        GroupAction([PushRosNamespace(LaunchConfiguration('namespace')), driver]),
    ])

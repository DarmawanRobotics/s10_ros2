from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import PushRosNamespace
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """
    Bring up the S10 on its user computer: the driver and robot_state_publisher.

    The robot's own LiDAR (/LIDAR/POINTS) and IMU (/IMU) come from the robot's software; this
    launch starts no sensor driver. Dharma starts it as robot_driver:=s10_bringup, passing
    namespace:=<robot.driver.namespace>.
    """
    args = [
        DeclareLaunchArgument('namespace', default_value='s10'),
        DeclareLaunchArgument('robot_ip', default_value='10.21.33.103'),
        DeclareLaunchArgument('transport', default_value='tls', description='tls | tcp'),
        DeclareLaunchArgument(
            'params_file',
            default_value=PathJoinSubstitution(
                [FindPackageShare('s10_driver'), 'config', 's10_driver.yaml'])),
        DeclareLaunchArgument('use_driver', default_value='true'),
        DeclareLaunchArgument('use_description', default_value='true'),
        DeclareLaunchArgument(
            'xacro_args', default_value='', description='e.g. imu_rpy:="1.57 1.57 0"'),
    ]

    driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution(
            [FindPackageShare('s10_driver'), 'launch', 's10_driver.launch.py'])),
        launch_arguments={
            'namespace': LaunchConfiguration('namespace'),
            'robot_ip': LaunchConfiguration('robot_ip'),
            'transport': LaunchConfiguration('transport'),
            'params_file': LaunchConfiguration('params_file'),
        }.items(),
        condition=IfCondition(LaunchConfiguration('use_driver')),
    )

    description = GroupAction(
        [
            PushRosNamespace(LaunchConfiguration('namespace')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(PathJoinSubstitution(
                    [FindPackageShare('s10_description'), 'launch', 'description.launch.py'])),
                launch_arguments={'xacro_args': LaunchConfiguration('xacro_args')}.items(),
            ),
        ],
        condition=IfCondition(LaunchConfiguration('use_description')),
    )

    return LaunchDescription(args + [driver, description])

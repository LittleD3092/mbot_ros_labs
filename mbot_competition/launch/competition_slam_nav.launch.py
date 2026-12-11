from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_competition'),
                'launch',
                'hardware.launch.py',
            ])
        )
    )

    slam = Node(
        package='mbot_slam',
        executable='slam_node',
        name='slam_node',
        output='screen',
    )

    navigation = Node(
        package='mbot_nav',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{'pose_source': 'tf'}],
    )

    controller = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_localization': True}],
    )

    return LaunchDescription([
        hardware,
        slam,
        navigation,
        controller,
    ])

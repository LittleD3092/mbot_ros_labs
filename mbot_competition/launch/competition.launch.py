from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    mode = LaunchConfiguration('mode')
    tag_positions_file = LaunchConfiguration('tag_positions_file')
    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([
                FindPackageShare('mbot_competition'), 'config', 'competition.yaml'
            ])),
        DeclareLaunchArgument(
            'mode',
            default_value='event1_accuracy',
            description='event1_accuracy | event1_speed | event2_explore | event2_patrol | event2_recovery | event3_warehouse'),
        DeclareLaunchArgument(
            'tag_positions_file',
            default_value='',
            description='Optional absolute path to surveyed tag_positions.yaml'),
        Node(
            package='mbot_competition',
            executable='mission_runner',
            name='mbot_competition_mission',
            output='screen',
            parameters=[config, {'mode': mode,
                                 'tag_positions_file': tag_positions_file}],
        ),
    ])

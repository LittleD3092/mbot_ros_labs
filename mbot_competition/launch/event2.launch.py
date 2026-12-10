from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    config = LaunchConfiguration('config')
    mode = LaunchConfiguration('mode')
    map_name = LaunchConfiguration('map_name')
    tag_positions_file = LaunchConfiguration('tag_positions_file')
    start_foxglove = LaunchConfiguration('start_foxglove')

    is_explore = IfCondition(
        PythonExpression(["'", mode, "' == 'event2_explore'"])
    )

    is_patrol_or_recovery = IfCondition(
        PythonExpression([
            "'", mode, "' in ['event2_patrol', 'event2_recovery']"
        ])
    )

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_bringup'),
                'launch',
                'mbot_bringup.launch.py'
            ])
        )
    )

    # SLAM and exploration launch for Event 2 exploration.
    exploration = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_navigation'),
                'launch',
                'slam_exploration_launch.py'
            ])
        ),
        condition=is_explore
    )

    # Saved-map Nav2 for patrol and recovery.
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_navigation'),
                'launch',
                'navigation_launch.py'
            ])
        ),
        launch_arguments={
            'map_name': map_name
        }.items(),
        condition=is_patrol_or_recovery
    )

    # AprilTag camera and detector.
    apriltag = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_vision'),
                'launch',
                'apriltag.launch.py'
            ])
        )
    )

    mission = Node(
        package='mbot_competition',
        executable='mission_runner',
        name='mbot_competition_mission',
        output='screen',
        parameters=[
            config,
            {
                'mode': mode,
                'tag_positions_file': tag_positions_file
            }
        ]
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(start_foxglove)
    )

    return LaunchDescription([

        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([
                FindPackageShare('mbot_competition'),
                'config',
                'competition.yaml'
            ])
        ),

        DeclareLaunchArgument(
            'mode',
            default_value='event2_explore',
            description='event2_explore | event2_patrol | event2_recovery'
        ),

        DeclareLaunchArgument(
            'map_name',
            default_value='competition_map'
        ),

        DeclareLaunchArgument(
            'tag_positions_file',
            default_value=''
        ),

        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true'
        ),

        bringup,
        exploration,
        navigation,
        apriltag,

        TimerAction(
            period=20.0,
            actions=[mission]
        ),

        foxglove
    ])

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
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
            "'", mode,
            "' in ['event2_patrol', 'event2_recovery']"
        ])
    )

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_competition'),
                'launch',
                'hardware.launch.py',
            ])
        )
    )

    exploration = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_nav'),
                'launch',
                'exploration.launch.py',
            ])
        ),
        condition=is_explore,
    )

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_nav'),
                'launch',
                'navigation.launch.py',
            ])
        ),
        launch_arguments={
            'map_name': map_name,
            # Recovery: unknown start pose, found by the lidar search in localization_node
            'global_init': PythonExpression(["'true' if '", mode, "' == 'event2_recovery' else 'false'"]),
        }.items(),
        condition=is_patrol_or_recovery,
    )

    vision = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_competition'),
                'launch',
                'vision.launch.py',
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
                'tag_positions_file': tag_positions_file,
            },
        ],
        # Level 1: mbot_nav's exploration_node explores and returns home by itself
        condition=is_patrol_or_recovery,
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(start_foxglove),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'config',
            default_value=PathJoinSubstitution([
                FindPackageShare('mbot_competition'),
                'config',
                'competition.yaml',
            ]),
        ),
        DeclareLaunchArgument(
            'mode',
            default_value='event2_explore',
            description='event2_explore | event2_patrol | event2_recovery',
        ),
        DeclareLaunchArgument(
            'map_name',
            default_value='competition_map',
            description='Map name in mbot_nav/maps, without .yaml',
        ),
        DeclareLaunchArgument(
            'tag_positions_file',
            default_value='',
        ),
        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
        ),

        hardware,
        exploration,
        navigation,
        vision,

        TimerAction(
            period=20.0,
            actions=[mission],
        ),

        foxglove,
    ])

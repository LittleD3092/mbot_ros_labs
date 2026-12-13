from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    config = LaunchConfiguration('config')
    map_name = LaunchConfiguration('map_name')
    start_foxglove = LaunchConfiguration('start_foxglove')

    hardware = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_competition'),
                'launch',
                'hardware.launch.py',
            ])
        )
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
            'global_init': 'true',
        }.items(),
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
            {
                'config': config,
                'mode': 'event3_warehouse',
            },
        ],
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
            'map_name',
            default_value='warehouse_map',
            description='Map name in mbot_nav/maps, without .yaml',
        ),
        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
        ),

        hardware,
        navigation,
        vision,

        TimerAction(
            period=20.0,
            actions=[mission],
        ),

        foxglove,
    ])

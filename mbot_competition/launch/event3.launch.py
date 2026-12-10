from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    config = LaunchConfiguration('config')
    map_name = LaunchConfiguration('map_name')
    start_foxglove = LaunchConfiguration('start_foxglove')

    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_bringup'),
                'launch',
                'mbot_bringup.launch.py'
            ])
        )
    )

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
        }.items()
    )

    # Camera and AprilTag detection for warehouse identification.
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
            {'mode': 'event3_warehouse'}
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
            'map_name',
            default_value='warehouse_map'
        ),

        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true'
        ),

        bringup,
        navigation,
        apriltag,

        TimerAction(
            period=20.0,
            actions=[mission]
        ),

        foxglove
    ])

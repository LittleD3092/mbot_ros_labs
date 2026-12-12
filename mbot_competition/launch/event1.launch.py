import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    TimerAction,
    ExecuteProcess,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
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
    start_foxglove = LaunchConfiguration('start_foxglove')

    is_accuracy = IfCondition(
        PythonExpression(["'", mode, "' == 'event1_accuracy'"])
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

    slam = Node(
        package='mbot_slam',
        executable='slam_node',
        name='slam_node',
        output='screen',
    )

    # Follows the route the mission runner sends on /waypoints, using slam_node's map pose
    controller = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_localization': True}],
    )

    mission = Node(
        package='mbot_competition',
        executable='mission_runner',
        name='mbot_competition_mission',
        output='screen',
        parameters=[{
            'config': config,
            'mode': mode,
        }],
    )

    map_dir = os.path.join(
        os.path.expanduser('~'),
        'mbot_ros_labs',
        'mbot_nav',
        'maps',
    )

    map_saver = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'nav2_map_server',
            'map_saver_cli',
            '-f', os.path.join(map_dir, 'competition_map'),
            '--free', '0.196',  # default 0.25 loads unknown space (205) as free
        ],
        output='screen',
        condition=is_accuracy,
    )

    save_map_after_mission = RegisterEventHandler(
        OnProcessExit(
            target_action=mission,
            on_exit=[map_saver],
        )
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
            default_value='event1_accuracy',
            description='event1_accuracy or event1_speed',
        ),
        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
        ),

        hardware,
        slam,
        controller,

        TimerAction(
            period=8.0,
            actions=[mission],
        ),

        save_map_after_mission,
        foxglove,
    ])

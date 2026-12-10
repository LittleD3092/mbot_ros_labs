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

import os
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit

def generate_launch_description():

    config = LaunchConfiguration('config')
    mode = LaunchConfiguration('mode')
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

    # SLAM runs only during the Accuracy Run.
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('mbot_navigation'),
                'launch',
                'slam_toolbox_online_async_launch.py'
            ])
        ),
        condition=IfCondition(
            PythonExpression([
                "'", mode, "' == 'event1_accuracy'"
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
                'mode': mode
            }
        ]
    )
    
        # Save the SLAM map after the mission runner exits.
    map_dir = os.path.join(
        os.path.expanduser('~'),
        'mbot_ws',
        'src',
        'mbot_navigation',
        'maps'
    )
    os.makedirs(map_dir, exist_ok=True)

    map_saver = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'nav2_map_server',
            'map_saver_cli',
            '-f', os.path.join(map_dir, 'competition_map')
        ],
        output='screen',
        condition=IfCondition(
            PythonExpression([
                "'", mode, "' == 'event1_accuracy'"
            ])
        )
    )

    save_map_after_mission = RegisterEventHandler(
        OnProcessExit(
            target_action=mission,
            on_exit=[map_saver]
        )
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
            ]),
            description='Competition configuration file'
        ),

        DeclareLaunchArgument(
            'mode',
            default_value='event1_accuracy',
            description='event1_accuracy or event1_speed'
        ),

        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
            description='Start Foxglove bridge'
        ),

        bringup,
        slam,

        # Give robot bringup and SLAM time to start.
        TimerAction(
            period=8.0,
            actions=[mission]
        ),
        save_map_after_mission,

        foxglove
    ])

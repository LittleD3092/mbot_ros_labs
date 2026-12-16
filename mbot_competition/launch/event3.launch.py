import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    GroupAction,
    IncludeLaunchDescription,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node, SetParameter, SetRemap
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
            'map_topic': '/map_nav',       # walls + crates (warehouse.py): the lidar can't see crates
            'use_wall_map': 'true',
            'stop_at_corners': 'true',
        }.items(),
    )
    # localization_node: without the beams that hit the fork or a carried crate (scan_filter).
    # controller_node: mission_runner passes its commands on, except while lining up with a crate.
    navigation = GroupAction([
        SetRemap('/scan', '/scan_filtered'),
        SetRemap('/cmd_vel', '/cmd_vel_nav'),
        SetParameter('corner_decel', 0.2),     # controller_node: brake gently, the crate slid off the fork
        navigation,
    ])
    scan_filter = Node(package='mbot_competition', executable='scan_filter', name='scan_filter', output='screen')

    forklift = Node(
        package='mbot_competition',
        executable='forklift_controller',
        name='mbot_forklift_controller',
        output='screen',
        parameters=[PathJoinSubstitution([FindPackageShare('mbot_competition'), 'config', 'forklift.yaml'])],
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
        # config is a path: mission_runner reads it itself (as a ROS params file it crashed)
        parameters=[{
            'config': config,
            'mode': 'event3_warehouse',
            'place': LaunchConfiguration('place'),
            'reseat': LaunchConfiguration('reseat'),
            'tag_positions_file': LaunchConfiguration('crates_file'),
        }],
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
        condition=IfCondition(start_foxglove),
    )

    # As in event1/event2.launch.py, to replay or analyse the run later; /rosout: every node's messages
    bag_dir = os.path.expanduser('~/mbot_ros_labs/mbot_rosbags')
    os.makedirs(bag_dir, exist_ok=True)
    record = ExecuteProcess(
        cmd=['ros2', 'bag', 'record', '-o',
             os.path.join(bag_dir, 'event3_' + datetime.now().strftime('%Y-%m-%d_%H-%M-%S')),
             '/scan', '/odom', '/tf', '/tf_static', '/imu', '/cmd_vel', '/cmd_vel_nav', '/goal_pose', '/map_nav',
             '/detections', '/global_candidates', '/rosout'],
        name='bag_record',
        output='screen',
        condition=IfCondition(LaunchConfiguration('record')),
    )

    return LaunchDescription([
        DeclareLaunchArgument('record', default_value='true', description='record the run to a bag in mbot_rosbags'),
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
            # The file event3_explore.launch.py saved (a path: no colcon build needed in between)
            default_value=os.path.expanduser('~/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map'),
            description='Map without .yaml: a path, or a name in mbot_nav/maps',
        ),
        DeclareLaunchArgument(
            'crates_file',
            default_value=[map_name, '_tags.yaml'],
            description='tag survey of the mapping run: where the crates are',
        ),
        DeclareLaunchArgument(
            'place',
            default_value='',
            description='stack (100 points a pair) | touch (50); empty: event3.place in the config',
        ),
        DeclareLaunchArgument(
            'reseat',
            default_value='true',
            description='before stacking, set the crate down and push it back on the fork (~15 s a crate); false: not',
        ),
        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
        ),

        hardware,
        record,
        scan_filter,
        navigation,
        vision,
        forklift,

        TimerAction(
            period=8.0,
            actions=[mission],
        ),

        foxglove,
    ])

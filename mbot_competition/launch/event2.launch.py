import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Level 1 saves the explored map here; Levels 2 and 3 load it by name (map_name)
EVENT2_MAP = os.path.join(os.path.expanduser('~'), 'mbot_ros_labs', 'mbot_nav', 'maps',
                          'competition_map_e2')


def make_bag_recorder(context):
    """Record the run into <bag_dir>/<mode>_<date_time>, for replaying or analysing it later."""
    if LaunchConfiguration('record').perform(context).lower() not in ('true', '1', 'yes'):
        return []
    bag_dir = os.path.expanduser(LaunchConfiguration('bag_dir').perform(context))
    os.makedirs(bag_dir, exist_ok=True)
    out = os.path.join(bag_dir, LaunchConfiguration('mode').perform(context) + '_'
                       + datetime.now().strftime('%Y-%m-%d_%H-%M-%S'))
    return [
        LogInfo(msg=f'Recording to {out}'),
        ExecuteProcess(
            cmd=['ros2', 'bag', 'record', '-o', out,
                 '/scan', '/odom', '/tf', '/tf_static', '/imu', '/cmd_vel', '/waypoints', '/goal_pose'],
            name='bag_record',
            output='screen',
        ),
    ]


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

    # Level 1: save the map once exploration_node reports it is back home. It has no completion
    # topic, so watch its log for the line it repeats from then on, and save only the first time.
    map_saver = ExecuteProcess(
        cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', EVENT2_MAP,
             '--free', '0.196'],  # default 0.25 loads unknown space (205) as free
        output='screen',
    )
    map_saved = []

    def save_map_once(event):
        if map_saved or b'Exploration complete' not in event.text:
            return None
        map_saved.append(True)
        return [LogInfo(msg=f'Exploration complete: saving the map to {EVENT2_MAP}'), map_saver]

    save_map_when_explored = RegisterEventHandler(
        OnProcessIO(on_stdout=save_map_once, on_stderr=save_map_once),
        condition=is_explore,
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
            default_value='competition_map_e2',
            description='Map name in mbot_nav/maps, without .yaml (Level 1 saves competition_map_e2)',
        ),
        DeclareLaunchArgument(
            'tag_positions_file',
            default_value='',
        ),
        DeclareLaunchArgument('record', default_value='true',
                              description='record the run to a bag in bag_dir'),
        DeclareLaunchArgument('bag_dir', default_value='~/mbot_ros_labs/mbot_rosbags'),
        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
        ),

        hardware,
        OpaqueFunction(function=make_bag_recorder),
        exploration,
        navigation,
        vision,

        TimerAction(
            period=20.0,
            actions=[mission],
        ),
        save_map_when_explored,

        foxglove,
    ])

import os
from datetime import datetime

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    LogInfo,
    OpaqueFunction,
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
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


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
                 '/scan', '/odom', '/tf', '/tf_static', '/imu', '/cmd_vel', '/waypoints'],
            name='bag_record',
            output='screen',
        ),
    ]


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

    # Reset odometry first (as mbot_nav robot.launch.py does), so slam_node starts at (0, 0, 0)
    # and the map's x axis is the first leg: walls come out axis-aligned, not as diagonal
    # pixel staircases. Gives up after 10 s so the launch can't hang if the firmware isn't up.
    reset_odom = ExecuteProcess(
        cmd=['timeout', '10', 'ros2', 'service', 'call',
             '/reset_odometry', 'std_srvs/srv/Trigger', '{}'],
        name='reset_odometry',
        output='screen',
    )

    slam = Node(
        package='mbot_slam',
        executable='slam_node',
        name='slam_node',
        output='screen',
        # From START the beams skim along the far walls and erased them after the lap: 9-14 cm holes (robot, 2026-12-16).
        # None with 0.4, with the same runs replayed; 0.16, as in Events 2 and 3, still left 8 cm.
        parameters=[{'keep_walls': 0.4}],
    )

    # Follows the route the mission runner sends on /waypoints, using slam_node's map pose
    controller = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        # Speed run: faster limits (speed_linear / speed_angular). Accuracy run: the controller's own.
        # Robot: 0.4 m/s and 1.6 rad/s did the lap in 33 s, ending 3-5 cm off; it weaves +-5 cm on
        # the straights. A longer lookahead (0.25-0.35 m) cut the 2 ft legs' corners and spun in sim.
        parameters=[{
            'use_localization': True,
            'linear_speed': ParameterValue(PythonExpression(
                ["'", LaunchConfiguration('speed_linear'), "' or ('0.3' if '", mode, "' == 'event1_speed' else '0.2')"]),
                value_type=float),
            'angular_speed_limit': ParameterValue(PythonExpression(
                ["'", LaunchConfiguration('speed_angular'), "' or ('1.2' if '", mode, "' == 'event1_speed' else '0.7854')"]),
                value_type=float),
        }],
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
            '-f', os.path.join(map_dir, 'competition_map_e1'),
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
        DeclareLaunchArgument('speed_linear', default_value='',
                              description='max forward speed (m/s); empty: 0.2 for accuracy, 0.3 for speed'),
        DeclareLaunchArgument('speed_angular', default_value='',
                              description='max turn rate (rad/s); empty: 0.7854 for accuracy, 1.2 for speed'),
        DeclareLaunchArgument('record', default_value='true',
                              description='record the run to a bag in bag_dir'),
        DeclareLaunchArgument('bag_dir', default_value='~/mbot_ros_labs/mbot_rosbags'),
        DeclareLaunchArgument(
            'start_foxglove',
            default_value='true',
        ),

        hardware,
        OpaqueFunction(function=make_bag_recorder),
        reset_odom,
        RegisterEventHandler(OnProcessExit(target_action=reset_odom, on_exit=[slam, controller])),

        TimerAction(
            period=8.0,
            actions=[mission],
        ),

        save_map_after_mission,
        foxglove,
    ])

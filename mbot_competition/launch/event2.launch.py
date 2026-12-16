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
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import (
    LaunchConfiguration,
    PathJoinSubstitution,
    PythonExpression,
)
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


# Level 1 saves the explored map here; Levels 2 and 3 load it by name (map_name)
EVENT2_MAP = os.path.join(os.path.expanduser('~'), 'mbot_ros_labs', 'mbot_nav', 'maps',
                          'competition_map_e2')
# Level 1 also saves the tag boxes it saw here (tag_mapper); Levels 2 and 3 load them
EVENT2_TAGS = EVENT2_MAP + '_tags.yaml'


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
    tags_on_walls = {'tags_on_walls': ParameterValue(LaunchConfiguration('tags_on_walls'), value_type=bool)}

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
        launch_arguments={'map_topic': '/map_nav',   # SLAM's map plus the tag boxes
                          # head home after explore_time whatever is left: the 10 minutes
                          # cover the patrol too
                          'look_first': LaunchConfiguration('look_first'),
                          'survey_priority': LaunchConfiguration('floor_first'),
                          'manual_goals': LaunchConfiguration('manual_goals'),
                          'keep_walls': LaunchConfiguration('keep_walls'),
                          'return_after_sec': LaunchConfiguration('explore_time'),
                          'use_wall_map': 'true', 'stop_at_corners': 'true'}.items(),
        condition=is_explore,
    )

    # Level 1: reset odometry before SLAM, as event1.launch.py does. slam_node starts the map at
    # the odometry pose, and Level 2 takes the map's (0, 0, 0) as the start. Gives up after 10 s.
    reset_odom = ExecuteProcess(
        cmd=['timeout', '10', 'ros2', 'service', 'call',
             '/reset_odometry', 'std_srvs/srv/Trigger', '{}'],
        name='reset_odometry',
        output='screen',
        condition=is_explore,
    )

    def explore_after_reset(event, _):
        if event.returncode == 0:
            return [exploration]
        return [LogInfo(msg='ODOMETRY NOT RESET: Level 2 will start from the wrong pose unless '
                            'odometry was already at 0. Exploring anyway.'), exploration]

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
            'map_topic': '/map_nav',
            'use_wall_map': 'true',
            'stop_at_corners': 'true',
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

    # Tag boxes are below the lidar: tag_mapper finds them with the camera and adds them to
    # /map_nav for the planner. Level 1 saves them; Levels 2 and 3 start from that file.
    tag_mapper = Node(
        package='mbot_competition',
        executable='tag_mapper',
        name='tag_mapper',
        output='screen',
        parameters=[{
            'output_file': PythonExpression(["'", map_name, "_tags.yaml' if '", mode, "' == 'event2_explore' else ''"]),
            'initial_file': PythonExpression(["'' if '", mode, "' == 'event2_explore' else '", EVENT2_TAGS, "'"]),
            'grow': ParameterValue(LaunchConfiguration('grow'), value_type=float),
        }, tags_on_walls],
    )

    mission = Node(
        package='mbot_competition',
        executable='mission_runner',
        name='mbot_competition_mission',
        output='screen',
        parameters=[
            {
                'config': config,   # a path: mission_runner reads it itself (not a ROS params file)
                'mode': mode,
                'tag_positions_file': tag_positions_file,
            },
            tags_on_walls,
        ],
        # Level 1: mbot_nav's exploration_node explores and returns home by itself
        condition=is_patrol_or_recovery,
    )

    # Level 1: which walls the camera has looked at; exploration_node visits viewpoints for the
    # rest before going home, so tag boxes beside the path are not missed
    wall_checker = Node(package='mbot_competition', executable='wall_checker', name='wall_checker',
                        output='screen', condition=is_explore,
                        parameters=[{'floor_first': ParameterValue(LaunchConfiguration('floor_first'), value_type=bool),
                                     'boxes_per_pair': ParameterValue(LaunchConfiguration('boxes_per_pair'), value_type=int),
                                     'required_pairs': ParameterValue(LaunchConfiguration('required_pairs'),
                                                                      value_type=int)}, tags_on_walls])

    # Level 1: save the map once exploration_node reports it is back home. It has no completion
    # topic, so watch its log for the line it repeats from then on, and save only the first time.
    map_saver = ExecuteProcess(
        cmd=['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f', map_name,
             '--free', '0.196',  # default 0.25 loads unknown space (205) as free
             '--ros-args', '-p', 'save_map_timeout:=20.0'],  # the default 2 s is too short on a busy computer
        output='screen',
    )
    map_saved = []

    def save_map_once(event):
        if map_saved or b'Exploration complete' not in event.text:
            return None
        map_saved.append(True)
        return [LogInfo(msg=['Exploration complete: saving the map to ', map_name]), map_saver]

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
            # The file Level 1 just saved (an absolute path), so no colcon build is needed between
            # levels; a bare name is looked up in the installed mbot_nav/maps
            default_value=EVENT2_MAP,
            description='Map without .yaml: a path, or a name in mbot_nav/maps (default: Level 1\'s map)',
        ),
        DeclareLaunchArgument('grow', default_value='0.0',
                              description='extra room (m) the planner keeps, e.g. 0.04 with the fork on'),
        DeclareLaunchArgument('look_first', default_value='',
                              description='exploring: look from here first, "x y deg, x y deg, ..." (map frame)'),
        DeclareLaunchArgument('floor_first', default_value='false',
                              description='look for boxes on all the floor before along the walls (Event 3)'),
        DeclareLaunchArgument('manual_goals', default_value='false',
                              description='mapping: you set the goals in RViz (2D Goal Pose); it goes home by itself '
                                          'once every tag is seen, or after explore_time'),
        DeclareLaunchArgument('boxes_per_pair', default_value='1', description='boxes with the same IDs (Event 3: 2)'),
        DeclareLaunchArgument(
            'required_pairs',
            default_value='4',
            description='Level 1 stops looking for boxes after this many tag ID pairs',
        ),
        DeclareLaunchArgument(
            'tag_positions_file',
            default_value=EVENT2_TAGS,
            description='tag boxes for the patrol (Level 1 saves them here)',
        ),
        DeclareLaunchArgument(
            'explore_time',
            default_value='300.0',
            description='Level 1: head home this many seconds after the start (the 10 minute limit '
                        'covers the patrol too: ~30 s a tag plus the way back)',
        ),
        DeclareLaunchArgument('keep_walls', default_value='0.16',
                              description="slam_node: beams don't erase walls this close before their end, m"),
        DeclareLaunchArgument(
            'tags_on_walls',
            default_value='true',
            description='every ID is its own tag, seen from one side: papers on walls, or boxes with one '
                        'side showing. false: boxes with two IDs (1/2, 3/4, ...), one stop per box',
        ),
        DeclareLaunchArgument('tag_width', default_value='0.09',
                              description='printed width of the whole tag pattern, m'),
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
        RegisterEventHandler(OnProcessExit(target_action=reset_odom, on_exit=explore_after_reset)),
        navigation,
        vision,
        tag_mapper,
        wall_checker,

        TimerAction(
            period=8.0,   # s: map, lidar, camera and tag boxes were up after ~6 s on the robot
            actions=[mission],
        ),
        save_map_when_explored,

        foxglove,
    ])

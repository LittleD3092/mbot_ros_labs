"""Event 3 in the physics sim (physics_mbot.py), on the arena of sim/warehouse.py. The whole mission as
event3.launch.py runs it, from START; or, with crate:=0..3, only picking up that green crate.
explored: the map and crate survey of a mapping run (sim/event3_sim.sh). Without it they are the
arena's own, the survey with the error a mapping run leaves.
Watch the MuJoCo window, RViz, and the CRATE and SCORE lines in the log."""
import os
import sys

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription,
                            OpaqueFunction, TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter, SetRemap

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, SIM_DIR)
import warehouse  # noqa: E402


def stack(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)
    folder, crate, seed = arg('folder'), arg('crate'), int(arg('seed'))
    x, y, yaw, tag = 0.0, 0.0, 0.0, None
    if arg('layout'):
        warehouse.shuffle(int(arg('layout')))
    if crate:
        crate = int(crate)
        x, y, yaw, tag = warehouse.in_front(crate)
    else:       # as in the competition: somewhere in the red area
        x, y, yaw = map(float, arg('start').split()) if arg('start') else warehouse.red_start(
            int(arg('start_seed')) if arg('start_seed') else None)
        print(f'== Start (red area): {x:.2f} {y:.2f} {yaw:.2f}', flush=True)
    warehouse.write(folder, without=[1] if crate == 0 else [])   # crate 1 blocks crate 0
    warehouse.survey(folder, seed)
    explored = arg('explored')
    the_map, tags = (f'{explored}/map', f'{explored}/tags.yaml') if explored else (f'{folder}/map', f'{folder}/tags.yaml')
    robot = ExecuteProcess(name='physics_mbot', output='screen', cmd=[
        'python3', os.path.join(SIM_DIR, 'physics_mbot.py'), '--ros-args',
        '-p', f'map_yaml:={folder}/world.yaml', '-p', f'tags_yaml:={folder}/boxes.yaml', '-p', f'seed:={seed}',
        '-p', f'start_x:={x:.4f}', '-p', f'start_y:={y:.4f}', '-p', f'start_theta:={yaw:.4f}',
        '-p', f'viewer:={arg("viewer")}']
        # RViz: the map starts at START, not where the robot does (crate: no map, odom is the start)
        + ([] if crate != '' else ['-p', 'frame_x:=0.0', '-p', 'frame_y:=0.0', '-p', 'frame_theta:=0.0']))
    # The boxes, the tags (green while the camera reads them) and, as axes, where the robot takes them to be
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                arguments=['-d', f'{folder}/view.rviz'], condition=IfCondition(arg('rviz')))
    if crate != '':
        no_map = Node(package='tf2_ros', executable='static_transform_publisher', name='no_map',
                      arguments=['--frame-id', 'map', '--child-frame-id', 'odom'])     # for RViz
        pick = Node(package='mbot_competition', executable='crate_dock', name='crate_dock', output='screen',
                    parameters=[{'tag_id': tag, 'pick': True, 'back_to': warehouse.ROOM[crate]}])
        return [robot, rviz, no_map, TimerAction(period=5.0, actions=[pick])]
    # As in event3.launch.py
    navigation = GroupAction([
        SetRemap('/scan', '/scan_filtered'), SetRemap('/cmd_vel', '/cmd_vel_nav'), SetParameter('corner_decel', 0.2),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('mbot_nav'), 'launch', 'navigation.launch.py')),
            launch_arguments={'map_name': the_map, 'global_init': 'true', 'map_topic': '/map_nav',
                              'use_wall_map': 'true', 'stop_at_corners': 'true'}.items())])
    scan_filter = Node(package='mbot_competition', executable='scan_filter', name='scan_filter', output='screen')
    mission = Node(package='mbot_competition', executable='mission_runner', name='mbot_competition_mission',
                   output='screen', parameters=[{
                       'mode': 'event3_warehouse', 'place': arg('place'), 'reseat': LaunchConfiguration('reseat'),
                       'tag_positions_file': tags,
                       'config': os.path.join(get_package_share_directory('mbot_competition'),
                                              'config', 'competition.yaml')}])
    return [robot, rviz, scan_filter, navigation, TimerAction(period=8.0, actions=[mission])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('crate', default_value='', description='0-3: only pick up this green crate'),
        DeclareLaunchArgument('place', default_value='touch', description='touch | stack'),
        DeclareLaunchArgument('reseat', default_value='true', description='as in event3.launch.py'),
        DeclareLaunchArgument('layout', default_value='', description='a number: random crates, instead of the picture\'s'),
        DeclareLaunchArgument('explored', default_value='',
                              description='folder with map.yaml and tags.yaml from explore_sim, instead of the true ones'),
        DeclareLaunchArgument('start', default_value='', description='"x y theta", instead of a random pose in the red area'),
        DeclareLaunchArgument('start_seed', default_value='', description='a number: repeatable random start'),
        DeclareLaunchArgument('seed', default_value='0', description='survey error and odometry noise'),
        DeclareLaunchArgument('viewer', default_value='true'),
        DeclareLaunchArgument('rviz', default_value=LaunchConfiguration('viewer')),
        DeclareLaunchArgument('folder', default_value='/tmp/warehouse'),
        OpaqueFunction(function=stack)])

#!/usr/bin/env python3
"""Event 2 Levels 2 and 3 in simulation: the stack event2.launch.py starts for event2_patrol /
event2_recovery, with the fake MBot instead of the hardware.

Starts the fake MBot (with the tag boxes and camera), mbot_nav's navigation.launch.py on the
Level 1 map (map_server, localization_node, navigation_node, controller_node), tag_mapper with
the Level 1 survey, mission_runner (after mission_delay s) and RViz.

  ros2 launch sim/patrol_sim.launch.py run_dir:=sim_runs/event2 mode:=event2_patrol
  ros2 launch sim/patrol_sim.launch.py run_dir:=sim_runs/event2 mode:=event2_recovery \
      start_x:=1.39 start_y:=0.01 start_theta:=0.34

run_dir holds map.yaml/.pgm and tags.yaml from Level 1 (sim/event2_sim.sh makes them; it is what
`make sim-e2l2` and `make sim-e2l3` run).
"""
import os
import importlib.util

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('explore_sim', os.path.join(SIM_DIR, 'explore_sim.launch.py'))
_explore_sim = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_explore_sim)
fake_robot = _explore_sim.fake_robot   # the same fake MBot as Level 1


def stack(context):
    run_dir = os.path.abspath(LaunchConfiguration('run_dir').perform(context))
    mode = LaunchConfiguration('mode').perform(context)
    tags = os.path.join(run_dir, 'tags.yaml')
    on_walls = {'tags_on_walls': LaunchConfiguration('tags_on_walls').perform(context) == 'true'}
    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('mbot_nav'), 'launch', 'navigation.launch.py')),
        launch_arguments={'map_name': os.path.join(run_dir, 'map'),   # absolute: not in mbot_nav/maps
                          'map_topic': '/map_nav', 'use_wall_map': 'true', 'stop_at_corners': 'true',
                          'global_init': 'true' if mode == 'event2_recovery' else 'false'}.items())
    tag_mapper = Node(package='mbot_competition', executable='tag_mapper', name='tag_mapper',
                      output='screen', parameters=[{'initial_file': tags}, on_walls])
    mission = Node(package='mbot_competition', executable='mission_runner',
                   name='mbot_competition_mission', output='screen',
                   parameters=[{'mode': mode, 'tag_positions_file': tags,
                                'config': os.path.join(get_package_share_directory('mbot_competition'),
                                                       'config', 'competition.yaml')}, on_walls])
    return [navigation, tag_mapper,
            TimerAction(period=float(LaunchConfiguration('mission_delay').perform(context)), actions=[mission])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('run_dir', description='Level 1 output: map.yaml, map.pgm, tags.yaml'),
        DeclareLaunchArgument('mode', default_value='event2_patrol',
                              description='event2_patrol | event2_recovery'),
        DeclareLaunchArgument('map', default_value='sim/worlds/event2.yaml', description='world YAML'),
        DeclareLaunchArgument('tags', default_value='sim/worlds/event2_boxes.yaml',
                              description='tag boxes YAML (sim/fake_camera.py)'),
        DeclareLaunchArgument('tags_on_walls', default_value='true', description='as in event2.launch.py'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0'),
        DeclareLaunchArgument('frame_x', default_value='', description='Level 1 start in the world (truth topics)'),
        DeclareLaunchArgument('frame_y', default_value=''),
        DeclareLaunchArgument('frame_theta', default_value=''),
        DeclareLaunchArgument('seed', default_value='-1'),
        DeclareLaunchArgument('odom_v_noise', default_value='0.02'),
        DeclareLaunchArgument('odom_w_noise', default_value='0.02'),
        DeclareLaunchArgument('gyro_bias', default_value='0.0'),
        DeclareLaunchArgument('fork', default_value='false'),
        DeclareLaunchArgument('mission_delay', default_value='5.0',
                              description='s before mission_runner starts (event2.launch.py: 8)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=fake_robot),
        OpaqueFunction(function=stack),
        Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
             arguments=['-d', os.path.join(SIM_DIR, 'sim_tags.rviz')],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])

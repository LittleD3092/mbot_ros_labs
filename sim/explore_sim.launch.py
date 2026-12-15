#!/usr/bin/env python3
"""Checkpoint 3.2 exploration in simulation: fake MBot + the real stack.

Starts:
  1. sim/fake_mbot.py   (stands in for the robot + mbot_bringup)
  2. slam_node          (mbot_slam)
  3. navigation_node    (pose_source:=tf)
  4. controller_node    (use_localization:=true)
  5. exploration_node   (after explore_delay seconds, so SLAM has a first map)
  6. rviz2              (optional)
  7. tag_mapper         (with tags:=..., as in event2.launch.py: tag boxes from the camera
                         into /map_nav, which the planner and explorer then use; survey
                         saved to tags_out, default /tmp/sim_tags.yaml)

Usage (workspace root, after building mbot_nav and mbot_slam):
  ros2 launch sim/explore_sim.launch.py
  ros2 launch sim/explore_sim.launch.py map:=maze2
  ros2 launch sim/explore_sim.launch.py explore:=false   # set goals yourself in RViz
  ros2 launch sim/explore_sim.launch.py rviz:=false
  ros2 launch sim/explore_sim.launch.py map:=sim/worlds/event2.yaml tags:=sim/worlds/event2_boxes.yaml

Prefer `make sim-explore` from the host: it also cuts the container off from
the real robot (see the Makefile).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

SIM_DIR = os.path.dirname(os.path.abspath(__file__))
WS_DIR = os.path.dirname(SIM_DIR)


def fake_robot(context):
    m = LaunchConfiguration('map').perform(context)
    map_yaml = os.path.abspath(m) if m.endswith('.yaml') else os.path.join(WS_DIR, 'mbot_nav', 'maps', f'{m}.yaml')
    args = ['python3', os.path.join(SIM_DIR, 'fake_mbot.py'), '--ros-args',
            '-p', f'map_yaml:={map_yaml}']
    for name in ('start_x', 'start_y', 'start_theta', 'seed', 'odom_v_noise', 'odom_w_noise', 'gyro_bias',
                 'fork'):
        args += ['-p', f'{name}:={LaunchConfiguration(name).perform(context)}']
    for name in ('frame_x', 'frame_y', 'frame_theta'):   # optional (patrol_sim, Level 3)
        v = context.launch_configurations.get(name, '')
        if v:
            args += ['-p', f'{name}:={float(v)}']
    tags = LaunchConfiguration('tags').perform(context)
    if tags:
        args += ['-p', f'tags_yaml:={os.path.abspath(tags)}']
    return [ExecuteProcess(cmd=args, name='fake_mbot', output='screen')]


def generate_launch_description():
    tags = LaunchConfiguration('tags')
    on_walls = {'tags_on_walls': ParameterValue(LaunchConfiguration('tags_on_walls'), value_type=bool)}
    has_tags = IfCondition(PythonExpression(["'", tags, "' != ''"]))
    nav_map = [('/map', PythonExpression(["'/map_nav' if '", tags, "' else '/map'"]))]
    # mbot_nav's path_planning.rviz plus the sim's tag boxes and camera view (/sim/boxes)
    rviz_cfg = LaunchConfiguration('rviz_config')

    stack = [
        Node(package='mbot_slam', executable='slam_node', name='slam_node', output='screen',
             parameters=[{'keep_walls': ParameterValue(LaunchConfiguration('keep_walls'), value_type=float),
                          'max_turn_per_scan_for_mapping':
                          LaunchConfiguration('slam_max_turn_per_scan')}]),
        Node(package='mbot_nav', executable='navigation_node', name='navigation_node',
             output='screen', parameters=[{'pose_source': 'tf'}], remappings=nav_map),
        Node(package='mbot_nav', executable='controller_node', name='controller_node',
             output='screen', parameters=[{'use_localization': True, 'use_wall_map': True, 'stop_at_corners': True}], remappings=nav_map),
    ]

    exploration = TimerAction(
        period=LaunchConfiguration('explore_delay'),
        actions=[Node(package='mbot_nav', executable='exploration_node',
                      name='exploration_node', output='screen', remappings=nav_map,
                      # with tags, as in event2.launch.py: home after 5 min
                      parameters=[{'look_first': ParameterValue(LaunchConfiguration('look_first'), value_type=str),
                                   'return_after_sec': PythonExpression([LaunchConfiguration('explore_time'), " if '", tags, "' else 0.0"])}])],
        condition=IfCondition(LaunchConfiguration('explore')),
    )

    tag_mapper = Node(package='mbot_competition', executable='tag_mapper', name='tag_mapper',
                      output='screen', parameters=[{'output_file': LaunchConfiguration('tags_out'),
                                                   'grow': ParameterValue(LaunchConfiguration('grow'), value_type=float)},
                                                  on_walls],
                      condition=has_tags)

    wall_checker = Node(package='mbot_competition', executable='wall_checker', name='wall_checker',
                        output='screen', condition=has_tags,
                        parameters=[{'floor_first': ParameterValue(LaunchConfiguration('floor_first'), value_type=bool),
                                     'boxes_per_pair': ParameterValue(LaunchConfiguration('boxes_per_pair'), value_type=int),
                                     'required_pairs': ParameterValue(LaunchConfiguration('required_pairs'),
                                                                      value_type=int)}, on_walls])

    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='log',
                arguments=['-d', rviz_cfg], condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='maze1',
                              description='Map name in mbot_nav/maps (maze1, maze2, final_map) '
                                          'or a path to a map YAML'),
        DeclareLaunchArgument('start_x', default_value='0.0'),
        DeclareLaunchArgument('start_y', default_value='0.0'),
        DeclareLaunchArgument('start_theta', default_value='0.0'),
        DeclareLaunchArgument('seed', default_value='-1', description='-1 = random noise each run'),
        DeclareLaunchArgument('odom_v_noise', default_value='0.02',
                              description='fake odometry speed error, relative (0 = perfect odometry)'),
        DeclareLaunchArgument('odom_w_noise', default_value='0.02',
                              description='fake odometry turn-rate error, relative (0 = perfect odometry)'),
        DeclareLaunchArgument('gyro_bias', default_value='0.0',
                              description='fake gyro heading: constant turn-rate offset, rad/s 1-sigma (0 = wheel heading)'),
        DeclareLaunchArgument('slam_max_turn_per_scan', default_value='0.03',
                              description="slam_node: don't map scans turning more than this [rad]"),
        DeclareLaunchArgument('tags', default_value='',
                              description='tag boxes YAML (sim/fake_camera.py): boxes, camera, /detections'),
        DeclareLaunchArgument('keep_walls', default_value='0.16', description='as in event2.launch.py'),
        DeclareLaunchArgument('tags_on_walls', default_value='true', description='as in event2.launch.py'),
        DeclareLaunchArgument('fork', default_value='false',
                              description='true = the robot also collides with the forklift'),
        DeclareLaunchArgument('tags_out', default_value='/tmp/sim_tags.yaml',
                              description='where tag_mapper saves the survey (Level 1)'),
        DeclareLaunchArgument('grow', default_value='0.0', description='tag_mapper: extra room for the fork, m'),
        DeclareLaunchArgument('keep_walls', default_value='0.0',
                              description="slam_node: beams don't erase walls this close before their end, m (Event 3)"),
        DeclareLaunchArgument('look_first', default_value='',
                              description='exploring: look from here first, "x y deg, x y deg, ..." (map frame)'),
        DeclareLaunchArgument('floor_first', default_value='false',
                              description='look for boxes on all the floor before along the walls (Event 3)'),
        DeclareLaunchArgument('boxes_per_pair', default_value='1', description='boxes with the same IDs (Event 3: 2)'),
        DeclareLaunchArgument('required_pairs', default_value='4',
                              description='wall_checker: done after this many tag ID pairs'),
        DeclareLaunchArgument('explore_time', default_value='300.0', description='with tags: head home after this, s'),
        DeclareLaunchArgument('explore', default_value='true'),
        DeclareLaunchArgument('explore_delay', default_value='3.0'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('rviz_config', default_value=os.path.join(SIM_DIR, 'sim_tags.rviz')),
        OpaqueFunction(function=fake_robot),
        *stack,
        exploration,
        tag_mapper,
        wall_checker,
        rviz,
    ])

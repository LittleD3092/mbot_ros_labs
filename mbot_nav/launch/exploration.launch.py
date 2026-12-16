from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    # Map the planner and explorer use. slam_node always publishes /map; Event 2 passes
    # /map_nav (mbot_competition tag_mapper: /map plus the tag boxes the lidar can't see).
    map_topic = LaunchConfiguration('map_topic')

    slam_node = Node(
        package='mbot_slam',
        executable='slam_node',
        name='slam_node',
        output='screen',
        parameters=[{'keep_walls': ParameterValue(LaunchConfiguration('keep_walls'), value_type=float)}],
    )

    navigation_node = Node(
        package='mbot_nav',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{'pose_source': 'tf'}],
        remappings=[('/map', map_topic)],
    )

    controller_node = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_localization': True,
                     'use_wall_map': ParameterValue(LaunchConfiguration('use_wall_map'), value_type=bool),
                     'stop_at_corners': ParameterValue(LaunchConfiguration('stop_at_corners'), value_type=bool)}],
        remappings=[('/map', map_topic)],   # near-wall lookahead on the planner's map
    )

    exploration_node = Node(
        package='mbot_nav',
        executable='exploration_node',
        name='exploration_node',
        output='screen',
        parameters=[{'survey_priority': ParameterValue(LaunchConfiguration('survey_priority'), value_type=bool),
                     'manual_goals': ParameterValue(LaunchConfiguration('manual_goals'), value_type=bool),
                    'look_first': ParameterValue(LaunchConfiguration('look_first'),value_type=str),
                     'return_after_sec': ParameterValue(LaunchConfiguration('return_after_sec'),
                                                         value_type=float)}],
        remappings=[('/map', map_topic)],
    )

    return LaunchDescription([
        DeclareLaunchArgument('map_topic', default_value='/map',
                              description='map for navigation_node and exploration_node'),
        DeclareLaunchArgument('keep_walls', default_value='0.0',
                              description="slam_node: beams don't erase walls this close before their end, m"),
        DeclareLaunchArgument('look_first', default_value='',
                              description='exploring: look from here first, "x y deg, x y deg, ..." (map frame)'),
        DeclareLaunchArgument('return_after_sec', default_value='0.0',
                              description='exploration_node heads home this long after the start (0 = never)'),
        DeclareLaunchArgument('survey_priority', default_value='false'),
        DeclareLaunchArgument('manual_goals', default_value='false', description='as in event2.launch.py'),
        # Event 2 controller behaviour, off for everything else (Event 3 and the labs)
        DeclareLaunchArgument('use_wall_map', default_value='false',
                              description='controller: shorter lookahead near walls'),
        DeclareLaunchArgument('stop_at_corners', default_value='false',
                              description='controller: stop and turn at sharp corners'),
        slam_node,
        navigation_node,
        controller_node,
        exploration_node,
    ])

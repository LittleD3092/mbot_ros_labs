from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    map_name_arg = DeclareLaunchArgument(
        'map_name',
        description='Map file name (without .yaml extension)'
    )

    # true: no start pose given, localization_node finds it by searching the map (Event 2 Level 3)
    global_init_arg = DeclareLaunchArgument('global_init', default_value='false')
    # Map for navigation_node (localization always uses /map). Event 2 passes /map_nav
    # (mbot_competition tag_mapper: /map plus the tag boxes the lidar can't see).
    map_topic_arg = DeclareLaunchArgument('map_topic', default_value='/map')

    map_file_path = PathJoinSubstitution([
        get_package_share_directory('mbot_nav'),
        'maps',
        [LaunchConfiguration('map_name'), '.yaml']
    ])

    map_server = Node(
        package='nav2_map_server',
        executable='map_server',
        name='map_server',
        output='screen',
        parameters=[{'yaml_filename': map_file_path, 'use_sim_time': False}]
    )

    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_map_server',
        output='screen',
        parameters=[{'autostart': True}, {'node_names': ['map_server']}]
    )

    localization_node = Node(
        package='mbot_slam',
        executable='localization_node',
        name='localization_node',
        output='screen',
        parameters=[{'publish_tf': True,
                     'global_init': ParameterValue(LaunchConfiguration('global_init'), value_type=bool)}]
    )

    navigation_node = Node(
        package='mbot_nav',
        executable='navigation_node',
        name='navigation_node',
        output='screen',
        parameters=[{'pose_source': 'tf'}],
        remappings=[('/map', LaunchConfiguration('map_topic'))],
    )

    controller_node = Node(
        package='mbot_nav',
        executable='controller_node',
        name='controller_node',
        output='screen',
        parameters=[{'use_localization': True,
                     'use_wall_map': ParameterValue(LaunchConfiguration('use_wall_map'), value_type=bool),
                     'stop_at_corners': ParameterValue(LaunchConfiguration('stop_at_corners'), value_type=bool)}],
        remappings=[('/map', LaunchConfiguration('map_topic'))],   # near-wall lookahead on the planner's map
    )

    return LaunchDescription([
        map_name_arg,
        global_init_arg,
        map_topic_arg,
        # Event 2 controller behaviour, off for everything else (Event 3 and the labs)
        DeclareLaunchArgument('use_wall_map', default_value='false',
                              description='controller: shorter lookahead near walls'),
        DeclareLaunchArgument('stop_at_corners', default_value='false',
                              description='controller: stop and turn at sharp corners'),
        map_server,
        lifecycle_manager,
        localization_node,
        navigation_node,
        controller_node,
    ])

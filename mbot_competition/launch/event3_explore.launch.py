"""Event 3, before the scored run: explore from START, and save the map and every crate's place and IDs
as event3_warehouse_map(.yaml, .pgm, _tags.yaml) for event3.launch.py. Event 2's Level 1, except
that it looks for two crates with each ID pair."""
import os

import yaml
from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    with open(os.path.join(get_package_share_directory('mbot_competition'), 'config', 'competition.yaml')) as f:
        look_first = yaml.safe_load(f)['event3']['look_first']
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('mbot_competition'), 'launch', 'event2.launch.py'])),
        launch_arguments={
            'mode': 'event2_explore',
            'map_name': os.path.expanduser('~/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map'),
            'floor_first': 'true',
            'tags_on_walls': 'false',    # crates, with two IDs each
            'boxes_per_pair': '2',       # green and red
            'explore_time': '480',
            'look_first': look_first,
            'keep_walls': '0.16',
        }.items())])

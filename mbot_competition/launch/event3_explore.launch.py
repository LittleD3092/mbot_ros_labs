"""Event 3, before the scored run: explore from START, and save the map and every crate's place and IDs
as event3_warehouse_map(.yaml, .pgm, _tags.yaml) for event3.launch.py. Event 2's Level 1, except
that it looks at every wall: there are two crates with each ID."""
import os

from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    return LaunchDescription([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('mbot_competition'), 'launch', 'event2.launch.py'])),
        launch_arguments={
            'mode': 'event2_explore',
            'map_name': os.path.expanduser('~/mbot_ros_labs/mbot_nav/maps/event3_warehouse_map'),
            'required_pairs': '99',      # never enough
            'explore_time': '480',
            'grow': '0.04',              # the fork
        }.items())])

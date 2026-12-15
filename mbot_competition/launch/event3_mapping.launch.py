from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():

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
        )
    )

    foxglove = Node(
        package='foxglove_bridge',
        executable='foxglove_bridge',
        name='foxglove_bridge',
        output='screen',
    )

    map_save = ExecuteProcess(
        cmd=[
            'bash', '-lc',
            'source /opt/ros/jazzy/setup.bash && '
            'source /home/mbot/mbot_ws/install/setup.bash && '
            'source /home/mbot/mbot_ros_labs/install/setup.bash && '
            'echo "Waiting for exploration to finish..." && '
            'msg=$(ros2 topic echo /exploration_complete '
            'std_msgs/msg/Bool --once) && '
            'if printf "%s\\n" "$msg" | grep -q "data: true"; then '
            'echo "Exploration complete. Saving map..." && '
            'ros2 run nav2_map_server map_saver_cli '
            '-t /map '
            '-f /home/mbot/mbot_ros_labs/src/mbot_nav/maps/event3_warehouse_map '
            '--free 0.196; '
            'else '
            'echo "Exploration completion was not true. Map not saved."; '
            'exit 1; '
            'fi'
        ],
        output='screen',
    )

    return LaunchDescription([
        hardware,
        exploration,
        foxglove,
        map_save,
    ])

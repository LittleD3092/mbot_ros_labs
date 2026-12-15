from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    camera_config = PathJoinSubstitution([
        FindPackageShare('mbot_competition'),
        'config',
        'camera.yaml',
    ])

    apriltag_config = PathJoinSubstitution([
        FindPackageShare('mbot_competition'),
        'config',
        'tags_custom48h12.yaml',
    ])

    camera_node = Node(
        package='camera_ros',
        executable='camera_node',
        name='camera',
        parameters=[camera_config],
        output='screen',
    )

    rectify_node = Node(
        package='image_proc',
        executable='rectify_node',
        name='rectify_node',
        remappings=[
            ('image', '/camera/image_raw'),
            ('camera_info', '/camera/camera_info'),
        ],
        output='screen',
    )

    apriltag_node = Node(
        package='apriltag_ros',
        executable='apriltag_node',
        name='apriltag_node',
        # Custom48h12 is measured across 6 of its 10 cells
        parameters=[apriltag_config, {'size': ParameterValue(
            PythonExpression(['0.6 * ', LaunchConfiguration('tag_width')]), value_type=float)}],
        remappings=[
            ('image_rect', '/image_rect'),
            ('camera_info', '/camera/camera_info'),
        ],
        output='screen',
    )

    return LaunchDescription([
        DeclareLaunchArgument('tag_width', default_value='0.09',
                              description='printed width of the whole tag pattern, m'),
        camera_node,
        RegisterEventHandler(
            OnProcessStart(
                target_action=camera_node,
                on_start=[
                    rectify_node,
                    RegisterEventHandler(
                        OnProcessStart(
                            target_action=rectify_node,
                            on_start=[apriltag_node],
                        )
                    ),
                ],
            )
        ),
    ])

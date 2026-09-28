from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    video_path = LaunchConfiguration('video_path')

    camera_node = Node(
        package='armor_detector',
        executable='camera_node',
        name='camera_node',
        output='screen',
        parameters=[{
            'video_path': video_path,
        }],
    )

    armor_detection_node = Node(
        package='armor_detector',
        executable='detect_node',
        name='detect_node',
        output='screen',
        emulate_tty=True,
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'video_path',
            default_value='',
            description='本地测试视频路径，由 camera_node 循环播放',
        ),
        camera_node,
        armor_detection_node,
    ])

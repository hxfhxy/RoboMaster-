from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='galaxy_camera',
            executable='galaxy_camera_node',
            name='galaxy_camera',
            output='screen',
            parameters=[{
                'exposure_time': 15000,
                'gain': 1.2,
                'use_sensor_data_qos': False,
            }],
            remappings=[
                ('image_raw', '/armor/image_raw'),
            ],
        ),
        Node(
            package='armor_detector',
            executable='detect_node',
            name='detect_node',
            output='screen',
            emulate_tty=True,
        ),
    ])

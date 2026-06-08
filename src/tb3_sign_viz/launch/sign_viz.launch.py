from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='tb3_sign_viz',
            executable='sign_viz_node',
            name='sign_viz_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                {
                    'image_topic': '/image_raw',
                    'traffic_topic': '/traffic_light',
                    'slow_topic': '/slow_sign',
                    'cmd_topic': '/cmd_vel',
                    'viz_topic': '/sign_viz/image',
                }
            ]
        )
    ])

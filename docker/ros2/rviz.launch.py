from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    config = Path(__file__).with_name('fisheye.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=str(config)),
        # Pi B already aligned both images and measured Z in metres.
        Node(
            package='depth_image_proc', executable='point_cloud_xyzrgb_node',
            parameters=[{'exact_sync': True}],
            remappings=[
                ('depth_registered/image_rect', '/fisheye/depth/image_rect'),
                ('rgb/image_rect_color', '/fisheye/color/image_rect'),
                ('rgb/camera_info', '/fisheye/color/camera_info'),
                ('points', '/fisheye/points'),
            ],
            output='screen', on_exit=[Shutdown()]),
        Node(
            package='rviz2', executable='rviz2', arguments=['-d', LaunchConfiguration('config')],
            output='screen', on_exit=[Shutdown()]),
    ])

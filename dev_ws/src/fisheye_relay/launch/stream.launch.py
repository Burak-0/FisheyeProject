from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=['ign', 'gazebo', '-r',
                 '/home/dockeruser/project/worlds/fisheye_calib_world.sdf'],
            output='screen'),
        Node(
            package='ros_gz_bridge', executable='parameter_bridge',
            arguments=[
                '/fisheye_1/image@sensor_msgs/msg/Image[ignition.msgs.Image',
                '/fisheye_2/image@sensor_msgs/msg/Image[ignition.msgs.Image',
            ],
            output='screen'),
        Node(package='fisheye_relay', executable='relay', output='screen'),
    ])

"""独立启动相机采集节点与相机安装坐标变换。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'video_device',
            default_value=('/dev/v4l/by-id/'
                           'usb-HD_720P_Webcam_HD_720P_Webcam_20130901'
                           '-video-index0')),
        DeclareLaunchArgument('width', default_value='640'),
        DeclareLaunchArgument('height', default_value='480'),
        DeclareLaunchArgument('camera_x', default_value='-0.20'),
        DeclareLaunchArgument('camera_y', default_value='0'),
        DeclareLaunchArgument('camera_z', default_value='0.35'),
        DeclareLaunchArgument('camera_roll', default_value='0'),
        DeclareLaunchArgument('camera_pitch', default_value='0.0523598776'),
        DeclareLaunchArgument('camera_yaw', default_value='0'),
        DeclareLaunchArgument('enable_camera_optical_tf', default_value='false'),
        Node(package='opi_robot', executable='camera_node', name='camera_node',
             output='screen', parameters=[{
                 'device': LaunchConfiguration('video_device'),
                 'width': ParameterValue(LaunchConfiguration('width'), value_type=int),
                 'height': ParameterValue(LaunchConfiguration('height'), value_type=int),
                 'pixel_format': 'MJPG',
                 'frame_id': 'camera_link',
             }]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='camera_mount_tf',
             arguments=['--x', LaunchConfiguration('camera_x'),
                        '--y', LaunchConfiguration('camera_y'),
                        '--z', LaunchConfiguration('camera_z'),
                        '--roll', LaunchConfiguration('camera_roll'),
                        '--pitch', LaunchConfiguration('camera_pitch'),
                        '--yaw', LaunchConfiguration('camera_yaw'),
                        '--frame-id', 'base_link', '--child-frame-id', 'camera_link']),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='camera_optical_tf',
             condition=IfCondition(LaunchConfiguration('enable_camera_optical_tf')),
             arguments=['--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame',
                        '--x', '0', '--y', '0', '--z', '0',
                        '--roll', '-1.5707963267948966', '--pitch', '0',
                        '--yaw', '-1.5707963267948966']),
    ])

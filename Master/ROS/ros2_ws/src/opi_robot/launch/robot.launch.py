"""启动文件：激光雷达 + 融合 + 可选巡检视觉。

第一阶段约束：enable_cmd_vel 默认 false，不向底盘发速度指令。

设备路径默认值来自香橙派现场实测（2026-11-06 只读核对）：

- 雷达：``/dev/serial/by-path/platform-fc8c0000.usb-usb-0:1:1.0-port0``
  by-path 含 USB 控制器与物理端口号，换 USB 口就会变。
不要写 /dev/ttyUSB0：枚举顺序变化会指向别的设备。
相机由 camera.launch.py 独立启动，详见 docs/device-paths.md。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """生成雷达、融合与可选巡检视觉节点的启动描述。"""
    lidar_port = LaunchConfiguration('lidar_port')
    enable_cmd = LaunchConfiguration('enable_cmd_vel')
    angle_origin = LaunchConfiguration('angle_origin')


    return LaunchDescription([
        DeclareLaunchArgument(
            'lidar_port',
            default_value=('/dev/serial/by-path/'
                           'platform-fc8c0000.usb-usb-0:1:1.0-port0'),
            description='激光雷达串口，必须是现场实测的 by-path 稳定路径'),
        DeclareLaunchArgument('enable_cmd_vel', default_value='false',
                              description='是否发布 cmd_vel，第一阶段保持 false'),
        DeclareLaunchArgument('angle_origin', default_value='mirror',
                              description='角度约定：mirror 或 raw'),
# WP4 inspection vision stays opt-in until a measured model and labels are supplied.
        # 在提供实测模型与标签前，WP4 巡检视觉保持可选启用。
        DeclareLaunchArgument('enable_inspection_vision', default_value='false'),
        DeclareLaunchArgument('inspection_backend', default_value='auto'),
        DeclareLaunchArgument('inspection_model_file', default_value=''),
        DeclareLaunchArgument('inspection_labels_file', default_value=''),
        DeclareLaunchArgument('inspection_capture_dir', default_value='~/.cache/iir/captures'),
        DeclareLaunchArgument('body_half_length', default_value='0.0'),
        DeclareLaunchArgument('body_half_width', default_value='0.0'),
        DeclareLaunchArgument('body_center_x', default_value='0.0'),

        # WP4 inspection capture also reuses the shared camera stream.
        # WP4 巡检抓拍同样复用共享相机流。
        Node(package='iir_vision_rknn', executable='inspection_vision_node',
             name='iir_vision_rknn', output='screen',
             condition=IfCondition(LaunchConfiguration('enable_inspection_vision')),
             parameters=[{
                 'backend': LaunchConfiguration('inspection_backend'),
                 'model_file': LaunchConfiguration('inspection_model_file'),
                 'labels_file': LaunchConfiguration('inspection_labels_file'),
                 'capture_dir': LaunchConfiguration('inspection_capture_dir'),
             }]),

        Node(
            package='opi_robot',
            executable='lidar_node',
            name='lidar_node',
            output='screen',
            parameters=[{
                'lidar_port': lidar_port,
                'baudrate': 230400,
                'frame_id': 'laser',
                'bins': 360,
                'range_min': 0.02,
                'range_max': 12.0,
                'stale_point_age': 0.5,
                'origin': angle_origin,
                # Rotate LiDAR scan +90 deg in mirror mode so physical front (previously LEFT) aligns with 0 deg (TOP).
                # 在 mirror 模式下叠加 +90° 偏置，使车头正前与 /scan 0°（雷达正上方）严格对齐。
                'angle_offset_deg': 90.0,
                'frame_timeout': 0.5,
                'recovery_coverage': 0.9,
                'reconnect_interval': 2.0,
            }],
        ),

        Node(
            package='opi_robot',
            executable='fusion_node',
            name='fusion_node',
            output='screen',
            parameters=[{
                # 雷达停车阈值为 0.3 m（2026-11-29 用户要求）。
                'stop_distance': 0.3,
                'slow_distance': 0.90,
                'front_half_angle_deg': 30.0,
                # 与底盘桥 PLACEHOLDER_MAX_LINEAR_MPS 保持一致，超限会被判 NAV_INVALID
                'max_linear': 0.4,
                'enable_cmd_vel': enable_cmd,
                'cruise_timeout': 0.0,   # ≤0 = 无限运行直到手动停止
                # 巡航档 0.4 m/s；融合节点取它与 max_linear 的较小值。
                'cruise_linear': 0.4,
                'scan_timeout': 1.0,
                'lidar_diag_timeout': 2.0,
                'auto_turn': False,
                'body_half_length': ParameterValue(LaunchConfiguration('body_half_length'), value_type=float),
                'body_half_width': ParameterValue(LaunchConfiguration('body_half_width'), value_type=float),
                'body_center_x': ParameterValue(LaunchConfiguration('body_center_x'), value_type=float),
            }],
        ),

        ])

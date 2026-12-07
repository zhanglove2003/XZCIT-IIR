"""C50C 定位模式 launch（map_server + AMCL + lifecycle_manager_localization）。

由 systemd 用户单元 c50c-localization.service 拉起，仅加载已保存地图与
AMCL 激光定位，不启动 slam_toolbox，避免双发布 map->odom。
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

LIFECYCLE_NODES = ['map_server', 'amcl']

# Repo-relative defaults resolved from this file so the release tree is relocatable.
# 从本文件位置解析仓库内默认路径，保证发布树可整体迁移。
_ROS_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
_DEFAULT_PARAMS = os.path.join(_ROS_DIR, 'config', 'localization_params.yaml')
_DEFAULT_MAP = os.path.join(
    _ROS_DIR, 'config', 'maps', 'c50c-field-20261120',
    'c50c-field-20261120.yaml')


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    map_yaml = LaunchConfiguration('map_yaml')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    log_level = LaunchConfiguration('log_level')

    # The map YAML is injected here so no board-specific absolute path lives in
    # the parameters file.
    # 地图 YAML 在此注入，参数文件里不再保存板端绝对路径。
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'map_server.ros__parameters.yaml_filename': map_yaml,
        },
        convert_types=True)

    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    loc_nodes = GroupAction(actions=[
        Node(
            package='nav2_map_server',
            executable='map_server',
            name='map_server',
            output='screen',
            respawn=False,
            respawn_delay=2.0,
            arguments=['--ros-args', '--log-level', log_level],
            remappings=tf_remap,
            parameters=[configured_params],
        ),
        Node(
            package='nav2_amcl',
            executable='amcl',
            name='amcl',
            output='screen',
            respawn=False,
            respawn_delay=2.0,
            arguments=['--ros-args', '--log-level', log_level],
            remappings=tf_remap,
            parameters=[configured_params],
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_localization',
            output='screen',
            arguments=['--ros-args', '--log-level', log_level],
            parameters=[
                {'use_sim_time': use_sim_time},
                {'autostart': autostart},
                {'node_names': LIFECYCLE_NODES},
            ],
        ),
    ])

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        DeclareLaunchArgument(
            'params_file',
            default_value=_DEFAULT_PARAMS,
            description='Absolute path to localization_params.yaml',
        ),
        DeclareLaunchArgument(
            'map_yaml',
            default_value=_DEFAULT_MAP,
            description='Absolute path to the map YAML loaded by map_server',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        loc_nodes,
    ])

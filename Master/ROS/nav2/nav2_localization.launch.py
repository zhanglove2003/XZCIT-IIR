"""C50C 定位模式 launch（map_server + AMCL + lifecycle_manager_localization）。

由 systemd 用户单元 c50c-localization.service 拉起，仅加载已保存地图与
AMCL 激光定位，不启动 slam_toolbox，避免双发布 map->odom。
"""
import importlib.util
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

LIFECYCLE_NODES = ['map_server', 'amcl']

# Repo-relative defaults resolved from this file so the release tree is relocatable.
# 从本文件位置解析仓库内默认路径，保证发布树可整体迁移。
_HERE = os.path.dirname(os.path.abspath(__file__))
_ROS_DIR = os.path.dirname(_HERE)
_DEFAULT_PARAMS = os.path.join(_ROS_DIR, 'config', 'localization_params.yaml')
_DEFAULT_MAP = os.path.join(
    _ROS_DIR, 'config', 'maps', 'c50c-field-20261120',
    'c50c-field-20261120.yaml')


def _load_asset_paths():
    """按文件路径加载同目录的 nav2_asset_paths.py。

    ROS 2 用 SourceFileLoader 加载 launch 文件且不把本目录加入 sys.path，
    因此普通 import 不可用，只能按路径加载。
    """
    path = os.path.join(_HERE, 'nav2_asset_paths.py')
    spec = importlib.util.spec_from_file_location('nav2_asset_paths', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


_ASSET_PATHS = _load_asset_paths()


def generate_launch_description():
    params_file = LaunchConfiguration('params_file')
    use_sim_time = LaunchConfiguration('use_sim_time')
    autostart = LaunchConfiguration('autostart')
    log_level = LaunchConfiguration('log_level')

    # The map YAML is injected here so no board-specific absolute path lives in
    # the parameters file. The path resolves at launch time through the same
    # five-tier priority run-nav.sh uses: explicit map_yaml:= override, an
    # absolute path in params_file (the site's own map), a site path frozen in
    # $IIR_BASE_DIR/site-nav-assets.json, an absolute path in the previous
    # release tree, then the repo-shipped default. A missing site map fails the
    # launch instead of silently falling back.
    # 地图 YAML 在此注入，参数文件里不再保存板端绝对路径。路径在 launch 期按
    # 与 run-nav.sh 一致的五级优先级解析：显式 map_yaml:= 覆盖、params_file 中
    # 记录的站点绝对路径、$IIR_BASE_DIR/site-nav-assets.json 里固化的站点路径、
    # 上一发布树里记录的绝对路径、仓库内置默认值；站点地图缺失时直接失败，
    # 不静默回退。
    map_yaml = _ASSET_PATHS.AssetPathSubstitution(
        name='map_yaml',
        argument='map_yaml',
        params_argument='params_file',
        dotted_key='map_server.ros__parameters.yaml_filename',
        default_path=_DEFAULT_MAP)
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
            default_value='',
            description='绝对路径覆盖；留空则按 params_file 记录与内置默认值解析',
        ),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        loc_nodes,
    ])

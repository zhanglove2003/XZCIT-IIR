"""C50C 导航模式 launch（候选，未部署）。

目的：让 velocity_smoother 的真实输出落在 /cmd_vel_smoothed，而不是被
Humble 自带 navigation_launch.py 重映射到 /cmd_vel。

做法：不直接 Include nav2_bringup/navigation_launch.py（它把
('cmd_vel_smoothed','cmd_vel') 写死在 Node/ComposableNode 上，launch 层
无法覆盖），而是按同一节点集合逐项声明，唯一差异是 velocity_smoother 的
重映射：
    cmd_vel          -> /cmd_vel_nav        （smoother 输入 = controller_server 输出）
    cmd_vel_smoothed -> /cmd_vel_smoothed   （smoother 输出，relay 订阅它）

同时拉起 nav_relay.py（/cmd_vel_smoothed -> /nav_cmd_vel）。

本 launch 只启动软件节点，不启动建图、不启动硬件驱动、不发速度。
导航模式下不允许 slam_toolbox 同时运行（map->odom 单发布者，见 README 第 4 节）。
"""
import importlib.util
import os

from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess,
                            GroupAction, SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml

SMOOTHER_INPUT = '/cmd_vel_nav'        # navigation_launch.py:122 remap cmd_vel->cmd_vel_nav
SMOOTHER_OUTPUT = '/cmd_vel_smoothed'  # navigation_launch.py:183 把它改成了 cmd_vel（本文件修正）
# relay 显式命令行（字符串形式，与 nav_relay.py parse_args 的默认值同值；start_relay 不读它）
RELAY_LIN_EFF = '0.78'
RELAY_MAX_OUT = '0.15'
RELAY_MAX_ANG = '0.65'
RELAY_TURN_PRIO = '0.38'
RELAY_TURN_REL = '0.14'
RELAY_STALE = '1.0'

# Keepout filter servers go FIRST: lifecycle_manager activates in list order,
# and the costmap filters need the mask/info topics (TRANSIENT_LOCAL) alive.
# keepout 滤波器服务端放在最前：lifecycle_manager 按列表顺序激活，
# 代价地图滤波器依赖 TRANSIENT_LOCAL 的掩膜与滤波信息话题先就绪。
LIFECYCLE_NODES = ['filter_mask_server', 'costmap_filter_info_server',
                   'controller_server', 'planner_server', 'behavior_server',
                   'bt_navigator', 'waypoint_follower', 'velocity_smoother']


def _common(name):
    return dict(name=name, output='screen')


# Repo-relative defaults resolved from this file so the release tree is relocatable.
# 从本文件位置解析仓库内默认路径，保证发布树可整体迁移。
_HERE = os.path.dirname(os.path.abspath(__file__))
_ROS_DIR = os.path.dirname(_HERE)
_DEFAULT_KEEPOUT = os.path.join(
    _ROS_DIR, 'config', 'maps', 'c50c-field-20261120',
    'c50c-field-20261120_keepout.yaml')
_DEFAULT_BT_TO_POSE = os.path.join(_HERE, 'bt_navigate_to_pose_no_spin_backup.xml')
_DEFAULT_BT_THROUGH_POSES = os.path.join(
    _HERE, 'bt_navigate_through_poses_no_spin_backup.xml')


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
    relay_script = LaunchConfiguration('relay_script')
    start_relay = LaunchConfiguration('start_relay')
    # Keep commissioning limits until measured speed and steering are accepted.
    # 在实测速度与转向验收前保留首调限值。
    # The keepout mask and behaviour trees are injected here so no board-specific
    # absolute path lives in the parameters file. Each resolves at launch time
    # through the same five-tier priority run-nav.sh uses: explicit override, an
    # absolute path in params_file (site assets), a site path frozen in
    # $IIR_BASE_DIR/site-nav-assets.json, an absolute path in the previous
    # release tree, then the repo-shipped default. A missing site asset fails the
    # launch rather than silently falling back to the all-free default mask.
    # 禁行掩膜与行为树在此注入，参数文件里不再保存板端绝对路径。三者均在 launch
    # 期按与 run-nav.sh 一致的五级优先级解析：显式覆盖、params_file 中记录的站点
    # 绝对路径、$IIR_BASE_DIR/site-nav-assets.json 里固化的站点路径、上一发布树
    # 里记录的绝对路径、仓库内置默认值；站点资产缺失时直接失败，不静默退回默认掩膜。
    keepout_yaml = _ASSET_PATHS.AssetPathSubstitution(
        name='keepout_yaml',
        argument='keepout_yaml',
        params_argument='params_file',
        dotted_key='filter_mask_server.ros__parameters.yaml_filename',
        default_path=_DEFAULT_KEEPOUT)
    bt_to_pose_xml = _ASSET_PATHS.AssetPathSubstitution(
        name='bt_to_pose_xml',
        argument='bt_to_pose_xml',
        params_argument='params_file',
        dotted_key='bt_navigator.ros__parameters.default_nav_to_pose_bt_xml',
        default_path=_DEFAULT_BT_TO_POSE)
    bt_through_poses_xml = _ASSET_PATHS.AssetPathSubstitution(
        name='bt_through_poses_xml',
        argument='bt_through_poses_xml',
        params_argument='params_file',
        dotted_key='bt_navigator.ros__parameters.default_nav_through_poses_bt_xml',
        default_path=_DEFAULT_BT_THROUGH_POSES)
    configured_params = RewrittenYaml(
        source_file=params_file,
        param_rewrites={
            'desired_linear_vel': LaunchConfiguration('max_speed'),
            'filter_mask_server.ros__parameters.yaml_filename': keepout_yaml,
            'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': bt_to_pose_xml,
            'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':
                bt_through_poses_xml,
        }, convert_types=True)

    # 注意：ROS2 launch 的 Node 不接受 **kwargs，统一显式写出

    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    nav_nodes = GroupAction(actions=[
        # Nav2 keepout filter servers (mask publisher + filter info publisher).
        # Nav2 禁行区滤波器服务端（掩膜发布 + 滤波器元信息发布）。
        Node(package='nav2_map_server', executable='map_server',
             name='filter_mask_server', output='screen', parameters=[configured_params]),
        Node(package='nav2_map_server', executable='costmap_filter_info_server',
             name='costmap_filter_info_server', output='screen', parameters=[configured_params]),
        Node(package='nav2_controller', executable='controller_server',
             respawn=True, respawn_delay=2.0,
             arguments=['--ros-args', '--log-level', log_level],
             remappings=tf_remap + [('cmd_vel', 'cmd_vel_nav')], name='controller_server', output='screen', parameters=[configured_params]),
        Node(package='nav2_smoother', executable='smoother_server',
             remappings=tf_remap, name='smoother_server', output='screen', parameters=[configured_params]),
        Node(package='nav2_planner', executable='planner_server',
             remappings=tf_remap, name='planner_server', output='screen', parameters=[configured_params]),
        Node(package='nav2_behaviors', executable='behavior_server',
             respawn=False, respawn_delay=2.0,
             arguments=['--ros-args', '--log-level', log_level],
             # BackUp 速度经平滑器和 nav_relay 进入现有安全链路。
             remappings=tf_remap + [('cmd_vel', SMOOTHER_INPUT)], name='behavior_server', output='screen', parameters=[configured_params]),
        Node(package='nav2_bt_navigator', executable='bt_navigator',
             respawn=False, respawn_delay=2.0,
             arguments=['--ros-args', '--log-level', log_level],
             remappings=tf_remap, name='bt_navigator', output='screen', parameters=[configured_params]),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             respawn=False, respawn_delay=2.0,
             arguments=['--ros-args', '--log-level', log_level],
             remappings=tf_remap, name='waypoint_follower', output='screen', parameters=[configured_params]),
        # 与标准 navigation_launch.py 的唯一差异（其余节点 remap 与之逐项一致）。
        # smoother 显式启用：本 Node 无 condition，由 lifecycle_manager_navigation 统一 autostart；
        # 参数块 nav2_params.yaml:velocity_smoother 给出 max/min_velocity。
        # 订阅默认名 cmd_vel（libvelocity_smoother_core.so 字符串）→ /cmd_vel_nav；
        # 发布默认名 cmd_vel_smoothed（同一 .so 字符串）→ /cmd_vel_smoothed（不 remap 成 cmd_vel）。
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             respawn=False, respawn_delay=2.0,
             arguments=['--ros-args', '--log-level', log_level],
             remappings=tf_remap + [('cmd_vel', SMOOTHER_INPUT),
                                    ('cmd_vel_smoothed', SMOOTHER_OUTPUT)],
             name='velocity_smoother', output='screen', parameters=[configured_params]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             arguments=['--ros-args', '--log-level', log_level],
             parameters=[{'use_sim_time': use_sim_time},
                         {'autostart': autostart},
                         # bond_timeout 0 = never break: planner's global costmap
                         # waits for AMCL's map->odom TF at boot; a 4s bond timeout
                         # aborts the whole bringup when AMCL loses the boot race.
                         # bond_timeout 0 = 永不断链：planner 全局代价地图开机等待
                         # AMCL 的 map->odom TF，4s 默认超时会在竞态下中止整序。
                         {'bond_timeout': 0.0},
                         {'node_names': LIFECYCLE_NODES}]),
    ])

    # relay 的所有换算常数/上限都显式传参（不依赖脚本默认值），relay 启动日志会逐项回显。
    relay = ExecuteProcess(
        cmd=['python3', relay_script,
             '--in', SMOOTHER_OUTPUT, '--out', '/nav_cmd_vel',
             '--lin-eff', RELAY_LIN_EFF,
             '--max-out', LaunchConfiguration('relay_max_out'), '--max-ang', RELAY_MAX_ANG,
             '--turn-priority-wz', RELAY_TURN_PRIO,
             '--turn-release-wz', RELAY_TURN_REL,
             '--min-turning-radius', LaunchConfiguration('min_turning_radius'),
             '--stale-timeout', RELAY_STALE,
             '--allow-reverse'],
        output='screen',
        condition=IfCondition(start_relay),
    )

    udp_profile = os.path.join(
        os.path.dirname(os.path.abspath(__file__)), 'fastrtps_udp.xml')
    env_actions = [
        SetEnvironmentVariable('RCUTILS_LOGGING_BUFFERED_STREAM', '1'),
        SetEnvironmentVariable('PYTHONUNBUFFERED', '1'),
    ]
    if os.path.isfile(udp_profile):
        env_actions.append(
            SetEnvironmentVariable('FASTRTPS_DEFAULT_PROFILES_FILE',
                                   udp_profile))

    return LaunchDescription(env_actions + [
        DeclareLaunchArgument('params_file',
                              default_value=os.path.join(
                                  _HERE, 'nav2_params_20261120.yaml'),
                              description='绝对路径；单写 params_file= 会被 ros2 当未知参数'),
        DeclareLaunchArgument('keepout_yaml',
                              default_value='',
                              description='绝对路径覆盖；留空则按 params_file 记录与内置默认值解析'),
        DeclareLaunchArgument('bt_to_pose_xml',
                              default_value='',
                              description='绝对路径覆盖；留空则按 params_file 记录与内置默认值解析'),
        DeclareLaunchArgument('bt_through_poses_xml',
                              default_value='',
                              description='绝对路径覆盖；留空则按 params_file 记录与内置默认值解析'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('autostart', default_value='true'),
        DeclareLaunchArgument('log_level', default_value='info'),
        DeclareLaunchArgument('relay_script',
                              default_value=os.path.join(_HERE, 'nav_relay.py')),
        DeclareLaunchArgument('start_relay', default_value='true'),
        DeclareLaunchArgument('min_turning_radius', default_value='0.0',
                              description='Reject tighter navigation turns; 0 preserves commissioning mode, 0.8 enables acceptance radius'),
        DeclareLaunchArgument('max_speed', default_value='0.12',
                              description='Controller desired linear speed in m/s'),
        DeclareLaunchArgument('relay_max_out', default_value=RELAY_MAX_OUT),
        nav_nodes,
        relay,
    ])

"""Nav2 资产路径解析（地图 / 禁行掩膜 / 行为树）。

站点升级场景：旧版 wp5.env 不含 IIR_MAP_YAML、IIR_KEEPOUT_YAML、
IIR_BT_TO_POSE_XML、IIR_BT_THROUGH_POSES_XML，而站点 params 文件里写的是
板端绝对路径。若发布时无条件把这些字段改写成发布树内置资产，升级后的机器人
会静默丢掉站点地图和禁行区——禁行掩膜退化为“全部通行”属于安全降级，必须禁止。

三级优先级（deploy/run-nav.sh 与两个 launch 文件共用本模块，保证行为一致）：

  1. 显式覆盖（环境变量或 launch 参数）——直接采用，文件缺失即失败；
  2. params YAML 里的绝对路径——存在则沿用站点资产；缺失即失败，绝不回退；
  3. 其余情况（未配置 / 仓库内相对路径）——使用发布树内置默认值。

任何失败都以 AssetPathError 抛出，由调用方转成非零退出码或 launch 失败，
不存在静默降级路径。
"""
import argparse
import os
import sys

try:  # PyYAML 在板端由 python3-yaml 提供；CI 的部署测试作业单独安装。
    import yaml
except ImportError:  # pragma: no cover - 仅在依赖缺失时触发
    yaml = None

try:  # run-nav.sh 用系统 python3 调用本模块，此时未 source ROS，launch 不可导入。
    from launch.substitution import Substitution
    from launch.substitutions import LaunchConfiguration
    from launch.utilities import perform_substitutions
except ImportError:  # pragma: no cover - 仅 launch 外调用时触发
    Substitution = None

_NAV2_DIR = os.path.dirname(os.path.abspath(__file__))
_MAP_DIR = os.path.join(os.path.dirname(_NAV2_DIR), 'config', 'maps', 'c50c-field-20261120')

# Asset name (also the launch argument) -> params key and release default.
# 资产名（也是 launch 参数名）对应 params 键和发布树内置文件。
_ASSETS = {
    'map_yaml': (
        'map_server.ros__parameters.yaml_filename',
        os.path.join(_MAP_DIR, 'c50c-field-20261120.yaml'),
    ),
    'keepout_yaml': (
        'filter_mask_server.ros__parameters.yaml_filename',
        os.path.join(_MAP_DIR, 'c50c-field-20261120_keepout.yaml'),
    ),
    'bt_to_pose_xml': (
        'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml',
        os.path.join(_NAV2_DIR, 'bt_navigate_to_pose_no_spin_backup.xml'),
    ),
    'bt_through_poses_xml': (
        'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml',
        os.path.join(_NAV2_DIR, 'bt_navigate_through_poses_no_spin_backup.xml'),
    ),
}


class AssetPathError(RuntimeError):
    """资产路径无法解析到已存在的文件。"""


def _read_param(params_file, dotted_key):
    """读取 params YAML 中的点号键，缺失时返回空串。"""
    if yaml is None:
        raise AssetPathError(
            '缺少 PyYAML，无法解析 Nav2 params 文件（板端请安装 python3-yaml）')
    try:
        with open(params_file, 'r', encoding='utf-8') as handle:
            data = yaml.safe_load(handle) or {}
    except OSError as exc:
        raise AssetPathError(f'无法读取 Nav2 params 文件：{params_file}（{exc}）') from exc
    except yaml.YAMLError as exc:
        raise AssetPathError(f'Nav2 params 文件不是合法 YAML：{params_file}（{exc}）') from exc

    node = data
    for part in dotted_key.split('.'):
        if not isinstance(node, dict) or part not in node:
            return ''
        node = node[part]
    return '' if node is None else str(node).strip()


def resolve_asset(name, explicit, params_file):
    """按三级优先级解析已命名的资产，返回已存在的路径。"""
    dotted_key, default_path = _ASSETS[name]
    explicit = (explicit or '').strip()
    if explicit:
        return _require(name, '显式覆盖（环境变量 / launch 参数）', _expand(explicit))

    configured = _read_param(params_file, dotted_key) if params_file else ''
    if configured:
        path = _expand(configured)
        # 只有绝对路径代表站点自有资产；仓库内相对路径表示“未配置”。
        if os.path.isabs(path):
            return _require(name, f'{params_file}:{dotted_key}', path)

    return _require(name, '发布树内置默认值', _expand(default_path))


def _expand(value):
    return os.path.expanduser(os.path.expandvars(value or ''))


def _require(name, source, path):
    if not path or not os.path.isfile(path):
        raise AssetPathError(f'导航资产缺失：{name} = {path or "<空>"}（来源：{source}）')
    return path


if Substitution is not None:

    class _AssetPathSubstitution(Substitution):
        """把三级优先级延迟到 launch 运行期执行。

        params_file 的取值只有在 launch 时才确定（可能来自命令行覆盖），
        因此不能在 import 阶段解析。
        """

        def __init__(self, name):
            super().__init__()
            self._name = name

        def describe(self):
            return f'<Nav2 asset: {self._name}>'

        def perform(self, context):
            explicit = perform_substitutions(
                context, [LaunchConfiguration(self._name)])
            params_file = perform_substitutions(
                context, [LaunchConfiguration('params_file')]).strip()
            return resolve_asset(self._name, explicit, params_file)

    def asset_rewrites(*names):
        """构造 RewrittenYaml 使用的延迟路径替换。"""
        return {_ASSETS[name][0]: _AssetPathSubstitution(name) for name in names}


def main(argv=None):
    """供 run-nav.sh 调用：打印解析出的路径，失败时非零退出。"""
    parser = argparse.ArgumentParser(
        description='按三级优先级解析一个 Nav2 资产路径（地图 / 禁行掩膜 / 行为树）。')
    parser.add_argument('--name', required=True, choices=_ASSETS, help='资产名称')
    parser.add_argument('--explicit', default='', help='显式覆盖值，空表示未覆盖')
    parser.add_argument('--params', required=True, help='要读取的 params YAML')
    args = parser.parse_args(argv)

    try:
        path = resolve_asset(args.name, args.explicit, args.params)
    except AssetPathError as exc:
        print(exc, file=sys.stderr)
        return 2
    print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())

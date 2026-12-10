"""Nav2 资产路径解析（地图 / 禁行掩膜 / 行为树）。

站点升级场景：旧版 wp5.env 不含 IIR_MAP_YAML、IIR_KEEPOUT_YAML、
IIR_BT_TO_POSE_XML、IIR_BT_THROUGH_POSES_XML，而站点 params 文件里写的是
板端绝对路径。若发布时无条件把这些字段改写成发布树内置资产，升级后的机器人
会静默丢掉站点地图和禁行区——禁行掩膜退化为“全部通行”属于安全降级，必须禁止。

五级优先级（deploy/run-nav.sh 与两个 launch 文件共用本模块，保证行为一致）：

  1. 显式覆盖（环境变量或 launch 参数）——直接采用，文件缺失即失败；
  2. 当前发布树 params YAML 里的绝对路径——存在则沿用站点资产；缺失即失败；
  3. 部署根 site-nav-assets.json 里固化的站点绝对路径——OTA 切换 current 前写入；
  4. previous 发布树 params YAML 里的绝对路径——首次带固化的升级仍需沿用；
  5. 其余情况（未配置 / 仓库内相对路径）——使用发布树内置默认值。

第 3、4 级解决 OTA 切换 current 后站点绝对路径只留在旧发布树里的问题：切换后
current 指向新发布树，其 params 记录的是仓库内相对路径，站点自己的绝对路径就
读不到了。HostUpdater 在切换前把站点路径固化到部署根，解析时先读固化记录，
再回退到 previous 发布树。两处都严格失败：记录里出现绝对路径即视为站点部署，
任何一个缺失（含全部缺失）都失败，绝不静默回退“全部通行”的默认掩膜。只有
随树 YAML 里根本没有绝对路径、也没有固化记录时，才走第 5 级内置默认资产。

任何失败都以 AssetPathError 抛出，由调用方转成非零退出码或 launch 失败，
不存在静默降级路径。
"""
import argparse
import json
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
_LOC_PARAMS = ('Master', 'ROS', 'config', 'localization_params.yaml')
_NAV_PARAMS = ('Master', 'ROS', 'nav2', 'nav2_params_20261120.yaml')
_MAP_DIR = os.path.join(os.path.dirname(_NAV2_DIR), 'config', 'maps', 'c50c-field-20261120')

# Asset names map to the params key, release default, and previous-tree params path.
# 资产名对应参数键、发布树默认文件和上一发布树的参数文件。
_ASSETS = {
    'map_yaml': (
        'map_server.ros__parameters.yaml_filename',
        os.path.join(_MAP_DIR, 'c50c-field-20261120.yaml'),
        _LOC_PARAMS,
    ),
    'keepout_yaml': (
        'filter_mask_server.ros__parameters.yaml_filename',
        os.path.join(_MAP_DIR, 'c50c-field-20261120_keepout.yaml'),
        _NAV_PARAMS,
    ),
    'bt_to_pose_xml': (
        'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml',
        os.path.join(_NAV2_DIR, 'bt_navigate_to_pose_no_spin_backup.xml'),
        _NAV_PARAMS,
    ),
    'bt_through_poses_xml': (
        'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml',
        os.path.join(_NAV2_DIR, 'bt_navigate_through_poses_no_spin_backup.xml'),
        _NAV_PARAMS,
    ),
}


class AssetPathError(RuntimeError):
    """资产路径无法解析到已存在的文件。"""


# 部署根 site-nav-assets.json：OTA 切换 current 前由 HostUpdater 固化。
SITE_RECORD_NAME = 'site-nav-assets.json'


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


def resolve_asset(name, explicit, params_file, base_dir=''):
    """按五级优先级解析单个资产路径，返回已存在的绝对路径。

    第 3、4 级需要部署根 base_dir（current / previous 所在目录）；为空时跳过，
    等价于只在本次发布树内解析。第 4 级只在 params 文件位于发布树内时启用：站点
    自己指定了树外 params 文件时，不该再用上一发布树的记录覆盖它。
    """
    dotted_key, default_path, _ = _ASSETS[name]
    explicit = (explicit or '').strip()
    if explicit:
        return _require(name, '显式覆盖（环境变量 / launch 参数）', _expand(explicit))

    configured = _read_param(params_file, dotted_key) if params_file else ''
    if configured:
        path = _expand(configured)
        # 只有绝对路径代表站点自有资产；仓库内相对路径表示“未配置”。
        if os.path.isabs(path):
            return _require(name, f'{params_file}:{dotted_key}', path)

    if base_dir:
        recorded = _read_site_record(base_dir)
        if recorded.get(name):
            return _require(name, os.path.join(base_dir, SITE_RECORD_NAME),
                            _expand(recorded[name]))

        if _in_release_tree(params_file, base_dir):
            inherited = _previous_site_assets(base_dir)
            # Any absolute path recorded in the previous tree marks a site
            # deployment: every one of them must exist. A single missing file
            # fails the launch instead of silently selecting the default mask.
            # previous 树里只要记录了绝对路径就说明是站点部署：全部必须存在，
            # 任一缺失（含全部缺失）即失败，绝不静默使用默认掩膜。
            if inherited:
                missing = [key for key in sorted(inherited) if not os.path.isfile(inherited[key])]
                if missing:
                    details = '、'.join(f'{key} = {inherited[key]}' for key in missing)
                    raise AssetPathError(
                        f'站点导航资产缺失：{details}'
                        f'（来源：{os.path.join(base_dir, "previous")}，上一发布树记录）')
                if inherited.get(name):
                    return inherited[name]

    return _require(name, '发布树内置默认值', _expand(default_path))


def _read_site_record(base_dir):
    """读取部署根固化的站点资产记录（OTA 切换 current 前写入），缺失时返回空字典。"""
    record_path = os.path.join(base_dir, SITE_RECORD_NAME)
    if not os.path.isfile(record_path):
        return {}
    try:
        with open(record_path, 'r', encoding='utf-8') as handle:
            data = json.load(handle) or {}
    except OSError as exc:
        raise AssetPathError(f'无法读取站点资产记录：{record_path}（{exc}）') from exc
    except ValueError as exc:
        raise AssetPathError(f'站点资产记录不是合法 JSON：{record_path}（{exc}）') from exc
    if not isinstance(data, dict):
        raise AssetPathError(f'站点资产记录应为 JSON 对象：{record_path}')
    return {str(key): str(value) for key, value in data.items() if value}


def _in_release_tree(params_file, base_dir):
    """params 文件是否位于部署根下的发布树内。"""
    if not params_file:
        return False
    root = os.path.realpath(base_dir)
    path = os.path.realpath(params_file)
    return path.startswith(root + os.sep) and 'Master' in path.split(os.sep)


def _previous_site_assets(base_dir):
    """读上一发布树 in-tree params 里记录的站点自有绝对路径。

    previous 软链由 OTA 切换 current 时维护，指向刚被替换掉的那棵发布树。首次带
    固化能力的升级靠它把站点资产接过来；四种资产成组读取，便于整体判定缺失。
    """
    tree = os.path.join(base_dir, 'previous')
    if not os.path.isdir(tree):
        return {}
    recorded = {}
    for name, (dotted_key, _, relative) in _ASSETS.items():
        params_file = os.path.join(tree, *relative)
        if not os.path.isfile(params_file):
            continue
        path = _expand(_read_param(params_file, dotted_key))
        if path and os.path.isabs(path):
            recorded[name] = path
    return recorded


def _expand(value):
    return os.path.expanduser(os.path.expandvars(value or ''))


def _require(name, source, path):
    if not path or not os.path.isfile(path):
        raise AssetPathError(f'导航资产缺失：{name} = {path or "<空>"}（来源：{source}）')
    return path


def infer_base_dir(*candidates):
    """Derive the deploy root from a path inside a release tree.
    从发布树内的路径反推部署根（未导出 IIR_BASE_DIR 时使用）。

    ``ros2 launch /opt/iir/current/Master/ROS/nav2/nav2_navigation.launch.py``
    runs without run-nav.sh, so IIR_BASE_DIR is unset and the frozen site record
    and the previous tree would be skipped. Both ``<root>/current/Master/...``
    and ``<root>/releases/<version>/Master/...`` name the deploy root. A
    candidate is only accepted when the derived directory really carries a
    deploy-root marker, so a plain checkout never turns into a bogus base_dir.
    直接 ``ros2 launch /opt/iir/current/Master/...`` 时不经过 run-nav.sh，
    IIR_BASE_DIR 为空，会跳过固化记录与 previous。``<root>/current/Master/...``
    与 ``<root>/releases/<ver>/Master/...`` 两种布局都能推出部署根；只有推出
    的目录确实带部署根标志（site-nav-assets.json / previous / releases）时才
    采用，避免把仓库源码树误判为部署根。
    """
    for candidate in candidates:
        if not candidate:
            continue
        # 不解析软链：current 本身就是软链，realpath 会把层级抹掉。
        raw = os.path.abspath(os.path.expanduser(os.path.expandvars(str(candidate))))
        parts = raw.split(os.sep)
        for index in range(1, len(parts)):
            if parts[index] != 'Master':
                continue
            base = ''
            if parts[index - 1] == 'current':
                base = os.sep.join(parts[:index - 1]) or os.sep
            elif index >= 2 and parts[index - 2] == 'releases':
                base = os.sep.join(parts[:index - 2]) or os.sep
            if not base:
                continue
            if (os.path.isfile(os.path.join(base, SITE_RECORD_NAME))
                    or os.path.isdir(os.path.join(base, 'previous'))
                    or os.path.isdir(os.path.join(base, 'releases'))):
                return base
    return ''

if Substitution is not None:

    class _AssetPathSubstitution(Substitution):
        """把五级优先级延迟到 launch 运行期执行。

        params_file 的取值只有在 launch 时才确定（可能来自命令行覆盖），
        因此不能在 import 阶段解析。第 3、4 级需要的部署根取 run-nav.sh 导出的
        IIR_BASE_DIR；未导出时（直接 ros2 launch）用 infer_base_dir 从发布树
        路径反推，保证固化记录与 previous 仍然生效。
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
            base_dir = os.environ.get('IIR_BASE_DIR', '').strip()
            if not base_dir:
                base_dir = infer_base_dir(params_file, _ASSETS[self._name][1])
            return resolve_asset(self._name, explicit, params_file, base_dir)

    def asset_rewrites(*names):
        """构造 RewrittenYaml 使用的延迟路径替换。"""
        return {_ASSETS[name][0]: _AssetPathSubstitution(name) for name in names}


def main(argv=None):
    """供 run-nav.sh 调用：打印解析出的路径，失败时非零退出。"""
    parser = argparse.ArgumentParser(
        description='按五级优先级解析一个 Nav2 资产路径（地图 / 禁行掩膜 / 行为树）。')
    parser.add_argument('--name', required=True, choices=_ASSETS, help='资产名称')
    parser.add_argument('--explicit', default='', help='显式覆盖值，空表示未覆盖')
    parser.add_argument('--params', required=True, help='要读取的 params YAML')
    parser.add_argument('--base-dir', default='',
                        help='部署根（含 current / previous / site-nav-assets.json）')
    args = parser.parse_args(argv)

    try:
        base_dir = args.base_dir or infer_base_dir(args.params, _ASSETS[args.name][1])
        path = resolve_asset(args.name, args.explicit, args.params, base_dir)
    except AssetPathError as exc:
        print(exc, file=sys.stderr)
        return 2
    print(path)
    return 0


if __name__ == '__main__':
    sys.exit(main())

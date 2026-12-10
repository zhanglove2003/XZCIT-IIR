"""Nav2 资产（地图 / 禁行掩膜 / 行为树）五级优先级解析的回归测试。

覆盖站点升级场景：旧 wp5.env 没有 IIR_MAP_YAML / IIR_KEEPOUT_YAML /
IIR_BT_TO_POSE_XML / IIR_BT_THROUGH_POSES_XML，站点 params 里记录的是板端绝对
路径。发布升级后必须继续沿用站点自有资产；站点资产缺失时必须失败，绝不能静默
退回“全部通行”的默认掩膜。
"""
import json
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from importlib.util import module_from_spec, spec_from_file_location
from pathlib import Path
from types import ModuleType
from unittest.mock import patch

import yaml

DEPLOY = Path(__file__).resolve().parents[1]
ROOT = DEPLOY.parent
MAPS = ROOT / 'Master/ROS/config/maps/c50c-field-20261120'
NAV2 = ROOT / 'Master/ROS/nav2'
DEFAULT_MAP = MAPS / 'c50c-field-20261120.yaml'
DEFAULT_KEEPOUT = MAPS / 'c50c-field-20261120_keepout.yaml'
DEFAULT_BT_TO_POSE = NAV2 / 'bt_navigate_to_pose_no_spin_backup.xml'
DEFAULT_BT_THROUGH_POSES = NAV2 / 'bt_navigate_through_poses_no_spin_backup.xml'

ASSETS = {
    'localization': {
        'map_yaml': ('map_server.ros__parameters.yaml_filename', DEFAULT_MAP, 'map'),
    },
    'navigation': {
        'keepout_yaml': ('filter_mask_server.ros__parameters.yaml_filename',
                         DEFAULT_KEEPOUT, 'keepout'),
        'bt_to_pose_xml': ('bt_navigator.ros__parameters.default_nav_to_pose_bt_xml',
                           DEFAULT_BT_TO_POSE, 'bt_to_pose'),
        'bt_through_poses_xml': ('bt_navigator.ros__parameters.default_nav_through_poses_bt_xml',
                                 DEFAULT_BT_THROUGH_POSES, 'bt_through'),
    },
}

PARAMS = {
    'localization': ROOT / 'Master/ROS/config/localization_params.yaml',
    'navigation': NAV2 / 'nav2_params_20261120.yaml',
}


def _clean_env():
    """去掉本机可能存在的 IIR_* 覆盖，保证测试从“旧站点配置”起步。"""
    return {key: value for key, value in os.environ.items() if not key.startswith('IIR_')}


def _copy_asset(source, target_dir, name):
    """复制资产，并使地图 YAML 指向一同复制的 PGM。"""
    target = target_dir / name
    if source.suffix == '.yaml':
        info = yaml.safe_load(source.read_text(encoding='utf-8'))
        image = source.parent / info['image']
        target_image = target.with_suffix('.pgm')
        target_image.write_bytes(image.read_bytes())
        info['image'] = target_image.name
        target.write_text(yaml.safe_dump(info), encoding='utf-8')
    else:
        target.write_bytes(source.read_bytes())
    return target


def _write_site_params(base, keepout_missing=False):
    """生成站点 params：字段是板端绝对路径，模拟升级前的既有部署。"""
    base.mkdir(parents=True, exist_ok=True)
    site_map = _copy_asset(DEFAULT_MAP, base, 'site_map.yaml')
    site_keepout = _copy_asset(DEFAULT_KEEPOUT, base, 'site_keepout.yaml')
    site_bt_to_pose = _copy_asset(DEFAULT_BT_TO_POSE, base, 'site_bt_pose.xml')
    site_bt_through = _copy_asset(DEFAULT_BT_THROUGH_POSES, base, 'site_bt_through.xml')
    if keepout_missing:
        site_keepout.unlink()
        (base / 'site_keepout.pgm').unlink(missing_ok=True)

    site = {
        'map': site_map,
        'keepout': site_keepout,
        'bt_to_pose': site_bt_to_pose,
        'bt_through': site_bt_through,
    }
    for role, params_name in [('localization', 'loc_params'), ('navigation', 'nav2_params')]:
        params_file = base / f'site_{role}_params.yaml'
        params = yaml.safe_load(PARAMS[role].read_text(encoding='utf-8'))
        for key, _, asset in ASSETS[role].values():
            node, namespace, field = key.split('.')
            params[node][namespace][field] = str(site[asset])
        params_file.write_text(yaml.safe_dump(params), encoding='utf-8')
        site[params_name] = params_file
    return site


def _generate_launch(role):
    """Load the release launch file without starting ROS processes."""
    class LaunchConfiguration:
        def __init__(self, name):
            self.name = name

        def perform(self, context):
            return context[self.name]

    class Substitution:
        pass

    class RewrittenYaml:
        def __init__(self, *, source_file, param_rewrites, convert_types):
            self.source_file = source_file
            self.param_rewrites = param_rewrites
            self.convert_types = convert_types

    def perform_substitutions(context, substitutions):
        return ''.join(value.perform(context) for value in substitutions)

    ros_api = {
        'launch': {'LaunchDescription': list},
        'launch.actions': {
            'DeclareLaunchArgument': lambda name, *, default_value, **_: ('arg', name, default_value),
            'ExecuteProcess': lambda **kwargs: ('process', kwargs),
            'GroupAction': lambda *, actions: ('group', actions),
            'SetEnvironmentVariable': lambda *args: ('env', args),
        },
        'launch.conditions': {'IfCondition': lambda condition: condition},
        'launch.substitution': {'Substitution': Substitution},
        'launch.substitutions': {'LaunchConfiguration': LaunchConfiguration},
        'launch.utilities': {'perform_substitutions': perform_substitutions},
        'launch_ros.actions': {'Node': lambda **kwargs: kwargs},
        'nav2_common.launch': {'RewrittenYaml': RewrittenYaml},
    }
    modules = {}
    for name, attributes in ros_api.items():
        modules[name] = ModuleType(name)
        vars(modules[name]).update(attributes)

    with patch.dict(sys.modules, modules):
        path = NAV2 / f'nav2_{role}.launch.py'
        spec = spec_from_file_location(f'iir_test_nav2_{role}', path)
        module = module_from_spec(spec)
        spec.loader.exec_module(module)
        actions = module.generate_launch_description()

    defaults = {action[1]: action[2] for action in actions if action[0] == 'arg'}
    nodes = next(action[1] for action in actions if action[0] == 'group')
    # Inspect parameters delivered to the node that consumes each asset.
    return defaults, {
        node['name']: config for node in nodes for config in node.get('parameters', ())
        if isinstance(config, RewrittenYaml)
    }


def _make_release_tree(tree):
    """造一棵最小发布树：仓库默认 params、资产解析脚本与必需的 EKF 配置。"""
    (tree / 'Master/ROS/config').mkdir(parents=True, exist_ok=True)
    (tree / 'Master/ROS/nav2').mkdir(parents=True, exist_ok=True)
    (tree / 'deploy').mkdir(parents=True, exist_ok=True)
    (tree / 'Master/ROS/config/ekf.yaml').write_text(
        'ekf_filter_node:\n  ros__parameters: {}\n', encoding='utf-8')
    (tree / 'Master/ROS/config/localization_params.yaml').write_text(
        (ROOT / 'Master/ROS/config/localization_params.yaml').read_text(encoding='utf-8'),
        encoding='utf-8')
    (tree / 'Master/ROS/nav2/nav2_params_20261120.yaml').write_text(
        (NAV2 / 'nav2_params_20261120.yaml').read_text(encoding='utf-8'),
        encoding='utf-8')
    shutil.copy2(NAV2 / 'nav2_asset_paths.py',
                 tree / 'Master/ROS/nav2/nav2_asset_paths.py')
    return tree


def _make_upgraded_root(base, keepout_missing=False):
    """造出升级后的部署根：current 是新发布树，previous 是带站点绝对路径的旧树。"""
    old = _make_release_tree(base / 'releases/v1')
    new = _make_release_tree(base / 'releases/v2')
    site = _write_site_params(base / 'site-assets', keepout_missing=keepout_missing)
    (old / 'Master/ROS/config/localization_params.yaml').write_text(
        site['loc_params'].read_text(encoding='utf-8'), encoding='utf-8')
    (old / 'Master/ROS/nav2/nav2_params_20261120.yaml').write_text(
        site['nav2_params'].read_text(encoding='utf-8'), encoding='utf-8')
    (base / 'current').symlink_to(Path('releases/v2'))
    (base / 'previous').symlink_to(Path('releases/v1'))
    return site, str(base / 'current/deploy')


def _run_nav(base, deploy_dir=None):
    """跑 run-nav.sh：fake ros2 只记录 launch 参数，不真正启动 Nav2。"""
    log_file = base / 'ros2_calls.log'
    fake_ros2 = base / 'ros2'
    fake_ros2.write_text(
        '#!/usr/bin/env bash\n'
        f'printf "%s\\n" "$*" >> "{log_file}"\n'
        'sleep 0.2\n', encoding='utf-8', newline='\n')
    fake_ros2.chmod(0o755)
    ros_setup = base / 'ros_setup.sh'
    ros_setup.write_text('export IIR_FAKE_ROS=1\n')
    ws_setup = base / 'ws_setup.sh'
    ws_setup.write_text('export IIR_FAKE_WS=1\n')
    env = _clean_env() | {
        'HOME': str(base),
        'PATH': os.pathsep.join((str(base), os.environ['PATH'])),
        'IIR_DEPLOY_DIR': str(deploy_dir or DEPLOY),
        'IIR_ROS_SETUP': str(ros_setup),
        'IIR_ROS_WS_SETUP': str(ws_setup),
    }
    return env, log_file


def _calls(log_file):
    if not log_file.is_file():
        return ''
    return log_file.read_text(encoding='utf-8')


def _start_nav(env):
    return subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                          capture_output=True, encoding='utf-8', timeout=10)


class Nav2LaunchAssetsTest(unittest.TestCase):
    def test_launch_rewrites_assets_from_runtime_params_and_explicit_arguments(self):
        with tempfile.TemporaryDirectory() as directory:
            site = _write_site_params(Path(directory))
            for asset in ('map', 'keepout'):
                map_yaml = site[asset]
                image = yaml.safe_load(map_yaml.read_text(encoding='utf-8'))['image']
                self.assertEqual(map_yaml.parent / image, map_yaml.with_suffix('.pgm'))
                self.assertTrue((map_yaml.parent / image).is_file())
            for role, assets in ASSETS.items():
                defaults, node_configs = _generate_launch(role)
                params_name = 'loc_params' if role == 'localization' else 'nav2_params'
                params_path = str(site[params_name])
                for argument, (key, bundled, site_asset) in assets.items():
                    with self.subTest(role=role, argument=argument):
                        self.assertEqual(defaults[argument], '')
                        self.assertEqual(Path(defaults['params_file']), PARAMS[role])
                        context = defaults | {'params_file': params_path}
                        config = node_configs[key.split('.')[0]]
                        self.assertEqual(config.source_file.perform(context), params_path)
                        self.assertTrue(config.convert_types)
                        rewrite = config.param_rewrites[key]
                        self.assertEqual(Path(rewrite.perform(defaults)), bundled)
                        self.assertEqual(Path(rewrite.perform(context)), site[site_asset])
                        self.assertEqual(Path(rewrite.perform(context | {argument: str(bundled)})), bundled)
                        missing = site[site_asset].with_suffix('.missing')
                        with self.assertRaisesRegex(RuntimeError, '显式覆盖'):
                            rewrite.perform(context | {argument: str(missing)})
                        site[site_asset].unlink()
                        with self.assertRaisesRegex(RuntimeError, '导航资产缺失'):
                            rewrite.perform(context)
                if role == 'navigation':
                    speed = node_configs['controller_server'].param_rewrites['desired_linear_vel']
                    self.assertEqual(speed.perform(defaults | {'max_speed': '0.11'}), '0.11')

    def test_cli_resolves_bundled_assets_by_name(self):
        for role, assets in ASSETS.items():
            for argument, (_, bundled, _) in assets.items():
                with self.subTest(asset=argument):
                    res = subprocess.run(
                        [sys.executable, str(NAV2 / 'nav2_asset_paths.py'),
                         '--name', argument, '--params', str(PARAMS[role])],
                        capture_output=True, text=True, timeout=10)
                    self.assertEqual(res.returncode, 0, res.stderr)
                    self.assertEqual(Path(res.stdout.strip()), bundled)


class Nav2AssetPriorityTest(unittest.TestCase):
    """run-nav.sh 的五级优先级必须与 launch 文件一致。"""

    def test_upgraded_site_keeps_its_absolute_map_mask_and_behaviour_trees(self):
        """旧 wp5.env 无新变量时，站点 params 的绝对路径必须被沿用。
        不变量：绝对路径 = 站点自有资产，升级不得改写。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site = _write_site_params(base)
            env, log_file = _run_nav(base)
            env |= {
                'IIR_LOC_PARAMS': str(site['loc_params']),
                'IIR_NAV2_PARAMS': str(site['nav2_params']),
            }
            res = _start_nav(env)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={site["map"]}', calls, '站点地图被改写')
            self.assertIn(f'keepout_yaml:={site["keepout"]}', calls, '站点掩膜被改写')
            self.assertIn(f'bt_to_pose_xml:={site["bt_to_pose"]}', calls, '站点行为树被改写')
            self.assertIn(f'bt_through_poses_xml:={site["bt_through"]}', calls,
                          '站点行为树被改写')

    def test_missing_site_mask_fails_instead_of_using_the_default_mask(self):
        """站点掩膜缺失且未覆盖时必须失败，绝不回退到全通行默认掩膜。"""
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site = _write_site_params(base, keepout_missing=True)
            env, log_file = _run_nav(base)
            env |= {
                'IIR_LOC_PARAMS': str(site['loc_params']),
                'IIR_NAV2_PARAMS': str(site['nav2_params']),
            }
            res = _start_nav(env)
            self.assertNotEqual(res.returncode, 0, '站点掩膜缺失时 run-nav.sh 未失败')
            self.assertIn('site_keepout.yaml', res.stderr)
            self.assertFalse(_calls(log_file), '掩膜缺失时仍启动了 ROS 进程')

    def test_missing_explicit_mask_fails_before_ros_even_if_site_mask_exists(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site = _write_site_params(base)
            env, log_file = _run_nav(base)
            missing_mask = base / 'explicit_missing_keepout.yaml'
            self.assertTrue(site['keepout'].is_file())
            env |= {
                'IIR_LOC_PARAMS': str(site['loc_params']),
                'IIR_NAV2_PARAMS': str(site['nav2_params']),
                'IIR_KEEPOUT_YAML': str(missing_mask),
            }
            res = _start_nav(env)
            self.assertNotEqual(res.returncode, 0)
            self.assertIn(missing_mask.name, res.stderr)
            self.assertIn('显式覆盖', res.stderr)
            self.assertFalse(log_file.exists(), '显式掩膜缺失时仍执行了 ROS 命令')

    def test_repo_defaults_resolve_to_release_tree_assets_on_a_fresh_install(self):
        """全新安装（无任何覆盖）落到发布树内置的 20261120 资产。"""
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            env, log_file = _run_nav(base)
            res = _start_nav(env)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={DEFAULT_MAP}', calls)
            self.assertIn(f'keepout_yaml:={DEFAULT_KEEPOUT}', calls)
            self.assertIn(f'bt_to_pose_xml:={DEFAULT_BT_TO_POSE}', calls)
            self.assertIn(f'bt_through_poses_xml:={DEFAULT_BT_THROUGH_POSES}', calls)

    def test_explicit_env_override_beats_the_site_absolute_paths(self):
        """显式 IIR_* 覆盖优先于站点 params 里的绝对路径。"""
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site = _write_site_params(base)
            env, log_file = _run_nav(base)
            env |= {
                'IIR_LOC_PARAMS': str(site['loc_params']),
                'IIR_NAV2_PARAMS': str(site['nav2_params']),
                'IIR_MAP_YAML': str(DEFAULT_MAP),
                'IIR_KEEPOUT_YAML': str(DEFAULT_KEEPOUT),
                'IIR_BT_TO_POSE_XML': str(DEFAULT_BT_TO_POSE),
                'IIR_BT_THROUGH_POSES_XML': str(DEFAULT_BT_THROUGH_POSES),
            }
            res = _start_nav(env)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={DEFAULT_MAP}', calls)
            self.assertIn(f'keepout_yaml:={DEFAULT_KEEPOUT}', calls)
            self.assertIn(f'bt_to_pose_xml:={DEFAULT_BT_TO_POSE}', calls)
            self.assertIn(f'bt_through_poses_xml:={DEFAULT_BT_THROUGH_POSES}', calls)

    def test_explicit_overrides_leave_other_assets_on_the_site_paths(self):
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site = _write_site_params(base)
            env, log_file = _run_nav(base)
            env |= {
                'IIR_LOC_PARAMS': str(site['loc_params']),
                'IIR_NAV2_PARAMS': str(site['nav2_params']),
                'IIR_KEEPOUT_YAML': str(DEFAULT_KEEPOUT),
                'IIR_BT_THROUGH_POSES_XML': str(DEFAULT_BT_THROUGH_POSES),
            }
            res = _start_nav(env)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={site["map"]}', calls)
            self.assertIn(f'keepout_yaml:={DEFAULT_KEEPOUT}', calls)
            self.assertIn(f'bt_to_pose_xml:={site["bt_to_pose"]}', calls)
            self.assertIn(f'bt_through_poses_xml:={DEFAULT_BT_THROUGH_POSES}', calls)


    def test_upgraded_site_keeps_assets_recorded_in_the_previous_release_tree(self):
        """OTA 切换 current 后，旧发布树里记录的站点绝对路径仍必须沿用。

        旧 wp5.env 没有 IIR_* 变量，新树 params 只有仓库内相对路径，站点路径只剩
        在 previous 发布树里；解析器第 4 级必须把它找回来。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site, deploy_dir = _make_upgraded_root(base)
            env, log_file = _run_nav(base, deploy_dir)
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={site["map"]}', calls,
                          '升级后丢掉了旧发布树里的站点地图')
            self.assertIn(f'keepout_yaml:={site["keepout"]}', calls,
                          '升级后丢掉了旧发布树里的站点掩膜')
            self.assertIn(f'bt_to_pose_xml:={site["bt_to_pose"]}', calls)
            self.assertIn(f'bt_through_poses_xml:={site["bt_through"]}', calls)

    def test_upgraded_site_with_a_missing_mask_never_starts_navigation(self):
        """旧发布树记录了站点掩膜但文件已丢失时必须失败，不得降级为默认掩膜。"""
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            _make_upgraded_root(base, keepout_missing=True)
            env, log_file = _run_nav(base, str(base / 'current/deploy'))
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertNotEqual(res.returncode, 0, '旧树掩膜缺失时 run-nav.sh 未失败')
            self.assertIn('site_keepout.yaml', res.stderr)
            self.assertNotIn('nav2_navigation.launch.py', _calls(log_file),
                             '掩膜缺失时仍启动了导航栈（已降级为默认掩膜）')

    def test_upgraded_board_whose_site_assets_all_vanished_never_starts(self):
        """现场资产全部丢失是部署损坏，不是出厂机器，必须拒绝启动。

        回退默认掩膜会让机器人静默失去禁行区，因此“四个绝对路径全都不存在”
        同样 fail-closed。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site, _ = _make_upgraded_root(base)
            shutil.rmtree(base / 'site-assets')
            env, log_file = _run_nav(base, str(base / 'current/deploy'))
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertNotEqual(res.returncode, 0, '现场资产全缺失时 run-nav.sh 未失败')
            self.assertIn('site_keepout.yaml', res.stderr)
            self.assertNotIn('nav2_navigation.launch.py', _calls(log_file),
                             '现场资产全缺失时仍启动了导航栈（已降级为默认掩膜）')

    def test_direct_launch_without_base_dir_env_still_reads_the_site_record(self):
        """未设 IIR_BASE_DIR 的直接 ros2 launch 也要读到部署根，不能跳级。

        ros2 launch /opt/iir/current/Master/ROS/nav2/nav2_navigation.launch.py 不经过
        run-nav.sh，部署根必须从发布树路径反推；否则第 3、4 级整段被跳过，导航会
        选中默认掩膜。
        """
        _, nodes = _generate_launch('navigation')
        key, _, _ = ASSETS['navigation']['keepout_yaml']
        substitution = nodes['filter_mask_server'].param_rewrites[key]
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site, _ = _make_upgraded_root(base)
            params = base / 'current/Master/ROS/nav2/nav2_params_20261120.yaml'
            values = {'keepout_yaml': '', 'params_file': str(params)}
            saved = os.environ.pop('IIR_BASE_DIR', None)
            try:
                # 没有固化记录时，从 previous 发布树继承现场掩膜。
                self.assertEqual(str(site['keepout']), substitution.perform(values))
                # 有固化记录时，记录优先于 previous。
                record = base / 'site-nav-assets.json'
                record.write_text(json.dumps({'keepout_yaml': str(site['bt_to_pose'])}),
                                  encoding='utf-8')
                self.assertEqual(str(site['bt_to_pose']), substitution.perform(values))
                # releases/<ver>/Master/... 这种已解析布局也要推出同一个部署根。
                values['params_file'] = str(
                    base / 'releases/v2/Master/ROS/nav2/nav2_params_20261120.yaml')
                self.assertEqual(str(site['bt_to_pose']), substitution.perform(values))
            finally:
                if saved is not None:
                    os.environ['IIR_BASE_DIR'] = saved

    def test_infer_base_dir_ignores_a_plain_checkout(self):
        """仓库源码树（没有 current/releases 层级）不能被当成部署根。"""
        spec = spec_from_file_location('nav2_asset_paths_checkout', NAV2 / 'nav2_asset_paths.py')
        module = module_from_spec(spec)
        spec.loader.exec_module(module)
        self.assertEqual('', module.infer_base_dir(
            str(ROOT / 'Master/ROS/nav2/nav2_params_20261120.yaml')))
        self.assertEqual('', module.infer_base_dir(''))
        self.assertEqual('', module.infer_base_dir(None))

    def test_frozen_site_record_beats_a_previous_tree_with_relative_paths(self):
        """第二次升级时 previous 树只有相对路径，固化的站点记录必须继续生效。"""
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site, deploy_dir = _make_upgraded_root(base)
            # 模拟第二次 OTA 之后：previous 换成只含相对路径的新树。
            shutil.rmtree(base / 'releases/v1')
            (base / 'releases/v1').mkdir()
            _make_release_tree(base / 'releases/v1')
            (base / 'site-nav-assets.json').write_text(json.dumps({
                'map_yaml': str(site['map']),
                'keepout_yaml': str(site['keepout']),
                'bt_to_pose_xml': str(site['bt_to_pose']),
                'bt_through_poses_xml': str(site['bt_through']),
            }), encoding='utf-8')
            env, log_file = _run_nav(base, deploy_dir)
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={site["map"]}', calls, '固化的站点地图未生效')
            self.assertIn(f'keepout_yaml:={site["keepout"]}', calls, '固化的站点掩膜未生效')


if __name__ == '__main__':
    unittest.main()

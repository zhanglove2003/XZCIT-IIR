"""Nav2 资产（地图 / 禁行掩膜 / 行为树）五级优先级解析的回归测试。

覆盖站点升级场景：旧 wp5.env 没有 IIR_MAP_YAML / IIR_KEEPOUT_YAML /
IIR_BT_TO_POSE_XML / IIR_BT_THROUGH_POSES_XML，站点 params 里记录的是板端绝对
路径。发布升级后必须继续沿用站点自有资产；站点资产缺失时必须失败，绝不能静默
退回“全部通行”的默认掩膜。
"""
import importlib.util
import json
import os
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from pathlib import Path

DEPLOY = Path(__file__).resolve().parents[1]
ROOT = DEPLOY.parent
MAPS = ROOT / 'Master/ROS/config/maps/c50c-field-20261120'
NAV2 = ROOT / 'Master/ROS/nav2'
DEFAULT_MAP = MAPS / 'c50c-field-20261120.yaml'
DEFAULT_KEEPOUT = MAPS / 'c50c-field-20261120_keepout.yaml'
DEFAULT_BT_TO_POSE = NAV2 / 'bt_navigate_to_pose_no_spin_backup.xml'
DEFAULT_BT_THROUGH_POSES = NAV2 / 'bt_navigate_through_poses_no_spin_backup.xml'

OVERLAY_ENV = ('IIR_MAP_YAML', 'IIR_KEEPOUT_YAML',
               'IIR_BT_TO_POSE_XML', 'IIR_BT_THROUGH_POSES_XML')


def _clean_env():
    """去掉本机可能存在的 IIR_* 覆盖，保证测试从“旧站点配置”起步。"""
    return {key: value for key, value in os.environ.items() if key not in OVERLAY_ENV}


def _copy_asset(source, target_dir, name):
    """复制资产并保证同名 PGM 就位（map_server 需要旁边的图像文件）。"""
    target = target_dir / name
    target.write_bytes(source.read_bytes())
    image = source.with_suffix('.pgm')
    if image.is_file():
        (target_dir / (target.stem + '.pgm')).write_bytes(image.read_bytes())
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

    loc_params = base / 'site_localization_params.yaml'
    loc_params.write_text(
        (ROOT / 'Master/ROS/config/localization_params.yaml').read_text(encoding='utf-8')
        .replace('"Master/ROS/config/maps/c50c-field-20261120/'
                 'c50c-field-20261120.yaml"', f'"{site_map}"'),
        encoding='utf-8')
    nav2_params = base / 'site_nav2_params.yaml'
    nav2_params.write_text(
        (NAV2 / 'nav2_params_20261120.yaml').read_text(encoding='utf-8')
        .replace('"Master/ROS/config/maps/c50c-field-20261120/'
                 'c50c-field-20261120_keepout.yaml"', f'"{site_keepout}"')
        .replace('"Master/ROS/nav2/bt_navigate_to_pose_no_spin_backup.xml"',
                 f'"{site_bt_to_pose}"')
        .replace('"Master/ROS/nav2/bt_navigate_through_poses_no_spin_backup.xml"',
                 f'"{site_bt_through}"'),
        encoding='utf-8')
    return {
        'loc_params': loc_params,
        'nav2_params': nav2_params,
        'map': site_map,
        'keepout': site_keepout,
        'bt_to_pose': site_bt_to_pose,
        'bt_through': site_bt_through,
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
        'sleep 0.05\n')
    fake_ros2.chmod(0o755)
    ros_setup = base / 'ros_setup.sh'
    ros_setup.write_text('export IIR_FAKE_ROS=1\n')
    ws_setup = base / 'ws_setup.sh'
    ws_setup.write_text('export IIR_FAKE_WS=1\n')
    env = _clean_env() | {
        'PATH': str(base) + ':' + os.environ['PATH'],
        'IIR_DEPLOY_DIR': str(deploy_dir or DEPLOY),
        'IIR_ROS_SETUP': str(ros_setup),
        'IIR_ROS_WS_SETUP': str(ws_setup),
    }
    return env, log_file


def _calls(log_file):
    if not log_file.is_file():
        return ''
    return log_file.read_text(encoding='utf-8')


def _load_asset_module():
    """导入 nav2_asset_paths，并用最小替身顶掉 launch 的三个符号。

    部署测试环境（本机与 CI）都没有 ROS，AssetPathSubstitution 只在能 import
    launch 时才定义。替身让它能在纯 Python 环境下被直接驱动，从而回归“直接
    ros2 launch、未设 IIR_BASE_DIR”时的解析路径。
    """
    launch = types.ModuleType('launch')
    launch.__path__ = []
    substitution = types.ModuleType('launch.substitution')

    class Substitution:
        pass

    class LaunchConfiguration:
        def __init__(self, name):
            self.name = name

    substitution.Substitution = Substitution
    substitutions = types.ModuleType('launch.substitutions')
    substitutions.LaunchConfiguration = LaunchConfiguration
    utilities = types.ModuleType('launch.utilities')
    utilities.perform_substitutions = lambda context, configurations: ''
    stubs = {'launch': launch, 'launch.substitution': substitution,
             'launch.substitutions': substitutions, 'launch.utilities': utilities}
    saved = {name: sys.modules.get(name) for name in stubs}
    sys.modules.update(stubs)
    try:
        spec = importlib.util.spec_from_file_location(
            'nav2_asset_paths_launch', NAV2 / 'nav2_asset_paths.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
    finally:
        for name, previous in saved.items():
            if previous is None:
                sys.modules.pop(name, None)
            else:
                sys.modules[name] = previous
    return module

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
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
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
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertNotEqual(res.returncode, 0, '站点掩膜缺失时 run-nav.sh 未失败')
            self.assertIn('site_keepout.yaml', res.stderr)
            self.assertNotIn('nav2_navigation.launch.py', _calls(log_file),
                             '掩膜缺失时仍启动了导航栈（已降级为默认掩膜）')

    def test_repo_defaults_resolve_to_release_tree_assets_on_a_fresh_install(self):
        """全新安装（无任何覆盖）落到发布树内置的 20261120 资产。"""
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            env, log_file = _run_nav(base)
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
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
            }
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = _calls(log_file)
            self.assertIn(f'map_yaml:={DEFAULT_MAP}', calls)
            self.assertIn(f'keepout_yaml:={DEFAULT_KEEPOUT}', calls)
            self.assertIn(f'bt_to_pose_xml:={site["bt_to_pose"]}', calls,
                          '未覆盖的行为树仍应沿用站点路径')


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
        module = _load_asset_module()
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            site, _ = _make_upgraded_root(base)
            params = base / 'current/Master/ROS/nav2/nav2_params_20261120.yaml'
            substitution = module.AssetPathSubstitution(
                name='keepout_yaml',
                argument='keepout_yaml',
                params_argument='params_file',
                dotted_key='filter_mask_server.ros__parameters.yaml_filename',
                default_path=str(base / 'current/Master/ROS/nav2/default_keepout.yaml'))
            values = {'keepout_yaml': '', 'params_file': str(params)}
            module.perform_substitutions = (
                lambda context, configurations: values[configurations[0].name])
            saved = os.environ.pop('IIR_BASE_DIR', None)
            try:
                # 没有固化记录时，从 previous 发布树继承现场掩膜。
                self.assertEqual(str(site['keepout']), substitution.perform(None))
                # 有固化记录时，记录优先于 previous。
                record = base / 'site-nav-assets.json'
                record.write_text(json.dumps({'keepout_yaml': str(site['bt_to_pose'])}),
                                  encoding='utf-8')
                self.assertEqual(str(site['bt_to_pose']), substitution.perform(None))
                # releases/<ver>/Master/... 这种已解析布局也要推出同一个部署根。
                values['params_file'] = str(
                    base / 'releases/v2/Master/ROS/nav2/nav2_params_20261120.yaml')
                self.assertEqual(str(site['bt_to_pose']), substitution.perform(None))
            finally:
                if saved is not None:
                    os.environ['IIR_BASE_DIR'] = saved

    def test_infer_base_dir_ignores_a_plain_checkout(self):
        """仓库源码树（没有 current/releases 层级）不能被当成部署根。"""
        module = _load_asset_module()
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

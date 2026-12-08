import json
import os
import re
from pathlib import Path
import subprocess
import tempfile
import unittest

DEPLOY = Path(__file__).resolve().parents[1]


class DeploymentTest(unittest.TestCase):
    def test_camera_stream_allows_anonymous_read_only(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'media.json'
            env = os.environ | {'IIR_MEDIA_AUTH_SECRET': 'test-token',
                                'IIR_CAMERA_UPSTREAM': '',
                                'IIR_MEDIAMTX_CONFIG': str(target)}
            subprocess.run(['python3', str(DEPLOY / 'mediamtx/render.py')], env=env, check=True)
            config = json.loads(target.read_text())
            self.assertEqual(config['rtspAddress'], ':8554')
            public = [user for user in config['authInternalUsers']
                      if user['user'] == 'any' and not user.get('ips')]
            self.assertEqual(len(public), 1)
            self.assertEqual(public[0]['permissions'], [{'action': 'read', 'path': 'camera'}])

    def test_mediamtx_publish_mode_exposes_camera_path(self):
        """Empty upstream means publish mode: the camera path waits for the bridge.
        空上游即发布模式：camera 路径等待内置桥推流。
        """
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'media.json'
            env = os.environ | {'IIR_MEDIA_AUTH_SECRET': 'test-token',
                                'IIR_CAMERA_UPSTREAM': '',
                                'IIR_MEDIAMTX_CONFIG': str(target)}
            subprocess.run(['python3', str(DEPLOY / 'mediamtx/render.py')], env=env, check=True)
            config = json.loads(target.read_text())
            self.assertEqual(set(config['paths']),
                             {'robot_mic', 'platform_voice', 'camera'})
            self.assertEqual(config['paths']['camera'], {})
            # The bridge publishes anonymously over loopback (no secret in a
            # process command line); the any user carries the publish right.
            # 桥经环回匿名发布（密钥不进进程命令行）；发布权由 any 用户承载。
            any_user = config['authInternalUsers'][1]
            self.assertIn({'action': 'publish', 'path': 'camera'}, any_user['permissions'])
            # The authenticated daemon still reads the camera for browser WHEP.
            # 鉴权守护仍需读 camera 以供浏览器 WHEP 拉流。
            interaction = config['authInternalUsers'][0]
            self.assertIn({'action': 'read', 'path': 'camera'}, interaction['permissions'])

    def test_camera_bridge_feeds_mediamtx_without_touching_capture_device(self):
        """The bridge must publish from the ROS topic only, never open /dev/video*.
        桥必须只从 ROS 话题取帧推流，绝不打开 /dev/video*。
        """
        bridge = (DEPLOY / 'camera_rtsp_bridge.py').read_text(encoding='utf-8')
        unit = (DEPLOY / 'systemd/iir-camera-bridge.service').read_text(encoding='utf-8')
        # Single camera source: frames come from the unified pipeline topic.
        # 唯一相机来源：帧来自统一管道话题。
        self.assertIn("TOPIC = '/image_raw/compressed'", bridge)
        self.assertNotIn('/dev/video', bridge)
        self.assertNotIn('cv2', bridge)
        self.assertNotIn('v4l2', bridge)
        # The push target defaults to the loopback MediaMTX camera path; prefs
        # may override it, so the default lives in the pure rotation helper.
        # 推流目标默认为环回 MediaMTX camera 路径；偏好可覆盖，故默认值放在纯旋转辅助模块。
        rotation = (DEPLOY / 'camera_rotation.py').read_text(encoding='utf-8')
        self.assertIn("DEFAULT_PUBLISH_URL = 'rtsp://127.0.0.1:8554/camera'", rotation)
        self.assertIn('resolve_publish_url', bridge)
        self.assertIn("'libx264'", bridge)
        self.assertIn("'-tune', 'zerolatency'", bridge)
        self.assertIn("'IIR_CAMERA_ENCODER'", bridge)
        self.assertIn("'jpegdec'", bridge)
        self.assertIn("'videoconvert'", bridge)
        self.assertIn("'video/x-raw,format=NV12'", bridge)
        self.assertIn("'mpph264enc'", bridge)
        self.assertIn("'rtspclientsink'", bridge)
        # Publish mode must not start while a pull-mode upstream owns the path.
        # 拉流上游占用该路径时，发布模式不得启动。
        self.assertIn('IIR_CAMERA_UPSTREAM', unit)
        self.assertIn('Requires=iir-mediamtx.service', unit)

    def test_aec_start_loads_no_pulseaudio_module(self):
        # Regression guard: neither the software canceler nor the remap layer may
        # come back. Start only verifies the configured devices and makes playback
        # audible; any other pactl call is recorded and fails the test.
        # 回归保护：软件消回声与 remap 层都不能再回来。start 只检查配置的设备并让播放可出声，
        # 任何其它 pactl 调用都会被记录并让测试失败。
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("1 mic")\n'
                            'elif args == ["list", "short", "sinks"]:\n'
                            '    print("2 speaker")\n'
                            'elif args[0] in ("set-source-mute", "set-sink-mute", "set-sink-port"):\n'
                            '    pass\n'
                            'else:\n'
                            '    print("called", *args, file=sys.stderr)\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake)
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'start'], env=env, capture_output=True)
            self.assertEqual(result.returncode, 0)
            self.assertEqual(result.stderr, b'')

    def _aec_env(self, state, pactl, systemctl=None):
        # No state file: with the hardware canceler there is no module or virtual
        # source to remember, so `state` is unused and kept only for call shape.
        # 没有状态文件：硬件消回声不涉及模块或虚拟源，state 只为保持调用形式而保留。
        env = os.environ | {'IIR_PACTL': str(pactl),
                            'IIR_ASR_SOURCE': 'mic',
                            'IIR_AUDIO_SINK': 'speaker',
                            'IIR_AUDIO_PORT': 'analog-output-headphones',
                            'IIR_AEC_CHECK_SECONDS': '0',
                            'PULSE_SERVER': 'unix:/run/user/1000/pulse/native'}
        if systemctl is not None:
            env['IIR_SYSTEMCTL'] = str(systemctl)
        return env

    def _fake_systemctl(self, directory):
        fake = Path(directory) / 'systemctl'
        fake.write_text('#!/usr/bin/env python3\n'
                        'import sys\n'
                        'print("systemctl", *sys.argv[1:], file=sys.stderr)\n')
        fake.chmod(0o755)
        return fake

    def test_aec_start_unmutes_the_speaker_on_the_wired_port(self):
        # The board's speaker hangs off the codec headphone output and PulseAudio
        # persists a muted sink across restarts, so start has to restore both.
        # 板端喇叭挂在编解码器耳机口，且 PulseAudio 会保留静音状态，start 必须显式恢复。
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("1 mic")\n'
                            'elif args == ["list", "short", "sinks"]:\n'
                            '    print("2 speaker")\n'
                            'elif args[0] in ("set-source-mute", "set-sink-mute", "set-sink-port"):\n'
                            '    print("call", *args, file=sys.stderr)\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake)
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'start'], env=env,
                                    capture_output=True)
            self.assertEqual(result.returncode, 0)
            self.assertNotIn(b'call set-source-mute mic 0', result.stderr)
            self.assertIn(b'call set-sink-mute speaker 0', result.stderr)
            self.assertIn(b'call set-sink-port speaker analog-output-headphones',
                          result.stderr)
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'init'], env=env,
                                    capture_output=True)
            self.assertEqual(result.returncode, 0)
            self.assertIn(b'call set-source-mute mic 0', result.stderr)

    def test_aec_script_never_loads_a_software_echo_canceler(self):
        # Echo cancellation is done by the FY-SP702 microphone module (ACE+/- is
        # wired to the speaker amplifier). Stacking PulseAudio's software canceler
        # measured 0 dB of suppression and added ~10 dB of AGC makeup gain, which
        # made the far end hear its own voice louder.
        # 回声消除由 FY-SP702 麦克风模块完成（ACE± 已接喇叭功放）。叠加 PulseAudio
        # 软件回声消除实测 0 dB 抑制，还多出约 10 dB AGC 提升，让对端更清楚地听见自己。
        text = (DEPLOY / 'aec.sh').read_text(encoding='utf-8')
        self.assertNotIn('module-echo-cancel', text)
        # A remap layer in front of the raw USB source produced digital zeros on
        # this board, so recorders read the hardware-cancelled source directly.
        # 板端实测在原始 USB 源前套 remap 层只会输出全零，因此录制端直接读硬件消回声源。
        self.assertNotIn('module-remap-source', text)
        self.assertIn('set-sink-mute', text)

    def test_aec_start_fails_when_the_sink_is_missing(self):
        # The microphone module cancels echo in hardware, but if the configured
        # sink is not present the stack is misconfigured: fail instead of playing
        # into a device that does not exist.
        # 消回声在麦克风模块内部完成；若配置的播放端不存在说明部署有误，应直接失败，
        # 而不是往一个不存在的设备播放。
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("1 mic")\n'
                            'elif args == ["list", "short", "sinks"]:\n'
                            '    print("9 other")\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake)
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'start'], env=env,
                                    capture_output=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(state.exists())

    def test_aec_start_fails_when_the_wired_port_is_not_available(self):
        # The audible path is the codec headphone output; if the port cannot be
        # selected, playing anywhere else is silent, so start must fail.
        # 可出声通路是编解码器耳机口；端口选不上时其它通路都是静音，因此 start 必须失败。
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("1 mic")\n'
                            'elif args == ["list", "short", "sinks"]:\n'
                            '    print("2 speaker")\n'
                            'elif args[0] in ("set-source-mute", "set-sink-mute"):\n'
                            '    pass\n'
                            'elif args[0] == "set-sink-port":\n'
                            '    sys.exit(1)\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake)
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'start'], env=env,
                                    capture_output=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertFalse(state.exists())

    def test_aec_stop_needs_no_pulseaudio_at_all(self):
        # Stop only tears down what start created; with the hardware canceler there
        # is nothing to unload, so it must not touch PulseAudio.
        # stop 只撤销 start 建立的东西；硬件消回声没有可卸载的模块，因此不应触碰 PulseAudio。
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'print("called", *sys.argv[1:], file=sys.stderr)\n'
                            'sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake)
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'stop'], env=env,
                                    capture_output=True)
            self.assertEqual(result.returncode, 0)
            self.assertEqual(result.stderr, b'')

    def test_aec_watch_restarts_asr_when_the_recorder_is_on_the_wrong_source(self):
        # The recorder stream survives its source disappearing (PulseAudio moves
        # it to the default source), so the watchdog has to notice the mismatch
        # and restart ASR; ASR is the only consumer of the configured mic.
        # 录制流在源消失后不会报错（PulseAudio 会把它挪到默认源），因此守护必须发现
        # 不匹配并重启 ASR；配置的麦克风只有 ASR 一个使用者。
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("31 mic")\n'
                            'elif args == ["list", "short", "clients"]:\n'
                            '    print("160 protocol-native.c parec")\n'
                            'elif args == ["list", "short", "source-outputs"]:\n'
                            '    print("40 19 160 protocol-native.c s16le 1ch 16000Hz")\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake, self._fake_systemctl(directory))
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'watch', '2'], env=env,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0)
            self.assertIn('instead of mic (31)', result.stderr)
            # The recorder sits on a source the deployment does not manage: ASR
            # must be restarted to reattach it.
            self.assertIn('restart iir-asr.service', result.stderr)

    def test_aec_watch_waits_for_second_bad_round_before_restarting(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("31 mic\\n19 other")\n'
                            'elif args == ["list", "short", "clients"]:\n'
                            '    print("160 protocol-native.c parec")\n'
                            'elif args == ["list", "short", "source-outputs"]:\n'
                            '    print("40 19 160 protocol-native.c s16le 1ch 16000Hz")\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake, self._fake_systemctl(directory))
            one = subprocess.run([str(DEPLOY / 'aec.sh'), 'watch', '1'], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(one.returncode, 0)
            # A single round is not enough: the stream may just be moving.
            self.assertNotIn('restart iir-asr', one.stderr)
            two = subprocess.run([str(DEPLOY / 'aec.sh'), 'watch', '2'], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(two.returncode, 0)
            self.assertIn('restart iir-asr.service', two.stderr)

    def test_aec_watch_leaves_asr_alone_when_the_recorder_is_on_the_source(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("31 mic")\n'
                            'elif args == ["list", "short", "clients"]:\n'
                            '    print("160 protocol-native.c parec")\n'
                            'elif args == ["list", "short", "source-outputs"]:\n'
                            '    print("40 31 160 protocol-native.c s16le 1ch 16000Hz")\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake, self._fake_systemctl(directory))
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'watch', '1'], env=env,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0)
            self.assertEqual(result.stderr, '')
            self.assertNotIn('restart iir-asr', result.stderr)

    def test_aec_watch_reports_a_missing_microphone(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'pactl'
            fake.write_text('#!/usr/bin/env python3\n'
                            'import sys\n'
                            'args = sys.argv[1:]\n'
                            'if args == ["list", "short", "sources"]:\n'
                            '    print("9 other")\n'
                            'else:\n'
                            '    sys.exit(2)\n')
            fake.chmod(0o755)
            state = Path(directory) / 'aec-state'
            env = self._aec_env(state, fake, self._fake_systemctl(directory))
            result = subprocess.run([str(DEPLOY / 'aec.sh'), 'watch', '1'], env=env,
                                    capture_output=True, text=True)
            # A missing microphone must not kill the watchdog: the USB device
            # comes back and the next round repairs the path.
            self.assertEqual(result.returncode, 0)
            self.assertIn('mic is missing', result.stderr)
            self.assertNotIn('restart iir-asr', result.stderr)

    def test_mediamtx_config_permissions(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory) / 'media.json'
            env = os.environ | {'IIR_MEDIA_AUTH_SECRET': 'test-password',
                                'IIR_CAMERA_UPSTREAM': 'rtsp://127.0.0.1:9999/camera',
                                'IIR_MEDIAMTX_CONFIG': str(target)}
            subprocess.run(['python3', str(DEPLOY / 'mediamtx/render.py')], env=env, check=True)
            config = json.loads(target.read_text())
            self.assertEqual(target.stat().st_mode & 0o777, 0o600)
            self.assertEqual(config['webrtcAddress'], '127.0.0.1:8889')
            self.assertEqual(config['rtspAddress'], ':8554')
            self.assertEqual(config['paths']['camera']['source'], env['IIR_CAMERA_UPSTREAM'])
            users = config['authInternalUsers']
            self.assertEqual(users[0]['ips'], ['127.0.0.1'])
            self.assertEqual(users[0]['permissions'], [
                {'action': 'publish', 'path': 'platform_voice'},
                {'action': 'read', 'path': 'robot_mic'},
                {'action': 'read', 'path': 'camera'}])
            self.assertEqual(users[1]['permissions'], [
                {'action': 'publish', 'path': 'robot_mic'},
                {'action': 'read', 'path': 'platform_voice'},
                {'action': 'publish', 'path': 'camera'}])

    def test_udev_uses_selected_devices_and_rejects_overlap(self):
        with tempfile.TemporaryDirectory() as directory:
            fake = Path(directory) / 'udevadm'
            fake.write_text('#!/usr/bin/env python3\nimport sys\ndev=sys.argv[-1]\n'
                            'assert sys.argv[1:4] == ["info", "--query=property", "--name"]\n'
                            'print("DEVPATH=/devices/" + dev.rsplit("/", 1)[-1])\n'
                            'print("SUBSYSTEM=" + ("video4linux" if dev.endswith("camera") else "tty"))\n')
            fake.chmod(0o755)
            env = os.environ | {'PATH': directory + ':' + os.environ['PATH']}
            cmd = ['python3', str(DEPLOY / 'generate-udev.py'), '--chassis', '/dev/chassis',
                   '--lidar', '/dev/lidar', '--camera', '/dev/camera']
            result = subprocess.run(cmd, env=env, capture_output=True, text=True, check=True)
            self.assertEqual(result.stdout.splitlines(), [
                'SUBSYSTEM=="tty", DEVPATH=="/devices/chassis", SYMLINK+="iir_chassis"',
                'SUBSYSTEM=="tty", DEVPATH=="/devices/lidar", SYMLINK+="iir_lidar"',
                'SUBSYSTEM=="video4linux", DEVPATH=="/devices/camera", SYMLINK+="iir_camera"'])
            cmd[5] = '/dev/chassis'
            result = subprocess.run(cmd, env=env, capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(result.stdout, '')

    def test_keywords_file_installs_on_fresh_target(self):
        with tempfile.TemporaryDirectory() as directory:
            dest = Path(directory) / 'models' / 'iir-keywords.txt'
            result = subprocess.run(['bash', str(DEPLOY / 'install-keywords.sh'),
                                     str(DEPLOY / 'kws/keywords.txt'), str(dest)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(dest.read_bytes(), (DEPLOY / 'kws/keywords.txt').read_bytes())
            self.assertEqual(dest.stat().st_mode & 0o777, 0o644)

    def test_keywords_file_keeps_on_site_edits(self):
        with tempfile.TemporaryDirectory() as directory:
            dest = Path(directory) / 'iir-keywords.txt'
            dest.write_text('x iǎo x ún @小巡\n')
            result = subprocess.run(['bash', str(DEPLOY / 'install-keywords.sh'),
                                     str(DEPLOY / 'kws/keywords.txt'), str(dest)],
                                    capture_output=True, text=True)
            # A reinstall must not silently revert on-site keyword tuning.
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertEqual(dest.read_text(), 'x iǎo x ún @小巡\n')
            self.assertIn('Keeping existing keywords', result.stderr)

    def test_keywords_file_accepts_identical_target(self):
        with tempfile.TemporaryDirectory() as directory:
            dest = Path(directory) / 'iir-keywords.txt'
            dest.write_bytes((DEPLOY / 'kws/keywords.txt').read_bytes())
            result = subprocess.run(['bash', str(DEPLOY / 'install-keywords.sh'),
                                     str(DEPLOY / 'kws/keywords.txt'), str(dest)],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('already current', result.stdout)

    def test_keywords_file_rejects_missing_or_empty_source(self):
        with tempfile.TemporaryDirectory() as directory:
            empty = Path(directory) / 'empty.txt'
            empty.write_text('')
            for source in (Path(directory) / 'absent.txt', empty):
                with self.subTest(source=source.name):
                    result = subprocess.run(['bash', str(DEPLOY / 'install-keywords.sh'),
                                             str(source), str(Path(directory) / 'out.txt')],
                                            capture_output=True, text=True)
                    self.assertNotEqual(result.returncode, 0)
                    self.assertFalse((Path(directory) / 'out.txt').exists())

    def test_install_installs_keyword_file(self):
        script = (DEPLOY / 'install.sh').read_text()
        self.assertIn('install-keywords.sh', script)
        self.assertIn('kws/keywords.txt', script)

    def test_install_python_deps_repairs_an_existing_venv(self):
        """A pre-existing venv is reused and FastAPI imports are verified.
        复用既有 venv，并校验 FastAPI 导入，避免部署因缺依赖无法启动。
        """
        install = (DEPLOY / 'install.sh').read_text()
        deps = (DEPLOY / 'install-python-deps.sh').read_text()
        self.assertIn('install-python-deps.sh', install)
        self.assertIn('Reusing existing virtual environment', install)
        self.assertNotIn('test ! -e "$venv_dir"', install)
        for token in ('pyvenv.cfg', 'ensurepip', 'import fastapi',
                      'Master/Gateway/requirements.txt',
                      'Master/OTA/requirements.txt'):
            self.assertIn(token, deps)

    def test_launchers_change_into_source_directories(self):
        """Launchers supply the env-dependent cwd that systemd cannot expand.
        启动脚本提供 systemd 无法展开的环境相关工作目录。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            fake = base / 'python'
            fake.write_text('#!/usr/bin/env bash\n'
                            'printf "%s\\n" "$PWD"\n'
                            'printf "%s\\n" "$*"\n')
            fake.chmod(0o755)
            ros_setup = base / 'ros_setup.sh'
            ros_setup.write_text('export IIR_FAKE_ROS=1\n')
            ws_setup = base / 'ws_setup.sh'
            ws_setup.write_text('export IIR_FAKE_WS=1\n')
            env = os.environ | {
                'IIR_DEPLOY_DIR': str(DEPLOY),
                'IIR_PYTHON': str(fake),
                'IIR_ROS_SETUP': str(ros_setup),
                'IIR_ROS_WS_SETUP': str(ws_setup),
            }
            for script, expected in (
                ('run-gateway.sh', DEPLOY.parent / 'Master' / 'Gateway'),
                ('run-ota-agent.sh', DEPLOY.parent / 'Master' / 'OTA'),
            ):
                result = subprocess.run(['bash', str(DEPLOY / script)], env=env,
                                        capture_output=True, text=True)
                self.assertEqual(result.returncode, 0, result.stderr)
                lines = result.stdout.splitlines()
                self.assertEqual(Path(lines[0]).resolve(), expected.resolve())
                self.assertEqual(lines[1], '-m app')

    def test_shipped_keywords_include_double_xiaoxia_wake(self):
        lines = [line.split() for line in
                 (DEPLOY / 'kws/keywords.txt').read_text().splitlines() if line.strip()]
        self.assertIn(['x', 'iǎo', 'x', 'ià', 'x', 'iǎo', 'x', 'ià',
                       '@小夏小夏'], lines)

    def test_bridge_skips_cleanly_when_not_configured(self):
        # The legacy 8088 service owns the bridge role on the current board;
        # an empty IIR_WEB_BRIDGE must end the unit successfully, not failed.
        with tempfile.TemporaryDirectory() as directory:
            env = os.environ | {'IIR_WEB_BRIDGE': '', 'HOME': directory}
            result = subprocess.run(['bash', str(DEPLOY / 'run-bridge.sh')], env=env,
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            self.assertIn('bridge disabled', result.stdout)

    def test_bridge_requires_ros_setup_when_configured(self):
        with tempfile.TemporaryDirectory() as directory:
            env = os.environ | {'IIR_WEB_BRIDGE': str(Path(directory) / 'shim.py')}
            env.pop('IIR_ROS_SETUP', None)
            env.pop('IIR_ROS_WS_SETUP', None)
            result = subprocess.run(['bash', str(DEPLOY / 'run-bridge.sh')], env=env,
                                    capture_output=True, text=True)
            self.assertNotEqual(result.returncode, 0)

    def test_audio_readiness_rejects_blocked_and_unavailable(self):
        script = r"""
import io, json, os, runpy, sys
from unittest.mock import patch
body = {'available': sys.argv[1] == 'true', 'blocked': None if sys.argv[2] == 'none' else 'failure',
        'owner': None, 'sos': False, 'sessions': {}}
os.environ['IIR_INTERACTION_TOKEN'] = 'token'
sys.argv = ['wait-ready.py', 'audio']
def response(request, timeout):
    assert request.get_header('Authorization') == 'Bearer token'
    return io.BytesIO(json.dumps(body).encode())
with patch('urllib.request.urlopen', response):
    runpy.run_path(os.environ['IIR_TEST_READY_SCRIPT'], run_name='__main__')
"""
        env = os.environ | {'IIR_TEST_READY_SCRIPT': str(DEPLOY / 'wait-ready.py')}
        for available, blocked, expected in [('true', 'none', True), ('true', 'failed', False), ('false', 'none', False)]:
            result = subprocess.run(['python3', '-c', script, available, blocked], env=env, capture_output=True)
            self.assertEqual(result.returncode == 0, expected)

    def test_gateway_readiness_allows_absent_rknn_backend_by_default(self):
        """wait-ready.py gateway passes when status=='ok' without RKNN model unless explicitly required.
        未部署 RKNN 模型时 wait-ready.py gateway 仅校验 Gateway 自身存活，显式开启要求时才拦截。
        """
        script = r"""
import io, json, os, runpy, sys
from unittest.mock import patch
body = {'status': 'ok', 'backend': {'ready': False}}
sys.argv = ['wait-ready.py', 'gateway']
with patch('urllib.request.urlopen', lambda req, timeout=0.5: io.BytesIO(json.dumps(body).encode())):
    runpy.run_path(os.environ['IIR_TEST_READY_SCRIPT'], run_name='__main__')
"""
        env = os.environ | {'IIR_TEST_READY_SCRIPT': str(DEPLOY / 'wait-ready.py')}
        env.pop('IIR_REQUIRE_VISION_BACKEND', None)
        ok = subprocess.run(['python3', '-c', script], env=env, capture_output=True)
        self.assertEqual(ok.returncode, 0, ok.stderr)
        strict = subprocess.run(['python3', '-c', script],
                                env=env | {'IIR_REQUIRE_VISION_BACKEND': 'true'},
                                capture_output=True)
        self.assertNotEqual(strict.returncode, 0)

    def test_run_chassis_uses_v3_and_supports_env_overrides(self):
        """run-chassis.sh enforces device presence, defaults to protocol=v3 and 1.0 m/s, and honors env overrides.
        验证 run-chassis.sh 校验运行串口存在、默认启用 protocol=v3 与 1.0 m/s 限速并支持环境变量覆盖。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            fake_ros2 = base / 'ros2'
            fake_ros2.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$*"\n')
            fake_ros2.chmod(0o755)
            ros_setup = base / 'ros_setup.sh'
            ros_setup.write_text('export IIR_FAKE_ROS=1\n')
            ws_setup = base / 'ws_setup.sh'
            ws_setup.write_text('export IIR_FAKE_WS=1\n')
            dev = base / 'iir_chassis'
            dev.write_text('')

            env = os.environ | {
                'PATH': str(base) + ':' + os.environ['PATH'],
                'IIR_DEPLOY_DIR': str(DEPLOY),
                'IIR_ROS_SETUP': str(ros_setup),
                'IIR_ROS_WS_SETUP': str(ws_setup),
                'IIR_CHASSIS_DEVICE': str(dev),
            }
            res = subprocess.run(['bash', str(DEPLOY / 'run-chassis.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn('run c50c_uart3 c50c_uart3_node', res.stdout)
            self.assertIn('drive_firmware_protocol:=v3', res.stdout)
            self.assertIn('drive_max_linear_mps:=1.0', res.stdout)
            self.assertIn('drive_enable:=true', res.stdout)
            self.assertIn('drive_input_enable:=true', res.stdout)
            self.assertIn('drive_fd_authorised:=true', res.stdout)

            # Verify env override works and missing serial device fails closed.
            # 验证环境变量覆盖生效，且串口缺失时失败关闭。
            env_override = env | {'IIR_CHASSIS_MAX_LINEAR_MPS': '0.8'}
            res_over = subprocess.run(['bash', str(DEPLOY / 'run-chassis.sh')], env=env_override,
                                      capture_output=True, text=True)
            self.assertEqual(res_over.returncode, 0, res_over.stderr)
            self.assertIn('drive_max_linear_mps:=0.8', res_over.stdout)

            env_missing = env | {'IIR_CHASSIS_DEVICE': str(base / 'missing_tty')}
            res_missing = subprocess.run(['bash', str(DEPLOY / 'run-chassis.sh')], env=env_missing,
                                         capture_output=True, text=True)
            self.assertNotEqual(res_missing.returncode, 0)

    def test_run_nav_launches_perception_ekf_and_nav2_with_env_overrides(self):
        """run-nav.sh launches opi_robot, static TFs, ekf, and Nav2 stacks.
        验证 run-nav.sh 启动 opi_robot、静态 TF、ekf 与 Nav2 定位导航栈（视觉导航已退役）。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            log_file = base / 'ros2_calls.log'
            fake_ros2 = base / 'ros2'
            fake_ros2.write_text(
                '#!/usr/bin/env bash\n'
                f'printf "%s\\n" "$*" >> "{log_file}"\n'
                'sleep 0.15\n'
            )
            fake_ros2.chmod(0o755)
            ros_setup = base / 'ros_setup.sh'
            ros_setup.write_text('export IIR_FAKE_ROS=1\n')
            ws_setup = base / 'ws_setup.sh'
            ws_setup.write_text('export IIR_FAKE_WS=1\n')

            env = os.environ | {
                'PATH': str(base) + ':' + os.environ['PATH'],
                'IIR_DEPLOY_DIR': str(DEPLOY),
                'IIR_ROS_SETUP': str(ros_setup),
                'IIR_ROS_WS_SETUP': str(ws_setup),

                'IIR_NAV_MAX_SPEED': '0.25',
            }
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            calls = log_file.read_text(encoding='utf-8')
            self.assertIn('launch opi_robot robot.launch.py', calls)
            self.assertNotIn('enable_navigation_vision', calls)
            self.assertIn('run tf2_ros static_transform_publisher', calls)
            self.assertIn('run robot_localization ekf_node', calls)
            self.assertIn('nav2_localization.launch.py', calls)
            self.assertIn('nav2_navigation.launch.py', calls)
            self.assertIn('max_speed:=0.25', calls)
            self.assertNotIn('video_device:=', calls)
            self.assertNotIn('--child-frame-id camera_link', calls)

    def test_chassis_nav_units_and_iir_target_contracts(self):
        """Verify iir-chassis, iir-nav, iir.target, install.sh, and health.sh contracts.
        验证 iir-chassis、iir-nav、iir.target、install.sh 与 health.sh 的部署契约。
        """
        chassis = (DEPLOY / 'systemd/iir-chassis.service').read_text(encoding='utf-8')
        nav = (DEPLOY / 'systemd/iir-nav.service').read_text(encoding='utf-8')
        target = (DEPLOY / 'systemd/iir.target').read_text(encoding='utf-8')
        install = (DEPLOY / 'install.sh').read_text(encoding='utf-8')
        health = (DEPLOY / 'health.sh').read_text(encoding='utf-8')

        self.assertIn('PartOf=iir.target', chassis)
        self.assertIn('run-chassis.sh', chassis)
        self.assertIn('WantedBy=default.target', chassis)

        self.assertIn('PartOf=iir.target', nav)
        self.assertIn('After=iir-chassis.service', nav)
        self.assertIn('Wants=iir-chassis.service', nav)
        self.assertIn('run-nav.sh', nav)
        self.assertIn('WantedBy=default.target', nav)

        req_line = next(line for line in target.splitlines() if line.startswith('Requires='))
        wants_line = next(line for line in target.splitlines() if line.startswith('Wants='))
        # iir-chassis.service must be in Wants= (not Requires=) so OTA stopping it
        # does not cascade-stop iir.target / iir-gateway / iir-https during flashing.
        # iir-chassis.service 必须位于 Wants= 而非 Requires=，防止 OTA 刷机停底盘桥时级联拉停网关与 HTTPS。
        self.assertIn('iir-chassis.service', wants_line)
        self.assertNotIn('iir-chassis.service', req_line)
        self.assertIn('iir-chassis.service', health)
        for core in ('iir-nav.service', 'iir-gateway.service',
                     'iir-web.service', 'iir-web-bridge.service', 'iir-https.service'):
            self.assertIn(core, req_line)
            self.assertIn(core, health)
        for opt in ('iir-asr.service', 'iir-aec.service', 'iir-aec-watch.service',
                    'iir-vision-rknn.service', 'iir-mediamtx.service',
                    'iir-camera-bridge.service', 'iir-camera.service'):
            self.assertIn(opt, wants_line)
            self.assertNotIn(opt, req_line)
            self.assertNotIn(opt, health)
        self.assertNotIn('iir-ota-agent.service', target)

        self.assertIn('systemctl --user enable --now iir-ota-agent.service', install)
        self.assertIn('c50c-chassis.service', install)
        self.assertIn('loginctl show-user', install)
        self.assertIn('sudo loginctl enable-linger', install)
        self.assertIn('/opt/iir', install)
        self.assertIn('dialout', install)
        for pkg in ('c50c_odom', 'c50c_uart3', 'opi_robot'):
            self.assertIn(pkg, install)

    def test_install_preflight_checks_root_writable_and_dialout_group(self):
        """install.sh fails fast when IIR_OTA_ROOT is unwritable/missing or user lacks dialout group.
        验证 install.sh 在 /opt/iir 不可写/缺失或当前用户不在 dialout 组时快速失败并给出明确提示。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            fake_bin = base / 'bin'
            fake_bin.mkdir()
            # Fake `id` returning a user without the dialout group.
            # 模拟未加入 dialout 组的 id 命令输出。
            fake_id = fake_bin / 'id'
            fake_id.write_text('#!/usr/bin/env bash\n'
                               'if [ "${1:-}" = "-nG" ]; then echo "orangepi sudo"; else echo "orangepi"; fi\n')
            fake_id.chmod(0o755)

            common_env = os.environ | {
                'PATH': f'{fake_bin}:{os.environ["PATH"]}',
                'USER': 'orangepi',
                'IIR_DEPLOY_DIR': str(DEPLOY),
                'IIR_PYTHON': str(base / 'venv/bin/python'),
                'IIR_MEDIAMTX_BIN': str(base / 'mediamtx'),
                'IIR_KWS_KEYWORDS': str(base / 'keywords.txt'),
            }

            # Case 1: missing IIR_OTA_ROOT must fail with sudo mkdir/chown hint.
            # 用例 1：IIR_OTA_ROOT 缺失时报错并提示 mkdir/chown。
            res_missing = subprocess.run(
                ['bash', str(DEPLOY / 'install.sh')],
                env=common_env | {'IIR_OTA_ROOT': str(base / 'absent_opt_iir')},
                capture_output=True, text=True,
            )
            self.assertNotEqual(res_missing.returncode, 0)
            self.assertIn('not writable', res_missing.stderr)

            # Case 2: writable IIR_OTA_ROOT but missing dialout group must fail with usermod hint.
            # 用例 2：IIR_OTA_ROOT 可写但用户不在 dialout 组时报错并提示 usermod -aG dialout。
            writable_root = base / 'opt_iir'
            writable_root.mkdir()
            res_nodialout = subprocess.run(
                ['bash', str(DEPLOY / 'install.sh')],
                env=common_env | {'IIR_OTA_ROOT': str(writable_root)},
                capture_output=True, text=True,
            )
            self.assertNotEqual(res_nodialout.returncode, 0)
            self.assertIn('dialout', res_nodialout.stderr)
            self.assertIn('usermod -aG dialout', res_nodialout.stderr)

    def test_run_vision_uses_capture_only_with_old_model_environment(self):
        """Start capture-only mode even when an older environment names an RKNN model.
        旧环境仍配置 RKNN 模型时也启动纯抓拍模式。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            fake_ros2 = base / 'ros2'
            fake_ros2.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$*"\n')
            fake_ros2.chmod(0o755)
            ros_setup = base / 'ros_setup.sh'
            ros_setup.write_text('export IIR_FAKE_ROS=1\n')
            ws_setup = base / 'ws_setup.sh'
            ws_setup.write_text('export IIR_FAKE_WS=1\n')

            env = os.environ | {
                'PATH': str(base) + ':' + os.environ['PATH'],
                'IIR_ROS_SETUP': str(ros_setup),
                'IIR_ROS_WS_SETUP': str(ws_setup),
            }
            env.update({'IIR_RKNN_BACKEND': 'rknn',
                        'IIR_RKNN_MODEL': '/missing/model.rknn',
                        'IIR_VISION_ALLOW_LABELS': 'person'})
            res = subprocess.run(['bash', str(DEPLOY / 'run-vision.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertEqual(res.returncode, 0, res.stderr)
            self.assertIn('backend:=passthrough', res.stdout)
            self.assertNotIn('model_file:=', res.stdout)
            self.assertNotIn('allow_labels:=', res.stdout)

    def test_port_map_caddy_and_service_defaults_are_consistent(self):
        """Caddyfile, PORT_MAP.md and per-service default ports stay in sync.
        Caddyfile、PORT_MAP.md 与各服务默认端口三方保持一致。
        """
        caddy = (DEPLOY / 'Caddyfile').read_text(encoding='utf-8')
        port_map = (DEPLOY / 'PORT_MAP.md').read_text(encoding='utf-8')
        root = DEPLOY.parent

        caddy_ports = {
            int(port) for port in
            re.findall(r'reverse_proxy 127\.0\.0\.1:(\d+)', caddy)
        }
        self.assertEqual(caddy_ports, {8088, 8089, 8090, 8889})

        main_rs = (root / 'Master/Web-Next/src/main.rs').read_text(encoding='utf-8')
        web_default = int(re.search(r'const DEFAULT_PORT: u16 = (\d+);', main_rs).group(1))
        gateway_src = (root / 'Master/Gateway/app/settings.py').read_text(encoding='utf-8')
        gateway_default = int(re.search(r'port: int = (\d+)', gateway_src).group(1))
        ota_src = (root / 'Master/OTA/app/settings.py').read_text(encoding='utf-8')
        ota_default = int(re.search(r'port: int = (\d+)', ota_src).group(1))
        mediamtx_src = (DEPLOY / 'mediamtx/render.py').read_text(encoding='utf-8')
        webrtc_default = int(
            re.search(r"'webrtcAddress': '127\.0\.0\.1:(\d+)'", mediamtx_src).group(1))

        self.assertEqual(web_default, 8088)
        self.assertEqual(gateway_default, 8089)
        self.assertEqual(ota_default, 8090)
        self.assertEqual(webrtc_default, 8889)

        # Document Caddy upstreams, loopback audio and the public camera port.
        for port in (8088, 8089, 8090, 8889, 8095):
            self.assertIn(f'127.0.0.1:{port}', port_map)
        self.assertIn(':8554', port_map)

        # OTA Agent and media proxy routes must be documented in both files.
        # OTA Agent 与媒体代理路由必须在两个文件中都显式记录。
        for token in ('/api/ota/*', '/ws/ota/*', '/media/*'):
            self.assertIn(token, caddy)
            self.assertIn(token, port_map)

        # No broken table rows: every non-separator row has four non-empty cells.
        # 表格不得断行：每个非分隔行必须有 4 个非空单元格。
        rows = [line for line in port_map.splitlines()
                if line.startswith('|') and '---' not in line]
        for row in rows:
            cells = [cell.strip() for cell in row.strip().strip('|').split('|')]
            self.assertEqual(len(cells), 4, f'PORT_MAP row has {len(cells)} cells: {row}')

    def test_bootstrap_installs_robot_localization_and_nav2_launch_chain(self):
        """bootstrap must apt-install every package the Nav2 launch chain needs.
        引导脚本必须安装 Nav2 启动链所需的全部 apt 包。
        """
        script = (DEPLOY / 'bootstrap-github.sh').read_text(encoding='utf-8')
        block = re.search(r'local packages=\((.*?)\n\s*\)', script, re.S)
        self.assertIsNotNone(block, 'bootstrap-github.sh 未找到 packages 数组')
        packages = set(re.findall(r'ros-humble-[a-z0-9-]+', block.group(1)))
        required = {
            'ros-humble-robot-localization',
            'ros-humble-nav2-common',
            'ros-humble-nav2-map-server',
            'ros-humble-nav2-amcl',
            'ros-humble-nav2-controller',
            'ros-humble-nav2-smoother',
            'ros-humble-nav2-planner',
            'ros-humble-nav2-behaviors',
            'ros-humble-nav2-bt-navigator',
            'ros-humble-nav2-waypoint-follower',
            'ros-humble-nav2-velocity-smoother',
            'ros-humble-nav2-lifecycle-manager',
        }
        self.assertEqual(sorted(required - packages), [],
                         'bootstrap 缺少 Nav2 启动链依赖')

    def test_nav2_configs_have_no_board_specific_absolute_paths(self):
        """Nav2 configs and launches must not hardcode a board user's home directory.
        Nav2 配置与 launch 不得硬编码板端用户主目录绝对路径。
        """
        home_prefix = '/' + 'home' + '/'
        targets = [
            DEPLOY.parent / 'Master/ROS/config/localization_params.yaml',
            DEPLOY.parent / 'Master/ROS/nav2/nav2_params_20261120.yaml',
            DEPLOY.parent / 'Master/ROS/nav2/nav2_localization.launch.py',
            DEPLOY.parent / 'Master/ROS/nav2/nav2_navigation.launch.py',
            DEPLOY / 'run-nav.sh',
        ]
        for path in targets:
            text = path.read_text(encoding='utf-8')
            self.assertNotIn(home_prefix, text,
                             f'{path.name} 仍含板端绝对路径硬编码')

    def test_nav2_default_map_keepout_and_behavior_trees_exist(self):
        """The default map, keepout mask and behaviour trees must ship in the repo.
        默认地图、禁行掩膜与行为树必须随仓库发布。
        """
        root = DEPLOY.parent
        maps = root / 'Master/ROS/config/maps/c50c-field-20261120'
        map_yaml = maps / 'c50c-field-20261120.yaml'
        keepout_yaml = maps / 'c50c-field-20261120_keepout.yaml'
        for path in (map_yaml, keepout_yaml):
            self.assertTrue(path.is_file(), f'缺少 {path.name}')

        base = map_yaml.read_text(encoding='utf-8')
        keepout = keepout_yaml.read_text(encoding='utf-8')
        self.assertIn('mode: trinary', keepout)
        for key in ('resolution', 'origin', 'negate', 'occupied_thresh', 'free_thresh'):
            base_value = re.search(rf'^{key}:.*$', base, re.M)
            keepout_value = re.search(rf'^{key}:.*$', keepout, re.M)
            self.assertIsNotNone(base_value, f'基础地图缺少 {key}')
            self.assertIsNotNone(keepout_value, f'禁行掩膜缺少 {key}')
            self.assertEqual(keepout_value.group(0), base_value.group(0),
                             f'禁行掩膜 {key} 与基础地图不一致')

        # The keepout PGM must match the base map geometry and allow all cells
        # (Nav2 trinary: 0 = lethal keepout, 254 = free).
        # 禁行掩膜 PGM 必须与基础地图同几何，且全部为可通行值
        # （Nav2 三值约定：0 = 禁行致命，254 = 可通行）。
        base_image = re.search(r'^image:\s*(\S+)$', base, re.M).group(1)
        keepout_image = re.search(r'^image:\s*(\S+)$', keepout, re.M).group(1)
        base_pgm = (maps / base_image).read_bytes()
        keepout_pgm = (maps / keepout_image).read_bytes()
        base_head, base_pixels = base_pgm.split(b'255\n', 1)
        keepout_head, keepout_pixels = keepout_pgm.split(b'255\n', 1)
        self.assertEqual(keepout_head, base_head, '禁行掩膜尺寸与基础地图不一致')
        self.assertEqual(set(keepout_pixels), {254}, '禁行掩膜不是全可通行')

        for name in ('bt_navigate_to_pose_no_spin_backup.xml',
                     'bt_navigate_through_poses_no_spin_backup.xml'):
            self.assertTrue((root / 'Master/ROS/nav2' / name).is_file(), f'缺少 {name}')

    def test_nav2_launches_inject_map_keepout_and_behavior_tree_paths(self):
        """Launches resolve asset paths lazily; args default to empty (no override).
        launch 延迟解析资产路径，参数默认留空表示未显式覆盖。
        """
        loc_launch = (DEPLOY.parent / 'Master/ROS/nav2/nav2_localization.launch.py').read_text(
            encoding='utf-8')
        self.assertIn('map_yaml', loc_launch)
        self.assertIn("'map_server.ros__parameters.yaml_filename': map_yaml", loc_launch)
        self.assertIn('RewrittenYaml', loc_launch)
        self.assertIn('AssetPathSubstitution', loc_launch)
        self.assertIn("'map_yaml',\n            default_value=''", loc_launch)

        nav_launch = (DEPLOY.parent / 'Master/ROS/nav2/nav2_navigation.launch.py').read_text(
            encoding='utf-8')
        for key in ("'filter_mask_server.ros__parameters.yaml_filename': keepout_yaml",
                    "'bt_navigator.ros__parameters.default_nav_to_pose_bt_xml': bt_to_pose_xml",
                    "'bt_navigator.ros__parameters.default_nav_through_poses_bt_xml':"):
            self.assertIn(key, nav_launch)
        self.assertIn('AssetPathSubstitution', nav_launch)
        for argument in ('keepout_yaml', 'bt_to_pose_xml', 'bt_through_poses_xml'):
            self.assertIn(f"DeclareLaunchArgument('{argument}',\n"
                          f"                              default_value=''", nav_launch)

        run_nav = (DEPLOY / 'run-nav.sh').read_text(encoding='utf-8')
        for env_name in ('IIR_MAP_YAML', 'IIR_KEEPOUT_YAML',
                         'IIR_BT_TO_POSE_XML', 'IIR_BT_THROUGH_POSES_XML'):
            self.assertIn(env_name, run_nav)
        self.assertIn('nav2_asset_paths.py', run_nav)
        self.assertIn('map_yaml:="$map_yaml"', run_nav)
        self.assertIn('keepout_yaml:="$keepout_yaml"', run_nav)
        self.assertIn('bt_to_pose_xml:="$bt_to_pose_xml"', run_nav)
        self.assertIn('bt_through_poses_xml:="$bt_through_poses_xml"', run_nav)

    def test_run_nav_fails_when_a_required_nav2_config_is_missing(self):
        """run-nav.sh must fail closed when a referenced config file is absent.
        run-nav.sh 在引用的配置文件缺失时必须直接失败。
        """
        with tempfile.TemporaryDirectory() as directory:
            base = Path(directory)
            fake_ros2 = base / 'ros2'
            fake_ros2.write_text('#!/usr/bin/env bash\nexit 0\n')
            fake_ros2.chmod(0o755)
            ros_setup = base / 'ros_setup.sh'
            ros_setup.write_text('export IIR_FAKE_ROS=1\n')
            ws_setup = base / 'ws_setup.sh'
            ws_setup.write_text('export IIR_FAKE_WS=1\n')

            env = os.environ | {
                'PATH': str(base) + ':' + os.environ['PATH'],
                'IIR_DEPLOY_DIR': str(DEPLOY),
                'IIR_ROS_SETUP': str(ros_setup),
                'IIR_ROS_WS_SETUP': str(ws_setup),
                'IIR_KEEPOUT_YAML': str(base / 'missing_keepout.yaml'),
            }
            res = subprocess.run(['bash', str(DEPLOY / 'run-nav.sh')], env=env,
                                 capture_output=True, text=True)
            self.assertNotEqual(res.returncode, 0, '缺失配置时 run-nav.sh 未失败')
            self.assertIn('missing_keepout.yaml', res.stderr)


if __name__ == '__main__':
    unittest.main()

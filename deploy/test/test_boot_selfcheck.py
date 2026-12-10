from pathlib import Path
import subprocess

DEPLOY_DIR = Path(__file__).resolve().parents[1]

EXPECTED_WAVS = [
    "boot-greeting.wav",
    "boot-check-ultrasonic.wav",
    "boot-check-lidar.wav",
    "boot-check-chassis.wav",
    "boot-check-camera.wav",
    "boot-check-audio.wav",
    "boot-check-network.wav",
]


def test_boot_selfcheck_audio_assets_present_and_valid():
    sounds_dir = DEPLOY_DIR / "sounds"
    for name in EXPECTED_WAVS:
        path = sounds_dir / name
        assert path.is_file(), f"Missing audio asset: {path}"
        data = path.read_bytes()
        assert len(data) > 4096, f"Audio asset unexpectedly small: {name}"
        assert data[:4] == b"RIFF" and data[8:12] == b"WAVE"


def test_boot_selfcheck_scripts_syntax():
    for script in [
        DEPLOY_DIR / "boot-selfcheck.sh",
        DEPLOY_DIR / "fleet-voice-net-setup.sh",
        DEPLOY_DIR / "deploy-voice-net-remote.sh",
        DEPLOY_DIR / "install.sh",
    ]:
        res = subprocess.run(["bash", "-n", str(script)], capture_output=True, text=True)
        assert res.returncode == 0, f"bash -n failed for {script}: {res.stderr}"


def test_boot_greeting_unit_and_installer_wiring():
    unit = (DEPLOY_DIR / "systemd" / "iir-boot-greeting.service").read_text(encoding="utf-8")
    assert "ExecStart=%h/.local/bin/iir-boot-selfcheck.sh" in unit
    assert "TimeoutStartSec=90" in unit

    installer = (DEPLOY_DIR / "install.sh").read_text(encoding="utf-8")
    assert 'sounds/*.wav' in installer
    assert 'boot-selfcheck.sh' in installer
    assert 'iir-boot-greeting.service' in installer

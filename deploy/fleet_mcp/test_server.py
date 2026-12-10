"""Contract checks for the local fleet deployment MCP server."""

import asyncio
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch


SERVER = Path(__file__).with_name("server.py")


class FleetMcpTest(unittest.TestCase):
    def test_activation_preserves_existing_camera_and_starts_no_inactive_drive_services(self):
        script = SERVER.with_name("activate.sh")
        self.assertTrue(script.is_file(), "activation script is missing")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            home = root / "home"
            release = root / "release"
            systemd = home / ".config/systemd/user"
            (home / ".config/iir").mkdir(parents=True)
            (home / ".config/iir/wp5.env").write_text("ROS_LOCALHOST_ONLY=0\nIIR_CAMERA_WIDTH=640\n")
            (release / "tree/deploy/systemd").mkdir(parents=True)
            systemd.mkdir(parents=True)
            existing_dropin = systemd / "iir-web.service.d/99-iir-fleet-deploy.conf"
            existing_dropin.parent.mkdir()
            existing_dropin.write_text("[Service]\nEnvironment=IIR_WEB_BIN=old\n")
            for name in ("iir.target", "iir-camera.service", "iir-camera-bridge.service",
                         "iir-mapping.service"):
                (release / "tree/deploy/systemd" / name).write_text("[Unit]\n")
            commands = root / "commands"
            commands.mkdir()
            log = root / "systemctl.log"
            systemctl = commands / "systemctl"
            systemctl.write_text("#!/bin/sh\nprintf '%s\\n' \"$*\" >> \"$SYSTEMCTL_LOG\"\n"
                                 "case \"$*\" in *is-active*iir-web.service|*is-active*iir-camera.service|"
                                 "*is-active*iir-interaction-ros.service|*is-active*iir-asr.service) exit 0;;"
                                 " *is-active*) exit 3;; esac\n")
            systemctl.chmod(0o755)
            import os
            import subprocess
            env = os.environ | {"HOME": str(home), "PATH": str(commands) + ":" + os.environ["PATH"],
                                "SYSTEMCTL_LOG": str(log)}
            subprocess.run(["bash", str(script), str(release)], env=env, check=True,
                           capture_output=True, text=True)
            wp5 = (home / ".config/iir/wp5.env").read_text()
            self.assertIn("ROS_LOCALHOST_ONLY=1", wp5)
            self.assertIn("IIR_CAMERA_DEVICE=auto", wp5)
            self.assertIn("IIR_CAMERA_WIDTH=640", wp5)
            calls = log.read_text()
            self.assertIn("restart iir-camera.service", calls)
            self.assertIn("restart iir-interaction-ros.service", calls)
            self.assertIn("restart iir-asr.service", calls)
            self.assertNotIn("restart iir-chassis.service", calls)
            self.assertNotIn("start iir-nav.service", calls)
            active_units = (release / "backup/active-units.txt").read_text()
            self.assertIn("iir-interaction-ros.service", active_units)
            ota_override = (systemd / "iir-ota-agent.service.d/99-iir-fleet-deploy.conf").read_text()
            self.assertIn(f"WorkingDirectory={release}/tree/Master/OTA", ota_override)
            web_override = (systemd / "iir-web.service.d/99-iir-fleet-deploy.conf").read_text()
            self.assertIn("IIR_WEB_BIN=", web_override)
            self.assertEqual((release / "backup/iir-web.service.d/99-iir-fleet-deploy.conf").read_text(),
                             "[Service]\nEnvironment=IIR_WEB_BIN=old\n")
            self.assertFalse((systemd / "iir-mapping.service.d/99-iir-fleet-deploy.conf").exists())

    def test_prepare_release_rejects_uncommitted_deployment_scripts(self):
        import subprocess
        spec = importlib.util.spec_from_file_location("fleet_mcp_server", SERVER)
        server = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(server)
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            repo = root / "repo"
            scripts = repo / "deploy/fleet_mcp"
            scripts.mkdir(parents=True)
            script = scripts / "activate.sh"
            script.write_text("original\n")
            subprocess.run(["git", "init", "-q", str(repo)], check=True)
            subprocess.run(["git", "add", "deploy"], cwd=repo, check=True)
            subprocess.run(["git", "-c", "user.name=test", "-c", "user.email=test@example.com",
                            "commit", "-qm", "initial"], cwd=repo, check=True)
            script.write_text("changed\n")
            runtime = root / "runtime"
            for name in ("bin/gst-launch-1.0", "sysroot/usr/bin/gst-launch-1.0",
                         "sysroot/usr/bin/gst-inspect-1.0",
                         "prefix/lib/aarch64-linux-gnu/gstreamer-1.0/libgstrockchipmpp.so"):
                path = runtime / name
                path.parent.mkdir(parents=True, exist_ok=True)
                path.touch()
            with patch.object(server, "REPO", repo):
                with self.assertRaisesRegex(ValueError, "未提交修改"):
                    server.prepare_release(str(runtime), str(root / "release"))

    def test_existing_https_setting_is_used_for_caddy_validation(self):
        script = SERVER.with_name("stage.sh")
        self.assertTrue(script.is_file(), "staging script is missing")
        text = script.read_text()
        self.assertIn('source "$HOME/.config/iir/fleet-https-20261205.env"', text)

    def test_server_exposes_deployment_tools_over_stdio(self):
        self.assertTrue(SERVER.is_file(), "MCP server is missing")
        from mcp import ClientSession, StdioServerParameters
        from mcp.client.stdio import stdio_client

        async def check():
            params = StdioServerParameters(command=sys.executable, args=[str(SERVER)])
            async with stdio_client(params) as (reader, writer):
                async with ClientSession(reader, writer) as client:
                    await client.initialize()
                    result = await client.list_tools()
                    names = {tool.name for tool in result.tools}
                    self.assertEqual(names, {"inspect_robot", "prepare_release", "deploy_robot"})

        asyncio.run(check())

    def test_deployment_rejects_a_different_robot_before_transferring(self):
        self.assertTrue(SERVER.is_file(), "MCP server is missing")
        spec = importlib.util.spec_from_file_location("fleet_mcp_server", SERVER)
        server = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(server)
        with tempfile.TemporaryDirectory() as directory:
            bundle = Path(directory)
            (bundle / "manifest.json").write_text(json.dumps({"git_sha": "a" * 40}))
            with patch.object(server, "inspect_robot", return_value={"hostname": "iir-2"}):
                with patch.object(server, "_run") as run:
                    with self.assertRaisesRegex(ValueError, "iir-2"):
                        server.deploy_robot("192.0.2.1", "operator", "iir-1", str(bundle))
                    run.assert_not_called()


if __name__ == "__main__":
    unittest.main()

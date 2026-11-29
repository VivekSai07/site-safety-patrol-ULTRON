"""Static checks of the robot bring-up (scripts/robot, deploy/robot): no robot, ssh or docker needed."""
import importlib.util
import re
import shutil
import subprocess
import unittest
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
ROBOT = REPO / "deploy" / "robot"
SCRIPTS = [REPO / "scripts" / "robot", ROBOT / "remote.sh", ROBOT / "relay-entry.sh"]


def load_requirements():
    spec = importlib.util.spec_from_file_location("robot_requirements", ROBOT / "requirements.py")
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
    except ModuleNotFoundError as error:  # no TOML reader in this interpreter (Python 3.10 without pip)
        raise unittest.SkipTest(str(error))
    return module


class RobotBringup(unittest.TestCase):
    def test_scripts_parse(self):
        bash = shutil.which("bash")
        if not bash:
            self.skipTest("no bash")
        for script in SCRIPTS:
            result = subprocess.run([bash, "-n", str(script)], capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, f"{script.name}: {result.stderr}")

    def test_every_compose_variable_is_exported_by_remote_sh(self):
        used = set(re.findall(r"\$\{([A-Z_]+)\}", (ROBOT / "compose.yaml").read_text()))
        export = re.search(r"\n\s+export (APP_DIR[^\n]*\\\n(?:[^\n]*\\\n)*[^\n]*)", (ROBOT / "remote.sh").read_text())
        exported = set(export.group(1).replace("\\", " ").split())
        self.assertEqual(used - exported, set())

    def test_nothing_that_can_move_the_robot_is_started(self):
        compose = (ROBOT / "compose.yaml").read_text()
        commands = "\n".join(line for line in compose.splitlines() if not line.lstrip().startswith("#"))
        self.assertIn("--navigator passive", commands)
        for forbidden in ("--goals", "b2_motion_bridge", "dashboard_bridge", "cmd_vel", "--navigator dashboard",
                          "--navigator contract"):
            self.assertNotIn(forbidden, commands)

    def test_kill_protects_drivers_and_robot_control(self):
        text = (ROBOT / "remote.sh").read_text()
        drivers = re.search(r"^DRIVERS='([^']*)'", text, re.M).group(1)
        protected = re.search(r'^PROTECTED="\$DRIVERS\|([^"]*)"', text, re.M).group(1)
        pattern = re.compile(drivers + "|" + protected)
        for command in ("/home/icom/RoboTUNN/install/lib/realsense2_camera/realsense2_camera_node --ros-args",
                        "/home/icom/RoboTUNN/install/lib/rslidar_sdk/rslidar_sdk_node", "xsens_mti_node",
                        "python3 scripts/b2_motion_bridge.py", "ros2 launch nav2_bringup navigation_launch.py",
                        "/usr/sbin/sshd -D", "/usr/bin/dockerd -H fd://"):
            self.assertTrue(pattern.search(command), command)
        for command in ("python -m ultron.dashboard --port 8010", "ros2 topic hz /camera_depth/head/color/image_raw",
                        "ollama serve"):
            self.assertFalse(pattern.search(command), command)

    def test_requirements_come_from_pyproject_extras(self):
        requirements = load_requirements().requirements(REPO / "pyproject.toml",
                                                        ["protocol", "dashboard", "bags", "detector"])
        names = {re.split(r"[ <>=@]", r, maxsplit=1)[0] for r in requirements}
        self.assertTrue({"ultralytics", "fastapi", "rosbags", "kiss-icp", "clip", "lap"} <= names)
        self.assertEqual(len(requirements), len(set(requirements)))
        with self.assertRaises(SystemExit):
            load_requirements().requirements(REPO / "pyproject.toml", ["no-such-extra"])

    def test_settings_file_is_ignored_and_example_has_no_key(self):
        self.assertIn("/deploy/robot/robot.env", (REPO / ".gitignore").read_text().split())
        example = (ROBOT / "robot.env.example").read_text()
        self.assertIn("\nOPENAI_API_KEY=\n", example)
        self.assertIn("\nROBOT_SSH=b2\n", example)

    def test_key_is_never_written_on_the_robot(self):
        compose = (ROBOT / "compose.yaml").read_text()
        self.assertNotIn("env_file", compose)
        self.assertIn("\n      - OPENAI_API_KEY\n", compose)  # passed through from the start command's environment
        remote = (ROBOT / "remote.sh").read_text()
        self.assertIn("SECRET=' OPENAI_API_KEY '", remote)
        self.assertIn('case "$SECRET" in *" $name "*) continue ;; esac', remote)  # save_run skips it
        self.assertNotIn("robot.env", (REPO / "scripts" / "robot").read_text().split("settings_lines()")[0].split("sync_code()")[1])

    def test_relay_measures_cyclonedds_first(self):
        entry = (ROBOT / "relay-entry.sh").read_text()
        self.assertIn('modes="${ULTRON_DDS:-cyclone shm udp}"', entry)


if __name__ == "__main__":
    unittest.main()

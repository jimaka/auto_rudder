"""Launch selection tests, without starting Docker or a ROS Master."""
from contextlib import redirect_stderr
import io
from pathlib import Path
import sys
import tarfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parents[1] / "ros1_trial_ui"
sys.path.insert(0, str(HERE))

import bridge_docker
import ros1_bridge


class BridgeLaunchTest(unittest.TestCase):
    def test_working_local_ros_stays_local(self):
        with patch.object(ros1_bridge, "check_runtime"), patch.object(ros1_bridge, "run") as run, \
                patch("os.execv") as switch:
            self.assertEqual(ros1_bridge.main([]), 0)
        switch.assert_not_called()
        self.assertEqual(run.call_args.args[0].bind, "127.0.0.1")

    def test_missing_twisted_uses_container_before_starting_master(self):
        with patch.dict(sys.modules, {"twisted.internet": None}), \
                patch("shutil.which", return_value="/usr/bin/docker"), \
                patch("os.execv", side_effect=SystemExit) as switch, \
                patch.object(ros1_bridge, "run") as run, redirect_stderr(io.StringIO()):
            flags = ["--port", "8081", "--no-ui", "--no-browser", "--fast"]
            with self.assertRaises(SystemExit):
                ros1_bridge.main(flags)
        switch.assert_called_once_with(sys.executable,
            [sys.executable, str(HERE / "bridge_docker.py"), *flags])
        run.assert_not_called()

    def test_no_fallback_for_monitor_host_paths_or_docker_child(self):
        for flags in (["--monitor"], ["--output", "/tmp/host"], ["--bind", "172.17.0.2"]):
            with self.subTest(flags=flags), patch.object(ros1_bridge, "check_runtime",
                    side_effect=ImportError("twisted")), patch("os.execv") as switch, \
                    patch.object(ros1_bridge, "run") as run, redirect_stderr(io.StringIO()) as err:
                self.assertEqual(ros1_bridge.main(flags), 1)
                self.assertIn("twisted", err.getvalue())
                switch.assert_not_called()
                run.assert_not_called()

    def test_missing_docker_reports_both_dependencies(self):
        with patch.object(ros1_bridge, "check_runtime", side_effect=ImportError("rospy")), \
                patch("shutil.which", return_value=None), redirect_stderr(io.StringIO()) as err:
            self.assertEqual(ros1_bridge.main([]), 1)
        self.assertIn("rospy", err.getvalue())
        self.assertIn("Docker", err.getvalue())

    def test_container_uses_current_ui_and_browser_sources(self):
        with tarfile.open(fileobj=io.BytesIO(bridge_docker.package())) as archive:
            for name in ("bridge.sh", "bridge_ui.py", "app.py", "ros_backend.py",
                         "trim_panel.py", "straight_trim.py", "sequence_params_sim.json",
                         *("animation/" + asset for asset in ros1_bridge.ASSETS)):
                with self.subTest(name=name):
                    self.assertEqual(archive.extractfile(name).read(), (HERE / name).read_bytes())


if __name__ == "__main__":
    unittest.main()

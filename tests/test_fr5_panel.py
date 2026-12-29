"""Exercise the real GUI, ROS image and command paths without a physical display."""

import json
import os
from pathlib import Path
import tempfile
import time
import unittest


@unittest.skipUnless(os.getenv("FR5_PANEL_TEST") == "1", "Requires PySide6, ROS 2, MoveIt and YOLO")
class PanelTests(unittest.TestCase):
    def test_controls_and_export(self):
        from unittest.mock import patch
        from sorting.fr5_panel import Panel, QApplication, rclpy

        with patch.dict(os.environ, ROS_DOMAIN_ID="63", ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
                        QT_QPA_PLATFORM="offscreen"):
            app = QApplication.instance() or QApplication([])
            rclpy.init(args=[])
            node = rclpy.create_node("test_panel", namespace="/fr5")
            panel = Panel(node, os.getenv("FR5_DEVICE", "cpu"), 63)

            def wait(condition, timeout=60):
                deadline = time.monotonic()+timeout
                while not condition():
                    app.processEvents()
                    time.sleep(.01)
                    if not panel.running() or time.monotonic() > deadline:
                        self.fail(panel.footer.text()+"\n"+panel.log_path.read_text()[-1000:])

            try:
                panel.show()
                panel.start.click()
                wait(lambda: len(panel.images) == 3 and panel.point_count
                     and panel.last.get("simulation_seconds", 0) > .6)
                panel.pause.click()
                wait(lambda: panel.last["paused"])
                stamp = panel.last["simulation_seconds"]
                heartbeat = panel.last_seen
                wait(lambda: panel.last_seen > heartbeat)
                self.assertEqual(panel.last["simulation_seconds"], stamp)
                panel.pause.click()
                wait(lambda: not panel.last["paused"])
                panel.reverse.click()
                wait(lambda: panel.last["belt"]["direction"] == -1)
                panel.stop.click()
                wait(lambda: panel.last["estopped"])
                self.assertFalse(panel.pause.isEnabled())
                panel.reset.click()
                wait(lambda: panel.last["run_no"] == 2)
                panel.source.setCurrentIndex(1)
                wait(lambda: panel.last["moveit"]["replans"] == 1)
                self.assertFalse(panel.sensor.pixmap().isNull())
                # Reset with the guard still present in MoveIt's planning scene.
                panel.reset.click()
                wait(lambda: panel.last["run_no"] == 3)
                panel.source.setCurrentIndex(0)
                wait(lambda: panel.last["finished"], 180)
                self.assertTrue(panel.last["complete"])
                self.assertEqual(panel.last["moveit"]["gate_contacts"], 0)
                self.assertGreater(max(row[-1] for row in panel.samples), 0.)
                with tempfile.TemporaryDirectory() as tmp, patch("sorting.fr5_panel.ROOT", Path(tmp)):
                    root = panel.export_run()
                    self.assertTrue(json.loads((root/"report.json").read_text())["complete"])
                    self.assertEqual(len((root/"motion.csv").read_text().splitlines()), len(panel.samples)+1)
                    self.assertGreater((root/"panel.png").stat().st_size, 1000)
            finally:
                panel.close()
                node.destroy_node()
                rclpy.try_shutdown()

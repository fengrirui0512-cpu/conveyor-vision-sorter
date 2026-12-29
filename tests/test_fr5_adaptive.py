"""Independent grading, continuous sorting and sensor regressions."""

from dataclasses import replace
import importlib.util
from pathlib import Path
import unittest

READY = (Path(__file__).resolve().parents[1]/".runtime/fr5/scene.xml").is_file() and importlib.util.find_spec("mujoco")


@unittest.skipUnless(READY, "Prepare the MuJoCo FR5 model")
class ScoringTests(unittest.TestCase):
    def test_mislabelling_does_not_prevent_a_physical_grip(self):
        from sorting.fr5_sorting import SortingSimulation, run

        sim = SortingSimulation(count=2, static=True, grasp_mode="contact")
        update = sim.tracker.update

        def swap(detections, stamp, epoch):
            changed = [replace(d, label={"apple": "orange", "orange": "apple"}[d.label])
                       for d in detections]
            update(changed, stamp, epoch)
            return changed

        sim.tracker.update = swap
        report = run(sim, 35)
        scores = report["metrics"]
        self.assertTrue(report["finished"])
        self.assertFalse(report["complete"])
        self.assertEqual(scores["grasp"]["lift_rate"], 1)
        self.assertEqual(scores["perception"]["classification_accuracy"], 0)
        self.assertEqual(scores["sorting"]["wrong_bin"], 2)
        self.assertEqual(scores["sorting"]["correct"], 0)
        self.assertEqual(report["missed_picks"], 0)
        self.assertTrue(all(i["label"] != i["actual_bin"] for i in report["items"]))

    def test_handoff_reacquires_before_descending_and_returns_home(self):
        from sorting.fr5_sorting import SortingSimulation, run

        sim = SortingSimulation(count=2, static=True, grasp_mode="contact", continuous=True)
        report = run(sim, 30)
        self.assertTrue(report["complete"])
        self.assertEqual(report["handoffs"], 1)
        self.assertAlmostEqual(sum(report["stage_seconds"].values()), report["simulation_seconds"], 3)
        stages = [e["stage"] for e in report["events"] if e["stage"] == e["message"]]
        i = stages.index("handoff")
        self.assertEqual(stages[i:i+4], ["handoff", "idle", "approach", "descend"])
        self.assertEqual(stages[-2:], ["return", "idle"])
        sim.reset()
        self.assertTrue(sim.continuous)
        self.assertEqual(sim.handoffs, 0)

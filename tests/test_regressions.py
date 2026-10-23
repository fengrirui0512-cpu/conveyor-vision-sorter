"""Regression cases from the offline review; no device connections."""

import math
import unittest

from sorting.belt import BeltController
from sorting.simulation import Simulation
from sorting.tracking import Tracker


class StartupProtectionTests(unittest.TestCase):
    def test_start_cannot_drive_toward_an_obstructed_endpoint(self):
        for direction in (-1, 1):
            with self.subTest(direction=direction):
                belt = BeltController()
                inputs = {"front": direction == 1, "rear": direction == -1}
                belt.tick(0.1, **inputs)
                belt.tick(0.14, **inputs)
                with self.assertRaises(RuntimeError):
                    belt.start(direction, 0.15)
                self.assertEqual(belt.outputs, (False, False))
                belt.start(-direction, 0.16)
                self.assertEqual(belt.direction, -direction)


class TimestampTests(unittest.TestCase):
    def test_invalid_empty_frame_does_not_poison_tracker_clock(self):
        for stamp in (math.nan, math.inf, -math.inf):
            tracker = Tracker()
            with self.subTest(stamp=stamp), self.assertRaises(ValueError):
                tracker.update([], stamp, 1)
            self.assertEqual(tracker.last_stamp, -math.inf)


class ScenarioRegressionTests(unittest.TestCase):
    def test_supported_scene_matrix(self):
        """200 deterministic scenes cover density and both speed extremes."""
        for seed in range(10):
            for count in (2, 8, 12, 16):
                for speed in (1, 40, 70, 120, 150):
                    with self.subTest(seed=seed, count=count, speed=speed):
                        sim = Simulation(seed, count, speed)
                        expected = {label: sum(f.label == label for f in sim.fruits)
                                    for label in ("apple", "orange", "other")}
                        for _ in range(12000):
                            sim.step()
                            if sim.complete:
                                break
                        self.assertTrue(sim.complete, sim.report())
                        self.assertEqual(sim.counts, {label: expected[label]
                                                    for label in ("apple", "orange")})
                        self.assertEqual(len(sim.fruits), expected["other"])
                        self.assertEqual(sim.missed, 0)
                        self.assertTrue(all(p["belt_direction"] in (-1, 1)
                                            for p in sim.pick_log))

    def test_dense_fast_scenes_finish_without_stopping_for_picks(self):
        for seed, count, speed in ((7, 16, 150), (12, 14, 150), (0, 16, 150), (7, 16, 120)):
            with self.subTest(seed=seed, count=count, speed=speed):
                sim = Simulation(seed, count, speed)
                expected = {label: sum(f.label == label for f in sim.fruits)
                            for label in ("apple", "orange", "other")}
                for _ in range(12000):
                    sim.step()
                    if sim.complete:
                        break
                self.assertEqual(sim.counts["apple"], expected["apple"])
                self.assertEqual(sim.counts["orange"], expected["orange"])
                self.assertEqual(len(sim.fruits), expected["other"])
                self.assertTrue(sim.complete)
                self.assertTrue(all(p["belt_direction"] in (-1, 1) for p in sim.pick_log))
                self.assertEqual(sim.missed, 0)

    def test_completion_requires_arm_return(self):
        sim = Simulation()
        sim.fruits = [fruit for fruit in sim.fruits if fruit.label == "other"]
        sim.phase = "retract"
        self.assertFalse(sim.complete)
        sim.phase = "idle"
        self.assertTrue(sim.complete)


if __name__ == "__main__":
    unittest.main()

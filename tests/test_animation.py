"""Rendering geometry and playback state regression checks."""

import unittest

from sorting.animation import AnimationPlayer, SceneRenderer
from sorting.simulation import Simulation


class PlaybackTests(unittest.TestCase):
    def test_restart_resumes_a_paused_scene_without_old_time_debt(self):
        player = AnimationPlayer(7, 12, 70)
        player.toggle_pause()
        player.advance(0.1)
        self.assertEqual(player.sim.time, 0)
        old_sim = player.sim
        player.reset()
        self.assertIsNot(player.sim, old_sim)
        self.assertFalse(player.paused)
        player.advance(0.03)
        self.assertAlmostEqual(player.sim.time, 0.03)

    def test_shuffle_changes_seed_and_preserves_displayed_playback_rate(self):
        player = AnimationPlayer(7, 12, 70)
        player.toggle_rate()
        player.reset(new_seed=True)
        self.assertEqual(player.seed, 8)
        self.assertEqual(player.multiplier, 2)
        player.advance(0.05)
        self.assertAlmostEqual(player.sim.time, 0.1)

    def test_estop_keeps_objects_and_arm_still(self):
        player = AnimationPlayer(7, 12, 70)
        player.advance(0.1)
        before = ([(f.x, f.y) for f in player.sim.fruits], player.sim.arm_xy)
        player.estop()
        player.advance(0.1)
        self.assertEqual(before, ([(f.x, f.y) for f in player.sim.fruits], player.sim.arm_xy))


class ArmGeometryTests(unittest.TestCase):
    def test_full_belt_and_box_envelope_fits_scene(self):
        sim = Simulation()
        for x in (50, 300, 500, 700, 950):
            for y in (80, 220, 365, 470):
                for z in (22, 120):
                    sim.arm_xy, sim.arm_z = (x, y), z
                    for px, py in SceneRenderer.arm_geometry(sim):
                        self.assertTrue(90 <= px <= 870)
                        self.assertTrue(200 <= py <= 680)

    def test_entire_default_cycle_stays_inside_scene_with_joint_margin(self):
        sim = Simulation()
        for index in range(6000):
            sim.step()
            if index % 4 == 0:
                base, elbow, tool = SceneRenderer.arm_geometry(sim)
                for x, y in (base, elbow, tool):
                    self.assertTrue(90 <= x <= 870, (sim.time, sim.phase, x, y))
                    self.assertTrue(200 <= y <= 680, (sim.time, sim.phase, x, y))
            if sim.complete:
                break
        self.assertTrue(sim.complete)


if __name__ == "__main__":
    unittest.main()

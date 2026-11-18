import math
import unittest
from unittest.mock import Mock

from sorting.belt import BeltController, Mode
from sorting.devices import DeviceError, FairinoArm, RobotHTTP
from sorting.simulation import Simulation
from sorting.tracking import Detection, InterceptPlanner, PickPlan, Tracker


class ConveyorTests(unittest.TestCase):
    def setUp(self):
        self.belt = BeltController()
        self.belt.start(1, 0.0)

    def trigger_front(self):
        self.belt.tick(0.1, front=True)
        self.belt.tick(0.14, front=True)

    def test_sensor_reverses_once_after_dead_time(self):
        self.trigger_front()
        self.assertEqual(self.belt.mode, Mode.REVERSING)
        self.assertEqual(self.belt.outputs, (False, False))
        self.belt.tick(0.3, front=True)
        self.assertEqual(self.belt.direction, 0)
        self.belt.tick(0.45, front=True)
        self.assertEqual(self.belt.direction, -1)
        for index in range(50):
            self.belt.tick(0.46+index*0.01, front=True)
        self.assertEqual(self.belt.reversals, 1)

    def test_sensor_bounce_does_not_reverse(self):
        for index in range(20):
            self.belt.tick(index*0.01, front=bool(index % 2))
        self.assertEqual(self.belt.direction, 1)

    def test_rear_sensor_does_not_reverse_forward_motion(self):
        self.belt.tick(0.1, rear=True)
        self.belt.tick(0.14, rear=True)
        self.assertEqual(self.belt.direction, 1)

    def test_both_sensors_fault_and_outputs_are_off(self):
        self.belt.tick(0.1, front=True, rear=True)
        self.belt.tick(0.14, front=True, rear=True)
        self.assertEqual(self.belt.mode, Mode.FAULT)
        self.assertEqual(self.belt.outputs, (False, False))

    def test_stop_during_reversal_does_not_restart(self):
        self.trigger_front()
        self.belt.stop()
        self.belt.tick(2.0)
        self.assertEqual(self.belt.mode, Mode.STOPPED)

    def test_estop_latches_until_explicit_reset_and_start(self):
        self.belt.tick(0.1, estop=True)
        self.belt.tick(0.2)
        self.assertEqual(self.belt.mode, Mode.ESTOP)
        with self.assertRaises(RuntimeError):
            self.belt.start(1, 0.3)
        self.belt.reset()
        self.assertEqual(self.belt.direction, 0)
        self.belt.start(-1, 0.5)
        self.assertEqual(self.belt.direction, -1)

    def test_physical_stop_overrides_sensor_and_start(self):
        self.belt.tick(0.1, stop=True, front=True)
        self.assertEqual(self.belt.direction, 0)
        with self.assertRaises(RuntimeError):
            self.belt.start(1, 0.2)

    def test_lost_heartbeat_stops_and_does_not_auto_resume(self):
        self.belt.tick(0.1, heartbeat_ok=False)
        self.belt.tick(0.5, heartbeat_ok=True)
        self.assertEqual(self.belt.mode, Mode.STOPPED)

    def test_stop_start_cannot_bypass_reverse_interlock(self):
        self.belt.tick(0.1)
        self.belt.stop()
        self.belt.start(-1, 0.11)
        self.assertEqual(self.belt.outputs, (False, False))
        self.belt.tick(0.42)
        self.assertEqual(self.belt.direction, -1)

    def test_persistent_obstruction_fault(self):
        self.trigger_front()
        self.belt.tick(9.0, front=True)
        self.assertEqual(self.belt.mode, Mode.FAULT)


class TrackingTests(unittest.TestCase):
    def make_tracker(self):
        tracker = Tracker()
        for i in range(8):
            stamp = i*0.04
            tracker.update([Detection("apple", 300+70*stamp, 150, stamp, 0.99)], stamp, 1)
        return tracker

    def test_tracker_estimates_velocity_without_ground_truth_ids(self):
        tracker = self.make_tracker()
        self.assertEqual(len(tracker.tracks), 1)
        track = next(iter(tracker.tracks.values()))
        self.assertAlmostEqual(track.vx, 70, delta=2)

    def test_epoch_change_invalidates_plan(self):
        tracker = self.make_tracker()
        planner = InterceptPlanner()
        plan = planner.choose(tracker.tracks, 0.30, 1, (500, 350))
        self.assertIsNotNone(plan)
        self.assertFalse(planner.valid(plan, tracker.tracks, 0.31, 2))

    def test_stale_tracks_and_other_objects_are_not_selected(self):
        tracker = self.make_tracker()
        planner = InterceptPlanner()
        self.assertIsNone(planner.choose(tracker.tracks, 0.8, 1, (500, 350)))
        for track in tracker.tracks.values():
            track.label = "other"
        self.assertIsNone(planner.choose(tracker.tracks, 0.30, 1, (500, 350)))

    def test_out_of_order_frame_is_ignored(self):
        tracker = self.make_tracker()
        track = next(iter(tracker.tracks.values()))
        previous = track.x
        tracker.update([Detection("apple", -100, 150, 0.1)], 0.1, 1)
        self.assertEqual(track.x, previous)

    def test_nan_detection_rejected(self):
        tracker = Tracker()
        with self.assertRaises(ValueError):
            tracker.update([Detection("apple", math.nan, 1, 1)], 1, 1)

    def test_detection_stamp_must_match_frame_stamp(self):
        tracker = Tracker()
        with self.assertRaises(ValueError):
            tracker.update([Detection("apple", 100, 150, 0.05)], 0.04, 1)
        self.assertEqual(tracker.last_stamp, -math.inf)

    def test_nonfinite_confidence_is_rejected(self):
        tracker = Tracker()
        with self.assertRaises(ValueError):
            tracker.update([Detection("apple", 100, 150, 0.04, math.inf)], 0.04, 1)

    def test_valid_rejects_low_confidence_wrong_label_and_deviation(self):
        tracker = self.make_tracker()
        track = next(iter(tracker.tracks.values()))
        planner = InterceptPlanner()
        px, py = track.predict(track.stamp)
        good = PickPlan(track.id, track.label, px, py, track.stamp, 1)
        self.assertTrue(planner.valid(good, tracker.tracks, 0.30, 1))
        # Low confidence must fail validation even at the exact contact point.
        track.confidence = 0.5
        self.assertFalse(planner.valid(good, tracker.tracks, 0.30, 1))
        track.confidence = 0.99
        wrong_label = PickPlan(track.id, "orange", px, py, track.stamp, 1)
        self.assertFalse(planner.valid(wrong_label, tracker.tracks, 0.30, 1))
        deviation = PickPlan(track.id, track.label, px+100, py, track.stamp, 1)
        self.assertFalse(planner.valid(deviation, tracker.tracks, 0.30, 1))

    def test_approach_target_requires_fresh_observations(self):
        tracker = self.make_tracker()
        planner = InterceptPlanner()
        self.assertIsNone(planner.select_approach_target(tracker.tracks, 0.5, (500, 350)))


class AdapterTests(unittest.TestCase):
    def test_http_checks_nested_motion_completion(self):
        robot = RobotHTTP("http://localhost")
        robot.request = Mock(return_value={"move_accepted": True,
                                           "verification": {"success": False}})
        with self.assertRaises(DeviceError):
            robot.move([0]*6, 10)

    def test_http_speed_100_cannot_become_zero_in_original_server(self):
        robot = RobotHTTP("http://localhost")
        robot.request = Mock()
        with self.assertRaises(ValueError):
            robot.move([0]*6, 100)
        robot.request.assert_not_called()

    def test_http_does_not_claim_servo_support(self):
        with self.assertRaises(DeviceError):
            RobotHTTP("http://localhost").require_dynamic_control()

    def test_python_sdk_servo_signature_and_error_handling(self):
        rpc = Mock()
        rpc.ServoMoveStart.return_value = 0
        rpc.ServoCart.return_value = 0
        rpc.StopMotion.return_value = 0
        arm = FairinoArm("not-connected", rpc=rpc)
        arm.servo_start()
        arm.servo([1, 2, 3, 4, 5, 6])
        rpc.ServoCart.assert_called_once_with(0, [1, 2, 3, 4, 5, 6], [0.0]*4, cmdT=0.008)
        rpc.ServoCart.return_value = 42
        with self.assertRaises(DeviceError):
            arm.servo([1, 2, 3, 4, 5, 6])
        arm.stop()
        rpc.StopMotion.assert_called_once()


class SimulationTests(unittest.TestCase):
    def test_full_length_reach_sorts_all_fruit_and_preserves_unknowns(self):
        sim = Simulation(seed=7)
        initial = {label: sum(f.label == label for f in sim.fruits)
                   for label in ("apple", "orange", "other")}
        for _ in range(12000):
            sim.step()
            self.assertFalse(all(sim.belt.outputs))
            self.assertTrue(all(0 <= f.x <= 1000 for f in sim.fruits))
        self.assertEqual(sim.counts["apple"], initial["apple"])
        self.assertEqual(sim.counts["orange"], initial["orange"])
        self.assertEqual(len(sim.fruits), initial["other"])
        self.assertTrue(sim.belt.reversals > 0)
        self.assertTrue(all(p["belt_direction"] in (-1, 1) for p in sim.pick_log))

    def test_reversal_cancels_an_unfinished_pick(self):
        sim = Simulation(seed=7)
        for _ in range(500):
            sim.step()
            if sim.plan is not None:
                break
        self.assertIsNotNone(sim.plan)
        old = sim.cancelled
        sim.belt.start(-sim.belt.direction, sim.time)
        sim.step()
        self.assertEqual(sim.cancelled, old+1)
        self.assertIsNone(sim.plan)


if __name__ == "__main__":
    unittest.main()

"""Thread-safe coordination for the user's existing Python demo entrypoints.

The camera worker calls update_detections; a separate 10 Hz conveyor worker
calls update_belt; one robot worker calls run_one. No network operation is
performed under the snapshot lock.
"""

import copy
import threading
import time
from typing import Callable

from .servo import DynamicPickCycle, PickCancelled, Snapshot
from .tracking import Detection, InterceptPlanner, Tracker


class SortSupervisor:
    def __init__(self, arm, planner: InterceptPlanner,
                 cycle_factory: Callable[[str, Callable[[], Snapshot]], DynamicPickCycle],
                 routes: dict[str, tuple[list[list[float]], int]],
                 recover_empty: Callable[[], None], stop_system: Callable[[], None]):
        self.arm, self.planner, self.cycle_factory = arm, planner, cycle_factory
        self.routes, self.recover_empty, self.stop_system = routes, recover_empty, stop_system
        if set(routes) != {"apple", "orange"}:
            raise ValueError("separate apple and orange routes required")
        self.tracker = Tracker()
        self.lock = threading.Lock()
        self.belt = {"mode": "stopped", "epoch": -1}
        self.belt_received_at = 0.0
        self.reserved_id: int | None = None
        self.counts = {"apple": 0, "orange": 0}
        self.requires_recovery = False

    def update_belt(self, status: dict, received_at: float | None = None) -> None:
        if status.get("mode") not in ("stopped", "forward", "reverse", "reversing", "fault", "estop"):
            raise ValueError("unknown conveyor state")
        if type(status.get("epoch")) is not int:
            raise ValueError("missing conveyor motion epoch")
        with self.lock:
            self.belt = status.copy()
            self.belt_received_at = time.monotonic() if received_at is None else received_at

    def capture_epoch(self) -> int:
        with self.lock:
            return self.belt["epoch"]

    def update_detections(self, detections: list[Detection], capture_stamp: float,
                          capture_epoch: int) -> bool:
        now = time.monotonic()
        if not 0 <= now-capture_stamp <= self.planner.max_age:
            return False
        with self.lock:
            if (capture_epoch != self.belt["epoch"]
                    or self.belt["mode"] not in ("forward", "reverse")):
                return False
            self.tracker.update(detections, capture_stamp, capture_epoch)
        return True

    def snapshot(self) -> Snapshot:
        with self.lock:
            return Snapshot(self.belt["epoch"], self.belt["mode"], self.belt_received_at,
                            copy.copy(self.tracker.tracks.get(self.reserved_id)))

    def run_one(self) -> dict:
        """Select and execute one job; call only from the single robot worker.

        Recovery must be the user's calibrated empty-jaw retreat procedure.
        A possible/confirmed held object faults the system instead of releasing.
        """
        if self.requires_recovery:
            raise RuntimeError("system recovery required before dispatch")
        with self.lock:
            belt = self.belt.copy()
            received = self.belt_received_at
            tracks = copy.deepcopy(self.tracker.tracks)
        if (belt["mode"] not in ("forward", "reverse")
                or time.monotonic()-received > 0.2):
            return {"status": "waiting_for_belt"}
        pose = self.arm.pose()
        plan = self.planner.choose(tracks, time.monotonic(), belt["epoch"], tuple(pose[:2]))
        if plan is None:
            return {"status": "waiting_for_target"}
        with self.lock:
            self.reserved_id = plan.track_id
        cycle = None
        try:
            cycle = self.cycle_factory(plan.label, self.snapshot)
            route, release_index = self.routes[plan.label]
            result = cycle.execute(plan.track_id, plan.label, plan.epoch, route, release_index)
            with self.lock:
                self.tracker.tracks.pop(plan.track_id, None)
                self.counts[plan.label] += 1
            return {"status": "sorted", **result}
        except PickCancelled as exc:
            state = self.snapshot()
            if (cycle is None or cycle.carrying
                    or state.belt_mode not in ("forward", "reverse", "reversing")
                    or time.monotonic()-state.belt_received_at > 0.2
                    or str(exc) != "belt motion epoch changed"):
                self.requires_recovery = True
                self.stop_system()
                raise
            # Driver has already stopped. The user's validated empty-jaw
            # retreat can run independently of conveyor direction changes.
            try:
                self.recover_empty()
            except BaseException:
                self.requires_recovery = True
                self.stop_system()
                raise
            with self.lock:
                self.tracker.tracks.clear()
            return {"status": "cancelled_and_retracted", "reason": str(exc)}
        except BaseException:
            self.requires_recovery = True
            self.stop_system()
            raise
        finally:
            with self.lock:
                self.reserved_id = None
            if cycle is not None:
                cycle.close()

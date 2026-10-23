"""Deterministic offline demonstration; never connects real devices."""

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import random

from .belt import BeltController, Mode
from .tracking import Detection, InterceptPlanner, PickPlan, Tracker


@dataclass
class Fruit:
    id: int
    label: str
    x: float
    y: float


class Simulation:
    """Synthetic camera detections include latency/noise, but no neural inference.

    Positions use an illustrative mm frame. The arm has ideal kinematics and
    grasp feedback; neither physical dynamics nor grasp success is validated.
    """

    def __init__(self, seed: int = 7, count: int = 12, speed: float = 70):
        if not 2 <= count <= 16 or not 0 < speed <= 150:
            raise ValueError("count must be 2..16 and speed must be 0..150")
        self.random = random.Random(seed)
        self.time = 0.0
        self.speed = speed
        self.belt = BeltController()
        self.tracker = Tracker()
        # User's arm covers the entire small belt, including both endpoint areas.
        self.planner = InterceptPlanner(xmin=50, xmax=950)
        labels = ["apple", "orange"] + [self.random.choice(
            ["apple", "orange", "other"]) for _ in range(count-2)]
        self.random.shuffle(labels)
        cells = [(100+i*110, y) for i in range(8) for y in (105, 195)]
        self.random.shuffle(cells)
        self.fruits = [Fruit(i, label, cells[i][0]+self.random.uniform(-10, 10),
                             cells[i][1]+self.random.uniform(-8, 8))
                       for i, label in enumerate(labels)]
        self.belt.start(1, 0.0)
        self.camera_at = 0.0
        self.frames: deque[tuple[float, int, list[Detection]]] = deque()
        self.plan: PickPlan | None = None
        self.target_id: int | None = None
        self.target_label: str | None = None
        self.descent_seconds = 0.26
        self.reversal_margin = 0.08
        self.replans = 0
        self.arm_xy = (500.0, 365.0)
        self.arm_start = self.arm_xy
        self.phase = "idle"
        self.phase_at = 0.0
        self.held: Fruit | None = None
        self.counts = {"apple": 0, "orange": 0}
        self.cancelled = 0
        self.missed = 0
        self.pick_log: list[dict] = []
        self.events: list[tuple[float, str]] = [(0.0, "随机布置苹果、橙子与杂物，启动传送带")]
        self.sorted_items: list[str] = []
        self.arm_z = 120.0
        self.belt_offset = 0.0
        self.grasp_velocity = 0.0

    def log(self, message: str) -> None:
        self.events.append((self.time, message))
        self.events = self.events[-20:]

    @property
    def complete(self) -> bool:
        return (not any(f.label != "other" for f in self.fruits)
                and self.held is None and self.phase == "idle")

    def _cancel_pick(self, message: str) -> None:
        self.plan = None
        self.target_id = None
        self.target_label = None
        self.cancelled += 1
        self.phase, self.phase_at = "retract", self.time
        self.arm_start = self.arm_xy
        self.log(message)

    def _reversal_horizon(self) -> float:
        """Estimate the next endpoint arrival from all recent detections.

        Includes unknown objects; never reads ground-truth fruit identities.
        A configured belt speed supplies the conservative common motion rate.
        """
        horizons = []
        for track in self.tracker.tracks.values():
            if not 0 <= self.time-track.stamp <= self.planner.max_age:
                continue
            x, _ = track.predict(self.time)
            remaining = 950-x if self.belt.direction == 1 else x-50
            horizons.append(max(0.0, remaining/self.speed))
        return min(horizons, default=0.0)

    def _approach(self, dt: float) -> None:
        track = self.tracker.tracks.get(self.target_id)
        if (track is None or track.label != self.target_label
                or self.time-track.stamp > self.tracker.ttl):
            self._cancel_pick("目标丢失，抬起复位后重新选择")
            return
        self.arm_z = min(120.0, self.arm_z+400.0*dt)
        if (not self.belt.direction or self.tracker.epoch != self.belt.epoch
                or not self.planner.eligible(track, self.time)):
            return
        x, y = track.predict(self.time+self.descent_seconds)
        x = max(self.planner.xmin, min(self.planner.xmax, x))
        y = max(self.planner.ymin, min(self.planner.ymax, y))
        distance = math.dist(self.arm_xy, (x, y))
        ratio = min(1.0, self.planner.arm_speed*dt/max(distance, 1e-9))
        self.arm_xy = tuple(a+(b-a)*ratio for a, b in zip(self.arm_xy, (x, y)))
        contact = track.predict(self.time+self.descent_seconds)
        if (math.dist(self.arm_xy, contact) <= 4.0 and self.arm_z >= 119.0
                and self.planner.xmin <= contact[0] <= self.planner.xmax
                and self.planner.ymin <= contact[1] <= self.planner.ymax
                and self._reversal_horizon() >= self.descent_seconds+self.reversal_margin):
            self.plan = PickPlan(track.id, track.label, *contact,
                                 self.time+self.descent_seconds, self.belt.epoch, track.z)
            self.phase, self.phase_at = "intercept", self.time
            self.arm_start = self.arm_xy

    def step(self, dt: float = 0.01) -> None:
        if not 0 < dt <= 0.02:
            raise ValueError("use a fixed timestep <= 20 ms")
        self.time += dt
        t = self.time
        previous_reversals = self.belt.reversals
        self.belt.tick(t, front=any(f.x >= 950 for f in self.fruits),
                       rear=any(f.x <= 50 for f in self.fruits))
        if self.belt.reversals != previous_reversals:
            self.log("右端红外遮挡 → 停驱动、准备反转" if self.belt.pending_direction == -1
                     else "左端红外遮挡 → 停驱动、准备正转")
            if self.phase == "approach":
                self.replans += 1
                self.log("安全高度保留目标，换向后重新估计抓取时机")
        self.belt_offset += self.belt.direction * self.speed * dt
        for fruit in self.fruits:
            fruit.x += self.belt.direction * self.speed * dt
        if t+1e-9 >= self.camera_at:
            self.camera_at += 0.04
            detections = [Detection(f.label, f.x+self.random.gauss(0, 0.25),
                                    f.y+self.random.gauss(0, 0.15), t, 0.98)
                          for f in self.fruits]
            self.frames.append((t, self.belt.epoch, detections))
        while self.frames and self.frames[0][0] <= t - 0.04:
            stamp, epoch, detections = self.frames.popleft()
            if epoch == self.belt.epoch:
                self.tracker.update(detections, stamp, epoch)
        if self.belt.mode in (Mode.ESTOP, Mode.FAULT):
            return
        if self.plan and (not self.belt.direction or not self.planner.valid(
                self.plan, self.tracker.tracks, t, self.belt.epoch)):
            self._cancel_pick("下降期间运动状态改变，取消抓取并抬起复位")
        if self.phase == "idle" and self.belt.direction:
            track = self.planner.select_approach_target(self.tracker.tracks, t, self.arm_xy)
            if track:
                self.target_id, self.target_label = track.id, track.label
                self.phase, self.phase_at = "approach", t
        elif self.phase == "approach":
            self._approach(dt)
        elif self.phase == "intercept" and self.plan:
            duration = self.plan.contact_at - self.phase_at
            q = min(1.0, (t-self.phase_at)/duration)
            self.arm_xy = tuple(a+(b-a)*q for a, b in zip(
                self.arm_start, (self.plan.x, self.plan.y)))
            self.arm_z = 120.0-98.0*q
            if t >= self.plan.contact_at:
                candidates = [(math.dist((f.x, f.y), self.arm_xy), f.id, f)
                              for f in self.fruits if f.label == self.plan.label]
                nearest = min(candidates, default=(math.inf, 0, None))
                if nearest[0] <= 16:
                    fruit = nearest[2]
                    self.fruits.remove(fruit)
                    self.held = fruit
                    self.pick_log.append({"label": fruit.label, "time": round(t, 3),
                                          "belt_direction": self.belt.direction,
                                          "error_mm": round(nearest[0], 3)})
                    self.phase = "lift"
                    self.grasp_velocity = self.belt.direction * self.speed
                    self.log(f"动态抓取{'苹果' if fruit.label == 'apple' else '橙子'}，夹爪闭合并抬升")
                    self.tracker.tracks.pop(self.plan.track_id, None)
                else:
                    self.missed += 1
                    self.phase = "retract"
                self.phase_at = t
                self.arm_start = self.arm_xy
                self.plan = None
                self.target_id = None
                self.target_label = None
        elif self.phase == "lift" and self.held:
            q = min(1.0, (t-self.phase_at)/0.35)
            self.arm_z = 22.0+98.0*q
            self.arm_xy = (self.arm_start[0]+self.grasp_velocity*min(t-self.phase_at, 0.15),
                           self.arm_start[1])
            if q == 1:
                self.phase, self.phase_at = "place", t
                self.arm_start = self.arm_xy
        elif self.phase == "place" and self.held:
            box = (300.0 if self.held.label == "apple" else 700.0, 470.0)
            q = min(1.0, (t-self.phase_at)/0.9)
            self.arm_xy = tuple(a+(b-a)*q for a, b in zip(self.arm_start, box))
            if q == 1:
                self.phase, self.phase_at = "release", t
        elif self.phase == "release" and self.held:
            q = min(1.0, (t-self.phase_at)/0.3)
            self.arm_z = 120.0-70.0*q
            if q == 1:
                label = self.held.label
                self.counts[label] += 1
                self.sorted_items.append(label)
                self.log(f"{'苹果' if label == 'apple' else '橙子'}已放入对应箱子，返回待抓位置")
                self.held = None
                self.phase, self.phase_at = "retract", t
                self.arm_start = self.arm_xy
        elif self.phase == "retract":
            q = min(1.0, (t-self.phase_at)/0.6)
            q = q*q*(3-2*q)
            self.arm_xy = tuple(a+(b-a)*q for a, b in zip(self.arm_start, (500.0, 365.0)))
            self.arm_z += (120.0-self.arm_z)*0.2
            if q == 1:
                self.phase = "idle"
                self.arm_z = 120.0

    def report(self) -> dict:
        return {"simulation_seconds": round(self.time, 2), "sorted": self.counts,
                "remaining": {label: sum(f.label == label for f in self.fruits)
                              for label in ("apple", "orange", "other")},
                "held": self.held.label if self.held else None,
                "reversals": self.belt.reversals, "cancelled_picks": self.cancelled,
                "approach_replans": self.replans, "complete": self.complete,
                "missed_picks": self.missed, "belt": self.belt.status(),
                "moving_pick_count": sum(p["belt_direction"] != 0 for p in self.pick_log),
                "picks": self.pick_log}


def show_gui(seed: int, count: int, speed: float) -> None:
    """Use the same tested player as the primary entrypoint."""
    from .animation import interactive
    interactive(seed, count, speed)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--seconds", type=float, default=120)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--count", type=int, default=12)
    parser.add_argument("--speed", type=float, default=70)
    args = parser.parse_args()
    if args.headless:
        sim = Simulation(args.seed, args.count, args.speed)
        for _ in range(round(args.seconds/0.01)):
            sim.step()
        print(json.dumps(sim.report(), ensure_ascii=False, indent=2))
    else:
        show_gui(args.seed, args.count, args.speed)


if __name__ == "__main__":
    main()

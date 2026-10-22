"""Deterministic offline demonstration; never connects real devices."""

import argparse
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
        self.frames: list[tuple[float, int, list[Detection]]] = []
        self.plan: PickPlan | None = None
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
        self.belt_offset += self.belt.direction * self.speed * dt
        for fruit in self.fruits:
            fruit.x += self.belt.direction * self.speed * dt
        if t >= self.camera_at:
            self.camera_at = t + 0.04
            detections = [Detection(f.label, f.x+self.random.gauss(0, 0.25),
                                    f.y+self.random.gauss(0, 0.15), t, 0.98)
                          for f in self.fruits]
            self.frames.append((t, self.belt.epoch, detections))
        while self.frames and self.frames[0][0] <= t - 0.04:
            stamp, epoch, detections = self.frames.pop(0)
            if epoch == self.belt.epoch:
                self.tracker.update(detections, stamp, epoch)
        if self.belt.mode in (Mode.ESTOP, Mode.FAULT):
            return
        if self.plan and (not self.belt.direction or not self.planner.valid(
                self.plan, self.tracker.tracks, t, self.belt.epoch)):
            self.plan = None
            self.cancelled += 1
            self.phase, self.phase_at = "retract", t
            self.arm_start = self.arm_xy
            self.log("运动状态改变，取消旧抓取预测并抬起复位")
        if self.phase == "idle" and self.belt.direction:
            self.plan = self.planner.choose(self.tracker.tracks, t,
                                            self.belt.epoch, self.arm_xy)
            if self.plan:
                self.phase, self.phase_at = "intercept", t
                self.arm_start = self.arm_xy
        elif self.phase == "intercept" and self.plan:
            duration = self.plan.contact_at - self.phase_at
            q = min(1.0, (t-self.phase_at)/duration)
            self.arm_xy = tuple(a+(b-a)*q for a, b in zip(
                self.arm_start, (self.plan.x, self.plan.y)))
            self.arm_z = 120.0 - 98.0 * max(0.0, (q-0.6)/0.4)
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

    def report(self) -> dict:
        return {"simulation_seconds": round(self.time, 2), "sorted": self.counts,
                "remaining": {label: sum(f.label == label for f in self.fruits)
                              for label in ("apple", "orange", "other")},
                "held": self.held.label if self.held else None,
                "reversals": self.belt.reversals, "cancelled_picks": self.cancelled,
                "missed_picks": self.missed, "belt": self.belt.status(),
                "moving_pick_count": sum(p["belt_direction"] != 0 for p in self.pick_log),
                "picks": self.pick_log}


def show_gui(seed: int, count: int, speed: float) -> None:
    import time
    import tkinter as tk
    sim = Simulation(seed, count, speed)
    root = tk.Tk()
    root.title("Python 动态传送带分拣 · 离线仿真")
    root.configure(bg="#101827")
    canvas = tk.Canvas(root, width=1100, height=650, bg="#101827", highlightthickness=0)
    canvas.pack()
    controls = tk.Frame(root, bg="#101827")
    controls.pack(pady=8)
    colors = {"apple": "#ed5860", "orange": "#ffad42", "other": "#8b9bb0"}

    def start():
        try:
            sim.belt.start(1, sim.time)
        except RuntimeError:
            pass

    def reverse():
        try:
            sim.belt.start(-sim.belt.direction if sim.belt.direction else -1, sim.time)
        except RuntimeError:
            pass

    def estop():
        sim.belt.tick(sim.time, estop=True)

    def reset():
        nonlocal sim
        sim = Simulation(seed, count, speed)

    for title, callback in [("启动", start), ("停止传送带", sim.belt.stop),
                            ("切换方向", reverse), ("急停", estop), ("重置场景", reset)]:
        if title == "停止传送带":
            callback = lambda: sim.belt.stop()
        tk.Button(controls, text=title, command=callback, font=("Microsoft YaHei", 11),
                  padx=18, pady=5).pack(side=tk.LEFT, padx=7)
    previous = time.monotonic()
    accumulator = 0.0

    def draw():
        nonlocal previous, accumulator
        now = time.monotonic()
        accumulator += min(now-previous, 0.1)
        previous = now
        while accumulator >= 0.01:
            sim.step()
            accumulator -= 0.01
        canvas.delete("all")
        canvas.create_text(45, 35, text="动态传送带分拣", fill="white", anchor="w",
                           font=("Microsoft YaHei", 23, "bold"))
        canvas.create_text(45, 76, text="Python 离线仿真 | 合成检测 → 跟踪 → 运动预测 → 抓取 → 分类放置",
                           fill="#aebdd0", anchor="w", font=("Microsoft YaHei", 12))
        canvas.create_rectangle(45, 130, 1055, 370, fill="#28374c", outline="#54677c", width=3)
        for i in range(25):
            x = 50+(i*45 + sim.belt.direction*sim.time*sim.speed) % 1000
            canvas.create_line(x, 140, x, 360, fill="#35465d")
        canvas.create_rectangle(100, 165, 1000, 335, dash=(5, 5), outline="#65c9bd", width=2)
        for x, blocked in [(100, sim.belt.rear.stable), (1000, sim.belt.front.stable)]:
            canvas.create_line(x, 120, x, 380, fill="#f45b69" if blocked else "#5ae0bd", width=3)
        for fruit in sim.fruits:
            x, y = fruit.x+50, fruit.y+100
            canvas.create_oval(x-17, y-17, x+17, y+17, fill=colors[fruit.label], outline="")
            canvas.create_text(x, y-28, text=fruit.label, fill="white", font=("Segoe UI", 9))
        for track in sim.tracker.tracks.values():
            x, y = track.predict(sim.time)
            canvas.create_text(x+50, y+133, text=f"#{track.id} v={track.vx:.0f}", fill="#acc8e8")
        if sim.plan:
            x, y = sim.plan.x+50, sim.plan.y+100
            canvas.create_line(x-12, y, x+12, y, fill="white", width=2)
            canvas.create_line(x, y-12, x, y+12, fill="white", width=2)
        for label, x, title in [("apple", 350, "苹果箱"), ("orange", 750, "橙子箱")]:
            canvas.create_rectangle(x-85, 520, x+85, 620, fill="#263548", outline=colors[label], width=3)
            canvas.create_text(x, 568, text=f"{title}  {sim.counts[label]}", fill="white",
                               font=("Microsoft YaHei", 17, "bold"))
        ax, ay = sim.arm_xy[0]+50, sim.arm_xy[1]+100
        canvas.create_line(550, 480, ax, ay, fill="#d0def0", width=13)
        canvas.create_oval(ax-12, ay-12, ax+12, ay+12, fill="#70b9ff", outline="white", width=2)
        if sim.held:
            canvas.create_oval(ax-10, ay+8, ax+10, ay+28, fill=colors[sim.held.label], outline="")
        text = (f"t={sim.time:.1f}s   {sim.belt.mode.value}   "
                f"反转 {sim.belt.reversals}   取消 {sim.cancelled}   {sim.phase}")
        canvas.create_text(45, 410, text=text, fill="#b9cee6", anchor="w",
                           font=("Microsoft YaHei", 12))
        canvas.create_text(45, 440, text=sim.belt.reason, fill="#86a4c5", anchor="w")
        root.after(16, draw)

    draw()
    root.mainloop()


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

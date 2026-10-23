"""Nonblocking conveyor state machine. All time values are monotonic seconds."""

from dataclasses import dataclass
from enum import Enum
import math


class Mode(str, Enum):
    STOPPED = "stopped"
    FORWARD = "forward"
    REVERSE = "reverse"
    REVERSING = "reversing"
    FAULT = "fault"
    ESTOP = "estop"


@dataclass
class DebouncedInput:
    delay: float
    stable: bool = False
    candidate: bool = False
    changed_at: float = 0.0

    def update(self, value: bool, now: float) -> bool:
        if value != self.candidate:
            self.candidate = value
            self.changed_at = now
        if now - self.changed_at >= self.delay:
            self.stable = self.candidate
        return self.stable


class BeltController:
    """A single owner must call methods; GPIO writes occur in that owner's loop.

    Direction +1 moves toward the F/right sensor, -1 toward R/left.
    epoch invalidates predictions whenever commanded motion changes.
    Dead time is a minimum electrical interlock, not measured standstill.
    """

    def __init__(self, *, debounce: float = 0.03, dead_time: float = 0.3,
                 obstruction_timeout: float = 8.0):
        values = (debounce, dead_time, obstruction_timeout)
        if any(not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError("timing parameters must be positive and finite")
        self.front = DebouncedInput(debounce)
        self.rear = DebouncedInput(debounce)
        self.dead_time = dead_time
        self.obstruction_timeout = obstruction_timeout
        self.mode = Mode.STOPPED
        self.direction = 0
        self.epoch = 0
        self.reversals = 0
        self.reason = "startup"
        self.pending_direction = 0
        self.resume_at = 0.0
        self._blocked_since: list[float | None] = [None, None]
        self._estop_active = False
        self._stop_active = False
        self._now = 0.0
        self._off_at = -math.inf
        self._last_direction = 0

    def _change(self, mode: Mode, direction: int, reason: str) -> None:
        if self.direction and not direction:
            self._off_at = self._now
        if direction:
            self._last_direction = direction
        if (self.mode, self.direction) != (mode, direction):
            self.epoch += 1
        self.mode, self.direction, self.reason = mode, direction, reason

    def stop(self, reason: str = "operator stop") -> None:
        self.pending_direction = 0
        if self.mode not in (Mode.ESTOP, Mode.FAULT):
            self._change(Mode.STOPPED, 0, reason)

    def fault(self, reason: str) -> None:
        self.pending_direction = 0
        self._change(Mode.FAULT, 0, reason)

    def reset(self) -> None:
        if self._estop_active or self._stop_active:
            raise RuntimeError("release stop/estop before reset")
        if self.front.stable or self.rear.stable:
            raise RuntimeError("clear endpoint obstructions before reset")
        self.pending_direction = 0
        self._change(Mode.STOPPED, 0, "reset; explicit start required")

    def start(self, direction: int, now: float) -> None:
        self._now = now
        if type(direction) is not int or direction not in (-1, 1):
            raise ValueError("direction must be integer +1 or -1")
        if self.mode in (Mode.FAULT, Mode.ESTOP):
            raise RuntimeError("reset required")
        if self._estop_active or self._stop_active:
            raise RuntimeError("stop input active")
        if self.front.stable and self.rear.stable:
            raise RuntimeError("both endpoints obstructed")
        if (direction == 1 and self.front.stable) or (direction == -1 and self.rear.stable):
            raise RuntimeError("destination endpoint obstructed; choose the clear direction")
        if self.mode == Mode.REVERSING:
            raise RuntimeError("direction change already in progress")
        if ((self.direction and self.direction != direction)
                or (self._last_direction not in (0, direction)
                    and now - self._off_at < self.dead_time)):
            self._begin_reverse(direction, now, "manual direction change")
        else:
            self._change(Mode.FORWARD if direction == 1 else Mode.REVERSE,
                         direction, "start")

    def _begin_reverse(self, direction: int, now: float, reason: str) -> None:
        self.pending_direction = direction
        self.resume_at = now + self.dead_time
        self.reversals += 1
        self._change(Mode.REVERSING, 0, reason)

    def tick(self, now: float, *, front: bool = False, rear: bool = False,
             estop: bool = False, stop: bool = False,
             heartbeat_ok: bool = True) -> None:
        self._now = now
        f = self.front.update(front, now)
        r = self.rear.update(rear, now)
        self._estop_active, self._stop_active = estop, stop
        # No debounce or motion/network wait is allowed on stop inputs.
        if estop:
            self.pending_direction = 0
            self._change(Mode.ESTOP, 0, "physical estop")
            return
        if self.mode in (Mode.ESTOP, Mode.FAULT):
            return
        if stop:
            self.stop("physical stop")
            return
        if not heartbeat_ok:
            self.stop("controller heartbeat lost")
            return
        if f and r:
            self.fault("both endpoints obstructed")
            return
        for index, blocked in enumerate((f, r)):
            if not blocked:
                self._blocked_since[index] = None
            elif self._blocked_since[index] is None:
                self._blocked_since[index] = now
            elif now - self._blocked_since[index] > self.obstruction_timeout:
                self.fault("endpoint remained obstructed")
                return
        if self.mode == Mode.REVERSING:
            if now >= self.resume_at:
                direction = self.pending_direction
                if (direction == 1 and f) or (direction == -1 and r):
                    self.fault("destination endpoint obstructed during reversal")
                else:
                    self._change(Mode.FORWARD if direction == 1 else Mode.REVERSE,
                                 direction, "reverse interlock complete")
                    self.pending_direction = 0
        elif self.direction == 1 and f:
            self._begin_reverse(-1, now, "front infrared obstructed")
        elif self.direction == -1 and r:
            self._begin_reverse(1, now, "rear infrared obstructed")

    @property
    def outputs(self) -> tuple[bool, bool]:
        return self.direction == 1, self.direction == -1

    def status(self) -> dict:
        return {"mode": self.mode.value, "direction": self.direction,
                "epoch": self.epoch, "reversals": self.reversals,
                "front": self.front.stable, "rear": self.rear.stable,
                "reason": self.reason}

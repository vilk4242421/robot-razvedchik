import asyncio
import logging
import time
from typing import Callable, Optional, Tuple

import config
from motors import BaseMotorDriver

log = logging.getLogger("drive")

COMMANDS = ("forward", "backward", "left", "right", "stop")

SafetyFilter = Callable[[str], str]


class DriveController:
    def __init__(self, motors: BaseMotorDriver):
        self.motors = motors
        self.current = "stop"
        self.changed_at = 0.0
        self._tracks: Optional[Tuple[float, float]] = None
        self._last_command_time = 0.0
        self._filters: list[SafetyFilter] = []
        self._watchdog_task: Optional[asyncio.Task] = None
        self._actions = {
            "forward": motors.move_forward,
            "backward": motors.move_backward,
            "left": motors.turn_left,
            "right": motors.turn_right,
            "stop": motors.stop,
        }
        self.quiet = False
        self._out = (0.0, 0.0)
        self._ramp = None
        now = time.monotonic()
        self._stop_since = now
        self._turn_time = 0.0

    def add_safety_filter(self, f: SafetyFilter) -> None:
        self._filters.append(f)

    def _filtered(self, cmd: str) -> str:
        for f in self._filters:
            cmd = f(cmd)
        return cmd

    def _apply(self, cmd: str, tracks: Optional[Tuple[float, float]] = None) -> None:
        if cmd == "stop":
            tracks = None
        if cmd == self.current and tracks == self._tracks:
            return
        now = time.monotonic()
        if cmd != self.current:
            log.info("Движение: %s -> %s", self.current, cmd)
            if cmd == "stop":
                self._stop_since = now
            self.changed_at = now
        if self.current in ("left", "right") or cmd in ("left", "right"):
            self._turn_time = now
        self._output(cmd, tracks)
        self.current = cmd
        self._tracks = tracks

    def _output(self, cmd: str, tracks: Optional[Tuple[float, float]]) -> None:
        if cmd == "stop":
            self._ramp = None
            self.motors.stop()
            self._out = (0.0, 0.0)
            return
        ramp = tracks is None
        if tracks is None:
            d, t = float(config.DRIVE_SPEED), float(config.TURN_SPEED)
            tracks = {"forward": (d, d), "backward": (-d, -d), "left": (-t, t), "right": (t, -t)}[cmd]
        left, right = tracks
        if self.quiet:
            spin = left * right < 0
            cap = float(getattr(config, "QUIET_TURN", 55) if spin else getattr(config, "QUIET_SPEED", 40))
            m = max(abs(left), abs(right))
            if m > cap:
                left, right = left * cap / m, right * cap / m
        ramp_time = float(getattr(config, "RAMP_TIME", 0.4))
        if ramp and ramp_time > 0:
            start = self._out
            if start == (0.0, 0.0):
                m = max(abs(left), abs(right), 1e-6)
                k = min(1.0, float(getattr(config, "RAMP_FROM", 30)) / m)
                start = (left * k, right * k)
            self._ramp = (time.monotonic(), start, (left, right), ramp_time)
            self._send(*start)
        else:
            self._ramp = None
            self._send(left, right)

    def _send(self, left: float, right: float) -> None:
        self.motors.set_speeds(left, right)
        self._out = (float(left), float(right))

    def _ramp_step(self) -> None:
        if self._ramp is None:
            return
        t0, (l0, r0), (l1, r1), dur = self._ramp
        k = min(1.0, (time.monotonic() - t0) / dur)
        self._send(l0 + (l1 - l0) * k, r0 + (r1 - r0) * k)
        if k >= 1.0:
            self._ramp = None

    def set_quiet(self, on: bool) -> None:
        if on == self.quiet:
            return
        self.quiet = on
        log.info("Режим тишины: %s", "вкл" if on else "выкл")
        if self.current != "stop":
            self._output(self.current, self._tracks)

    def command(self, cmd: str) -> str:
        if cmd not in COMMANDS:
            log.warning("Неизвестная команда: %r", cmd)
            cmd = "stop"
        self._last_command_time = time.monotonic()
        cmd = self._filtered(cmd)
        self._apply(cmd)
        return cmd

    def auto(self, left: float, right: float) -> str:
        if left == 0 and right == 0:
            return self.command("stop")
        if left > 0 and right > 0:
            kind = "forward"
        elif left < 0 and right < 0:
            kind = "backward"
        else:
            kind = "left" if left < right else "right"
        self._last_command_time = time.monotonic()
        if self._filtered(kind) != kind:
            self._apply("stop")
            return "stop"
        self._apply(kind, (float(left), float(right)))
        return kind

    def reapply(self) -> None:
        if self.current != "stop":
            cmd = self._filtered(self.current)
            if cmd != self.current:
                log.info("Фильтр безопасности: %s -> %s", self.current, cmd)
                self._apply(cmd)

    def stop(self) -> None:
        self.command("stop")

    def still_for(self) -> float:
        return time.monotonic() - self._stop_since if self.current == "stop" else 0.0

    def turning_recently(self, window: float = 0.45) -> bool:
        if self.current in ("left", "right"):
            return True
        if self._tracks is not None:
            a, b = self._tracks
            if abs(a - b) > 0.3 * max(abs(a), abs(b)):
                return True
        return time.monotonic() - self._turn_time < window

    async def _watchdog(self) -> None:
        while True:
            await asyncio.sleep(0.03)
            self._ramp_step()
            if (self.current != "stop"
                    and time.monotonic() - self._last_command_time > config.WATCHDOG_TIMEOUT):
                log.warning("Watchdog: нет команд %.2f с — стоп", config.WATCHDOG_TIMEOUT)
                self._apply("stop")

    def start(self) -> None:
        self._watchdog_task = asyncio.create_task(self._watchdog())

    async def shutdown(self) -> None:
        if self._watchdog_task:
            self._watchdog_task.cancel()
        self.motors.stop()
        self.motors.cleanup()

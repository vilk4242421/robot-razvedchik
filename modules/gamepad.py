import glob
import os
import struct
import threading
import time

import config
from modules.base import RobotModule

EVENT = struct.Struct("<IhBB")
JS_BUTTON, JS_AXIS, JS_INIT = 0x01, 0x02, 0x80
DEAD = 0.15
SEND_PERIOD = 0.1

DEFAULT_BUTTONS = {"stop": 0, "home": 1, "explore": 2, "turbo": 7}


class GamepadModule(RobotModule):
    name = "gamepad"
    use_thread = True

    def __init__(self, drive, send_command):
        super().__init__(drive)
        self.send_command = send_command
        self._loop = None
        self.device = getattr(config, "GAMEPAD_DEVICE", "auto")
        self.buttons_map = dict(DEFAULT_BUTTONS)
        self.buttons_map.update(getattr(config, "GAMEPAD_BUTTONS", {}) or {})
        self.axes_cfg = dict(getattr(config, "GAMEPAD_AXES", {}) or {})
        self.throttle_axis = int(self.axes_cfg.get("throttle", 1))
        self.steer_axis = None
        self._init_axes = {}
        self._seen_axes = set()
        self._picked = False
        self.dev_name = ""
        self.connected = False
        self.axes = {}
        self.buttons = {}
        self._driving = False
        self._last_send = 0.0

    async def start(self) -> None:
        import asyncio
        self._loop = asyncio.get_running_loop()
        await super().start()

    def _cmd(self, msg: str) -> None:
        if self._loop is not None:
            self._loop.call_soon_threadsafe(self.send_command, msg)

    def _find(self):
        if self.device != "auto":
            return self.device if os.path.exists(self.device) else None
        found = sorted(glob.glob("/dev/input/js*"))
        return found[0] if found else None

    def run_thread(self) -> None:
        while self.running:
            path = self._find()
            if not path:
                self.connected = False
                time.sleep(2.0)
                continue
            try:
                fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
            except OSError:
                time.sleep(2.0)
                continue
            self.dev_name = self._read_name(path)
            self.connected = True
            self.axes = {}
            self.buttons = {}
            self._init_axes = {}
            self._seen_axes = set()
            self.steer_axis = None
            self._picked = False
            self.log.info("Геймпад подключён: %s", self.dev_name or path)
            try:
                self._read_loop(fd)
            except OSError:
                pass
            finally:
                os.close(fd)
            self.connected = False
            if self._driving:
                self._driving = False
                self._cmd("stop")
            self.log.info("Геймпад отключён")
            time.sleep(1.0)

    @staticmethod
    def _read_name(path: str) -> str:
        try:
            with open("/sys/class/input/%s/device/name" % os.path.basename(path)) as f:
                return f.read().strip()
        except OSError:
            return ""

    def _read_loop(self, fd: int) -> None:
        import select
        while self.running:
            r, _, _ = select.select([fd], [], [], SEND_PERIOD)
            if r:
                while True:
                    try:
                        data = os.read(fd, EVENT.size * 32)
                    except BlockingIOError:
                        break
                    if not data:
                        raise OSError("геймпад пропал")
                    for i in range(0, len(data) - EVENT.size + 1, EVENT.size):
                        _t, value, typ, num = EVENT.unpack_from(data, i)
                        init = bool(typ & JS_INIT)
                        typ &= ~JS_INIT
                        if typ == JS_AXIS:
                            self.axes[num] = value / 32767.0
                            if init:
                                self._init_axes[num] = value / 32767.0
                            elif abs(value) > 16000 and num not in self._seen_axes:
                                self._seen_axes.add(num)
                                self.log.info("Геймпад: ось %d", num)
                        elif typ == JS_BUTTON:
                            was = self.buttons.get(num, 0)
                            self.buttons[num] = value
                            if value and not was and not init:
                                self._on_button(num)
                    if len(data) < EVENT.size * 32:
                        break
            self._drive()

    def _on_button(self, num: int) -> None:
        self.log.info("Геймпад: кнопка %d", num)
        b = self.buttons_map
        if num == b.get("stop"):
            self._driving = False
            self._cmd("nav_stop")
            self._cmd("stop")
        elif num == b.get("home"):
            self._cmd("home")
        elif num == b.get("explore"):
            self._cmd("explore")

    def _pick_steer(self):
        if "steer" in self.axes_cfg:
            return int(self.axes_cfg["steer"])
        for n in (3, 2):
            if n in self._init_axes and abs(self._init_axes[n]) < 0.5:
                return n
        return None

    def _drive(self) -> None:
        if not self._picked and self._init_axes:
            self._picked = True
            self.steer_axis = self._pick_steer()
            self.log.info("Геймпад: вперёд-назад — ось %d, повороты — ось %s",
                          self.throttle_axis, self.steer_axis)
        x = self.axes.get(self.steer_axis, 0.0) if self.steer_axis is not None else 0.0
        y = -self.axes.get(self.throttle_axis, 0.0)
        turbo = 1 if self.buttons.get(self.buttons_map.get("turbo", -1), 0) else 0
        now = time.monotonic()
        if abs(x) > DEAD or abs(y) > DEAD:
            if not self._driving or now - self._last_send >= SEND_PERIOD:
                self._driving = True
                self._last_send = now
                self._cmd("pad %.2f %.2f %d" % (x, y, turbo))
        elif self._driving:
            self._driving = False
            self._cmd("stop")

    def status(self) -> dict:
        return {"ok": self.connected, "info": "к роботу" if self.connected else ""}

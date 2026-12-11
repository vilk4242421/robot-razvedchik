import os
import asyncio
import base64
import json
import math
import threading
import time
from pathlib import Path
from typing import Optional

import config
from modules.base import RobotModule

try:
    import numpy as np
    from modules.slam import Slam, RES, INV, OCC_T, FREE_T, wrap
    from modules.planner import Costmap, MARGIN
except ImportError:
    np = None


def cfg(name, default):
    return getattr(config, name, default)


TICK = 0.04
LOOKAHEAD = 0.30
GOAL_TOL = 0.10
TURN_START = math.radians(35)
TURN_STOP = math.radians(12)
STEER = 0.6
CHECK_PERIOD = 0.5
CHECK_DIST = 1.2
_USB = Path("/mnt/robot-data")
COMPASS_FILE = (_USB / "robot" if os.path.ismount(_USB) else Path(__file__).resolve().parent.parent) / "compass.json"
RETRY_WAIT = 3.0
EXPLORE_MAX = 20 * 60
GUARD_STEP = float(cfg("GUARD_STEP", 1.5))
GUARD_SETTLE = 0.8
GUARD_TIME = 2.2
GUARD_EVERY = 25.0
EXPLORE_CHECK = 1.5
RETRIES = 5
DYN_NEAR = 0.35
DYN_FAR = 4.0
DYN_FREE = -0.9
DYN_CLEAR = 4
DYN_COOL = 60.0
DYN_REF_EVERY = 20.0
BUMP_KEEP = 90.0
LOST_WAIT = 10.0


class NavModule(RobotModule):
    name = "nav"
    use_thread = True

    def __init__(self, drive, lidar):
        super().__init__(drive)
        self.lidar = lidar
        self._lock = threading.Lock()
        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._nav_task: Optional[asyncio.Task] = None
        self._pose = None
        self._reset_req = False
        self._map_cache = (-1, 0.0, None)
        self._bumps = []
        self._dyn_seen = []
        self.compass_c = self._compass_load()
        self._compass_saved = (self.compass_c, 0.0)
        self.slam = None
        self._trail = None
        self.goal = None
        self.exploring = False
        self._exp_avoid = []
        self._exp_t0 = 0.0
        self._exp_check_t = 0.0
        self.text = ""
        self.text_bad = False
        self._text_until = 0.0
        self.last_result = None
        self.on_event = None
        self.on_motion = None
        self.on_faced = None
        self.guard = bool(cfg("EXPLORE_GUARD", True))
        self._guard_last = None
        self._odo = 0.0
        self._odo_p = None
        self._guard_odo = 0.0
        self._guard_time = 0.0
        if np is None:
            return
        self.ox = float(cfg("LIDAR_OFFSET_X", -0.065))
        self.slam = Slam(size_m=float(cfg("NAV_MAP_SIZE", 40.0)), lidar_x=self.ox,
                         min_range=max(float(cfg("NAV_MIN_RANGE", 0.20)), config.LIDAR_IGNORE_CLOSER))
        self._trail = np.zeros((self.slam.n, self.slam.n), dtype=bool)
        d = config.LIDAR_STOP_DISTANCE
        a = math.radians(config.LIDAR_FRONT_HALF_ANGLE)
        reach = math.hypot(self.ox + d * math.cos(a), d * math.sin(a)) if d > 0 else 0.0
        lethal_m = max(float(cfg("ROBOT_RADIUS", 0.15)) + 0.03, reach + 0.03)
        self.lethal_cells = max(3, int(math.ceil(lethal_m / RES - 1e-6)))

        self.max_speed = float(config.DRIVE_SPEED)
        self.speed = min(float(cfg("AUTO_DRIVE_SPEED", 55)), 100.0)
        self.turn_speed = min(float(cfg("AUTO_TURN_SPEED", config.TURN_SPEED)), 100.0)
        self.turn_rate = 1.5
        self._turn_known = False
        self._clear()

    def _clear(self):
        self._exp_done = False
        self.goal = None
        self.goal_kind = "point"
        self.goal_id = getattr(self, "goal_id", 0) + 1
        self.mode = "idle"
        self.path = []
        self.path_i = 0
        self.path_skip = 0
        self._retries = 0
        self._check_t = 0.0
        self._blocked_since = 0.0
        self._lost_since = 0.0
        self._wait_until = 0.0
        self._turn_seq = 0
        self._turn_fail = 0
        self._stuck = None
        self._stuck_n = 0
        self._recoveries = 0
        self._guard_t0 = 0.0
        self._guard_ref = None
        self._guard_prev = set()
        self._guard_seq = -1
        self._guard_found = False
        self._face = None
        self._after_turn = None
        self.holding = False
        self._hold_t = 0.0
        self._dyn_hit = None
        self._dyn_prev = []
        self._dyn_quiet = 0.0
        self._dyn_ref = None

    def _guard_mark(self, p):
        self._guard_last = (p[0], p[1])
        self._guard_odo = self._odo
        self._guard_time = time.monotonic()

    def threat(self) -> None:
        if not self.exploring or self.mode in ("face", "hold"):
            return
        self._stop_motors()
        self._face = None
        self._enter_hold()

    def _enter_hold(self):
        self.mode = "hold"
        self.holding = True
        self._hold_t = time.monotonic()
        self._say("Угроза. Жду команды", bad=True, hold=True)
        self.log.info("Угроза, жду команды оператора")

    def resume(self) -> bool:
        if not self.holding or not self.exploring:
            return False
        self.holding = False
        self._dyn_hit = None
        self._dyn_quiet = time.monotonic() + 6.0
        self._exp_t0 += time.monotonic() - self._hold_t
        p = self._pose
        if p is not None:
            self._guard_mark(p)
        self.mode = "plan"
        self._say(self._going_text(), hold=True)
        return True

    async def start(self) -> None:
        self._loop = asyncio.get_running_loop()
        if np is None:
            self.log.warning("Нет библиотеки numpy, карта и автопилот выключены (pip install numpy)")
            return
        await super().start()
        self._nav_task = asyncio.create_task(self._nav_loop())

    async def stop(self) -> None:
        if self._nav_task:
            self._nav_task.cancel()
        await super().stop()

    def run_thread(self) -> None:
        last_seq = -1
        while self.running:
            if not self.lidar.scan_event.wait(0.5):
                continue
            self.lidar.scan_event.clear()
            data = self.lidar.points()
            if data is None:
                continue
            seq, t_end, period, pts = data
            if seq == last_seq or len(pts) < 60:
                continue
            still = self.drive.still_for()
            if still > 3.0 and self.goal is None and seq % 3 and not self._reset_req:
                continue
            last_seq = seq
            try:
                arr = np.array(pts, dtype=np.float64)
                ang = -np.radians(arr[:, 0])
                rng = arr[:, 1] / 1000.0
                frac = (arr[:, 2] % 360.0) / 360.0
                with self._lock:
                    if self._reset_req and (still > 0.6 or self.slam.t_last is None):
                        self._reset_req = False
                        if self.slam.have_map:
                            self.compass_c = (self.compass_c - math.degrees(self.slam.pose[2])) % 360.0
                        self.slam.reset()
                        self._trail[:] = False
                        self._bumps = []
                        self._pose = None
                    if self.slam.process(ang, rng, frac, t_end, period,
                                         turning=self.drive.turning_recently(),
                                         still=still > 0.6):
                        p = self.slam.pose
                        tw = self.slam.twist
                        self._pose = (float(p[0]), float(p[1]), float(p[2]), float(tw[0]), float(tw[1]),
                                      t_end, t_end - period)
                        ix, iy = self.slam.cell(p[0], p[1])
                        if 2 <= ix < self.slam.n - 2 and 2 <= iy < self.slam.n - 2:
                            self._trail[iy - 2:iy + 3, ix - 2:ix + 3] = True
                        if self.exploring and self.guard and not self.slam.bad and not self.drive.turning_recently():
                            self._dyn_check(p)
            except Exception:
                self.log.exception("Ошибка в карте")
                time.sleep(0.5)

    def ready(self) -> bool:
        return np is not None and self._pose is not None and self.lidar.fresh()

    def goto(self, x: float, y: float, kind: str = "point") -> None:
        if not self.ready():
            self._say("Карты пока нет", bad=True)
            self.last_result = (False, "Карты пока нет")
            return
        if kind != "explore":
            self.exploring = False
        lim = self.slam.half * RES - 1.0
        if not (abs(x) < lim and abs(y) < lim):
            self._say("Туда не проехать", bad=True)
            self.last_result = (False, "Туда не проехать")
            return
        self._stop_motors()
        self._bumps = []
        self._dyn_seen = []
        self._clear()
        self.last_result = None
        self.goal = (float(x), float(y))
        self.goal_kind = kind
        self.mode = "plan"
        self._say(self._going_text(), hold=True)
        self.log.info("Цель: %.2f, %.2f (%s)", x, y, kind)

    def _going_text(self):
        if self.goal_kind == "explore":
            return "Исследую"
        if self.goal_kind == "home":
            return "Всё объехал, еду домой" if self._exp_done else "Еду домой"
        return "Еду к точке"

    def explore(self) -> None:
        if not self.ready():
            self._say("Карты пока нет", bad=True)
            self.last_result = (False, "Карты пока нет")
            return
        self._stop_motors()
        self._clear()
        self.last_result = None
        self.exploring = True
        self._exp_avoid = []
        self._exp_t0 = time.monotonic()
        p = self._pose
        self._guard_mark(p)
        self._guard_odo = self._odo - GUARD_STEP
        self.goal = (p[0], p[1])
        self.goal_kind = "explore"
        self.mode = "pick"
        self._say("Разведка", hold=True)
        self.log.info("Разведка")

    def go_home(self) -> None:
        self._exp_done = False
        self.goto(0.0, 0.0, "home")

    def cancel(self, text: str = "") -> None:
        if np is None:
            return
        was = self.goal is not None
        self.exploring = False
        self._clear()
        if was:
            self.last_result = (False, text or "Отменено")
            self._stop_motors()
            self._say(text)
            self.log.info("Автопилот выключен")

    def heading(self):
        p = self._pose_now(time.monotonic()) if self.ready() else None
        return None if p is None else (self.compass_c - math.degrees(p[2])) % 360.0

    def set_north(self) -> None:
        if not self.ready():
            self._say("Карты пока нет", bad=True)
            self.last_result = (False, "Карты пока нет")
            return
        self.compass_c = math.degrees(self._pose[2]) % 360.0
        self._compass_save(0.0, force=True)
        self._say("Компас настроен")
        self.log.info("Компас настроен: север там, куда смотрит робот")

    def _compass_load(self) -> float:
        try:
            return float(json.loads(COMPASS_FILE.read_text())["heading"]) % 360.0
        except (OSError, ValueError, KeyError, TypeError):
            return 0.0

    def _compass_save(self, hdg: float, force: bool = False) -> None:
        last, t = self._compass_saved
        now = time.monotonic()
        if not force and (abs(((hdg - last + 180) % 360) - 180) < 1.0 or now - t < 3.0):
            return
        try:
            COMPASS_FILE.write_text(json.dumps({"heading": round(hdg, 1)}))
            self._compass_saved = (hdg, now)
        except OSError:
            pass

    def reset_map(self) -> None:
        if np is None:
            return
        self.cancel()
        self._reset_req = True
        self._pose = None
        self._say("")

    def _say(self, text, bad=False, hold=False):
        self.text = text
        self.text_bad = bad
        self._text_until = float("inf") if hold else time.monotonic() + 8.0

    def _stop_motors(self):
        if self.drive.current != "stop":
            self.drive.command("stop")

    def _finish(self, text, bad=False):
        self.last_result = (not bad, text)
        self.exploring = False
        self._stop_motors()
        self._clear()
        self._say(text, bad=bad)
        self.log.info("Автопилот: %s", text)
        if self.on_event is not None:
            try:
                self.on_event(text, bad)
            except Exception:
                self.log.exception("on_event")

    def _pose_now(self, now):
        p = self._pose
        if p is None:
            return None
        x, y, th, v, w, t_end, _ = p
        age = max(0.0, min(0.5, now - t_end))
        if self.drive.current == "stop":
            age = min(age, 0.1)
        thm = th + w * age / 2
        return (x + v * age * math.cos(thm), y + v * age * math.sin(thm), wrap(th + w * age))

    def _snapshot(self, tight=False):
        now = time.monotonic()
        self._bumps = [b for b in self._bumps if now - b[2] < BUMP_KEEP]
        with self._lock:
            crop = self.slam.crop(MARGIN)
            if crop is None:
                return None
            L, x0, y0 = crop
            trail = self._trail[y0:y0 + L.shape[0], x0:x0 + L.shape[1]].copy()
            scan = self.slam.scan_world.copy()
            pose = self.slam.pose.copy()
        if len(scan):
            near = np.hypot(scan[:, 0] - pose[0], scan[:, 1] - pose[1]) < 3.5
            scan = scan[near]
        if self._bumps:
            bp = np.array([b[:2] for b in self._bumps])
            scan = np.vstack([scan, bp]) if len(scan) else bp
        lc = max(3, self.lethal_cells - 1) if tight else self.lethal_cells
        return Costmap(crop, self.slam.half, lc, scan, trail)

    def _do_plan(self, start, goal):
        cm = self._snapshot()
        if cm is None:
            return None, "none"
        path, info = cm.plan(start, goal)
        if path is None and self.lethal_cells > 3:
            cm = self._snapshot(tight=True)
            if cm is not None:
                path2, info2 = cm.plan(start, goal)
                if path2 is not None:
                    self.log.info("Проезд узкий, еду осторожно")
                    return path2, info2
        return path, info

    def _do_frontier(self, start):
        cm = self._snapshot()
        if cm is None:
            return None
        return cm.frontiers(start, self._exp_avoid)

    def _do_unseen(self, x, y):
        cm = self._snapshot()
        return cm is not None and cm.still_unseen(x, y)

    def _next_target(self, failed=False):
        if failed and self.goal is not None:
            self._exp_avoid.append(self.goal)
        gid = self.goal_id
        self._stop_motors()
        self._clear()
        self.goal_id = gid + 1
        p = self._pose
        self.goal = (p[0], p[1])
        self.goal_kind = "explore"
        self.mode = "pick"

    def _do_check(self, path, i_from, skip):
        cm = self._snapshot()
        if cm is None:
            return False
        return cm.path_blocked(path, i_from, CHECK_DIST, skip)

    def _rear_clear(self) -> bool:
        scan = self.lidar._scan
        if not scan:
            return False
        vals = [scan[i] for i in range(145, 216) if scan[i]]
        return len(vals) >= 10 and min(vals) > 350

    async def _nav_loop(self) -> None:
        while True:
            await asyncio.sleep(TICK)
            if self.goal is None:
                continue
            try:
                await self._tick()
            except asyncio.CancelledError:
                raise
            except Exception:
                self.log.exception("Ошибка автопилота")
                self._finish("Автопилот сломался, смотри лог", bad=True)

    async def _tick(self) -> None:
        now = time.monotonic()
        gid = self.goal_id
        if not self.lidar.fresh() or self._pose is None:
            self._finish("Лидар не работает", bad=True)
            return
        if self.slam.lost:
            self._stop_motors()
            if not self._lost_since:
                self._lost_since = now
            elif now - self._lost_since > LOST_WAIT:
                self._finish("Потерялся. Нужна новая карта", bad=True)
            return
        self._lost_since = 0.0
        pose = self._pose_now(now)
        gx, gy = self.goal
        if self._odo_p is not None:
            step = math.hypot(pose[0] - self._odo_p[0], pose[1] - self._odo_p[1])
            if step < 0.5:
                self._odo += step
        self._odo_p = (pose[0], pose[1])

        if self.mode == "hold":
            self._stop_motors()
            return

        hit, self._dyn_hit = self._dyn_hit, None
        if (hit is not None and self.exploring and self.guard and self.on_motion is not None
                and self.mode not in ("face", "hold")):
            wx, wy, r = hit
            self._stop_motors()
            self._guard_found = True
            self._face = {"x": wx, "y": wy, "turns": 0, "still": 0.0, "t0": time.monotonic()}
            self.log.info("Замечен новый объект: %.2f м, точка %.2f, %.2f", r, wx, wy)
            try:
                self.on_motion(wx, wy, r)
            except Exception:
                self.log.exception("on_motion")
            self.mode = "face"
            self._after_turn = None
            self._say("Поворачиваюсь к движению", hold=True)
            return

        if self.mode == "pick":
            self._stop_motors()
            if now - self._exp_t0 > EXPLORE_MAX:
                target = None
            else:
                target = await self._loop.run_in_executor(None, self._do_frontier, (pose[0], pose[1]))
            if gid != self.goal_id:
                return
            if target is None:
                self.log.info("Разведка закончена")
                self.exploring = False
                self._exp_done = True
                done_id = self.goal_id
                self.goto(0.0, 0.0, "home")
                self._exp_done = True
                self._say(self._going_text(), hold=True)
                if self.goal_id == done_id:
                    self._finish("Всё объехал")
                return
            self.goal = target
            self.mode = "plan"
            self._exp_check_t = time.monotonic()
            self.log.info("Еду смотреть: %.2f, %.2f", *target)
            return

        if self.mode == "plan":
            self._stop_motors()
            path, info = await self._loop.run_in_executor(None, self._do_plan, (pose[0], pose[1]), (gx, gy))
            if gid != self.goal_id:
                return
            if path is None:
                if self.exploring:
                    self._next_target(failed=True)
                    return
                if info == "goal":
                    self._finish("Туда не проехать", bad=True)
                    return
                self._retries += 1
                if self._retries > RETRIES:
                    self._finish("Проехать не получается", bad=True)
                    return
                self._say("Ищу объезд", hold=True)
                if self._retries in (1, 3) and self._rear_clear():
                    self._bumps = []
                    self._back_end = time.monotonic() + 0.6
                    self.mode = "back"
                    return
                self.mode = "wait"
                self._wait_until = time.monotonic() + RETRY_WAIT
                return
            self.path = path
            self.path_i = 0
            self.path_skip = info
            self.mode = "go"
            self._check_t = time.monotonic()
            self._blocked_since = 0.0
            self._stuck = None
            self._turn_seq = 0
            self._say(self._going_text(), hold=True)
            return

        if self.mode == "wait":
            if now >= self._wait_until:
                self.mode = "plan"
            return

        if self.mode == "turn":
            if now < self._turn_end:
                t = self.turn_speed * self._turn_dir
                self.drive.auto(-t, t)
            else:
                self._stop_motors()
                self._settle_t = now
                self.mode = "settle"
            return

        if self.mode == "settle":
            fresh = self._pose[6] >= self._settle_t + 0.12
            if not fresh and now - self._settle_t < 1.2:
                return
            done = wrap(self._pose[2] - self._turn_from) * self._turn_dir
            if done > math.radians(2):
                self._turn_fail = 0
                if self._turn_dur >= 0.12:
                    rate = max(0.3, min(6.0, done / self._turn_dur))
                    self.turn_rate = rate if not self._turn_known else 0.5 * self.turn_rate + 0.5 * rate
                    self._turn_known = True
            else:
                self._turn_fail += 1
                if self._turn_fail >= 2:
                    if self.turn_speed < 100:
                        self.turn_speed = min(100.0, self.turn_speed + 10)
                        self.log.info("Не поворачивается, добавил мощность: %d%%", self.turn_speed)
                        self._turn_fail = 0
                    elif self._turn_fail >= 5:
                        self._finish("Не могу повернуться", bad=True)
                        return
            self.mode = self._after_turn or "go"
            self._after_turn = None
            return

        if self.mode == "back":
            if now < self._back_end and self._rear_clear():
                self.drive.auto(-self.speed, -self.speed)
            else:
                self._stop_motors()
                self.mode = "plan"
            return

        if self.mode == "face":
            self._stop_motors()
            f = self._face
            err = wrap(math.atan2(f["y"] - pose[1], f["x"] - pose[0]) - pose[2])
            if abs(err) > math.radians(12) and f["turns"] < 5 and now - f["t0"] < 12:
                f["turns"] += 1
                f["still"] = 0.0
                self._after_turn = "face"
                self._begin_turn(err, now)
                return
            if not f["still"]:
                f["still"] = now
                return
            if now - f["still"] < 0.5:
                return
            self._face = None
            if self.on_faced is not None:
                try:
                    self.on_faced(f["x"], f["y"])
                except Exception:
                    self.log.exception("on_faced")
            self._guard_mark(pose)
            if self.exploring:
                self._enter_hold()
            else:
                self.mode = "plan"
                self._say(self._going_text(), hold=True)
            return

        if self.mode == "guard":
            self._stop_motors()
            if now - self._guard_t0 >= GUARD_SETTLE:
                data = self.lidar.points()
                if data is not None and data[0] != self._guard_seq:
                    self._guard_seq = data[0]
                    self._guard_scan(data[3], pose)
            if self._guard_found and self._face is not None:
                self.mode = "face"
                self._say("Поворачиваюсь к движению", hold=True)
                return
            if now - self._guard_t0 > GUARD_SETTLE + GUARD_TIME:
                self._guard_mark(pose)
                self.mode = "go"
                self._check_t = time.monotonic()
                self._stuck = None
                self._say(self._going_text(), hold=True)
            return

        if (self.exploring and self.guard and self.on_motion is not None and self._guard_last is not None
                and (self._odo - self._guard_odo >= GUARD_STEP or now - self._guard_time >= GUARD_EVERY)):
            self._stop_motors()
            self.mode = "guard"
            self._guard_t0 = now
            self._guard_ref = None
            self._guard_prev = set()
            self._guard_found = False
            self._say("Стою, наблюдаю", hold=True)
            return

        path = self.path
        best = self.path_i
        bd = float("inf")
        for i in range(self.path_i, min(len(path), self.path_i + 40)):
            d = (path[i][0] - pose[0]) ** 2 + (path[i][1] - pose[1]) ** 2
            if d < bd:
                bd = d; best = i
        self.path_i = best
        dist_goal = math.hypot(path[-1][0] - pose[0], path[-1][1] - pose[1])
        if dist_goal < GOAL_TOL:
            self._arrive()
            return

        if self.exploring and now - self._exp_check_t > EXPLORE_CHECK:
            self._exp_check_t = now
            unseen = await self._loop.run_in_executor(None, self._do_unseen, gx, gy)
            if gid != self.goal_id:
                return
            if not unseen:
                self._next_target()
                return
            now = time.monotonic()
            pose = self._pose_now(now)

        if now - self._check_t > CHECK_PERIOD:
            self._check_t = now
            blocked = await self._loop.run_in_executor(None, self._do_check, path, best, self.path_skip)
            if gid != self.goal_id:
                return
            if blocked:
                self._stop_motors()
                self._say("Ищу объезд", hold=True)
                self.mode = "plan"
                return
            now = time.monotonic()
            pose = self._pose_now(now)

        tx, ty = path[-1]
        acc = 0.0
        for i in range(best, len(path) - 1):
            acc += math.hypot(path[i + 1][0] - path[i][0], path[i + 1][1] - path[i][1])
            if acc >= LOOKAHEAD:
                tx, ty = path[i + 1]
                break
        err = wrap(math.atan2(ty - pose[1], tx - pose[0]) - pose[2])

        limit = TURN_STOP if self._turn_seq else TURN_START
        if abs(err) > limit and self._turn_seq < 8:
            self._turn_seq += 1
            self._begin_turn(err, now)
            return
        self._turn_seq = 0

        k = max(-1.0, min(1.0, err / TURN_START))
        left = self.speed * (1.0 - STEER * k)
        right = self.speed * (1.0 + STEER * k)
        top = max(left, right, 1.0)
        if top > 100:
            left *= 100 / top; right *= 100 / top
        got = self.drive.auto(left, right)

        if got == "stop":
            self._stuck = None
            if dist_goal < 0.30:
                self._arrive()
                return
            if not self._blocked_since:
                self._blocked_since = now
            elif now - self._blocked_since > 0.6:
                self._blocked_since = 0.0
                self._say("Ищу объезд", hold=True)
                self.mode = "plan"
            return
        self._blocked_since = 0.0

        raw = self._pose
        if self._stuck is None:
            self._stuck = (now, raw[0], raw[1])
        elif now - self._stuck[0] > 2.5:
            moved = math.hypot(raw[0] - self._stuck[1], raw[1] - self._stuck[2])
            self._stuck = (now, raw[0], raw[1])
            if moved > 0.05:
                self._stuck_n = 0
                self._retries = 0
            else:
                self._stuck_n += 1
                if self.speed < self.max_speed and self._stuck_n == 1:
                    self.speed = min(self.max_speed, self.speed + 10)
                    self.log.info("Не едет, добавил мощность: %d%%", self.speed)
                else:
                    self._stuck_n = 0
                    self._recoveries += 1
                    if self._recoveries > 3:
                        if self.exploring:
                            self._next_target(failed=True)
                            return
                        self._finish("Застрял", bad=True)
                        return
                    c = math.cos(raw[2]); s = math.sin(raw[2])
                    for lat in (-0.1, -0.05, 0.0, 0.05, 0.1):
                        self._bumps.append((raw[0] + c * 0.22 - s * lat, raw[1] + s * 0.22 + c * lat, now))
                    self._stop_motors()
                    self._say("Ищу объезд", hold=True)
                    self._back_end = now + 0.7
                    self.mode = "back"

    def _dyn_check(self, pose):
        pts = self.slam.scan_world
        if not len(pts):
            return
        d = np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1])
        pts = pts[(d > DYN_NEAR) & (d < DYN_FAR)]
        if not len(pts):
            return
        L = self.slam.L
        n = self.slam.n
        now = time.monotonic()
        if self._dyn_ref is None or self._dyn_ref.shape != L.shape:
            self._dyn_ref = L.copy(); self._dyn_pend = L.copy(); self._dyn_ref_t = now
        elif now - self._dyn_ref_t > DYN_REF_EVERY:
            self._dyn_ref = self._dyn_pend; self._dyn_pend = L.copy(); self._dyn_ref_t = now
        R = self._dyn_ref
        ix = np.floor(pts[:, 0] * INV).astype(np.int64) + self.slam.half
        iy = np.floor(pts[:, 1] * INV).astype(np.int64) + self.slam.half
        ok = (ix > DYN_CLEAR) & (ix < n - DYN_CLEAR - 1) & (iy > DYN_CLEAR) & (iy < n - DYN_CLEAR - 1)
        pts, ix, iy = pts[ok], ix[ok], iy[ok]
        rv = R[iy, ix]
        sel = np.where(rv != 0, rv, L[iy, ix]) < DYN_FREE
        cand = []
        for (x, y), cx, cy in zip(pts[sel], ix[sel], iy[sel]):
            sl = (slice(cy - DYN_CLEAR, cy + DYN_CLEAR + 1), slice(cx - DYN_CLEAR, cx + DYN_CLEAR + 1))
            win = R[sl]
            win = np.where(win != 0, win, L[sl])
            if float(win.max()) < OCC_T and float((win < FREE_T).mean()) > 0.8:
                cand.append((float(x), float(y)))
        groups = []
        for x, y in cand:
            for g in groups:
                if math.hypot(x - g[0] / g[2], y - g[1] / g[2]) < 0.3:
                    g[0] += x; g[1] += y; g[2] += 1
                    break
            else:
                groups.append([x, y, 1])
        cur = [(g[0] / g[2], g[1] / g[2]) for g in groups if g[2] >= 3]
        self._dyn_seen = [h for h in self._dyn_seen if now - h[2] < DYN_COOL]
        hit = None
        for cx, cy in cur:
            if not any(math.hypot(cx - px, cy - py) < 0.5 for px, py in self._dyn_prev):
                continue
            if any(math.hypot(cx - hx, cy - hy) < 1.0 for hx, hy, _t in self._dyn_seen):
                continue
            hit = (cx, cy, math.hypot(cx - pose[0], cy - pose[1]))
            break
        self._dyn_prev = cur
        if hit is not None and now > self._dyn_quiet:
            self._dyn_seen.append((hit[0], hit[1], now))
            self._dyn_hit = hit

    def _guard_scan(self, pts, pose):
        bins = [None] * 360
        for p in pts:
            r = p[1] / 1000.0
            if 0.2 < r < 5.0:
                b = int(p[0]) % 360
                if bins[b] is None or r < bins[b]:
                    bins[b] = r
        ref = self._guard_ref
        if ref is None:
            self._guard_ref = bins
            self._guard_refn = 1
            return
        if self._guard_refn < 3:
            for b in range(360):
                c = bins[b]
                if c is not None and (ref[b] is None or c < ref[b]):
                    ref[b] = c
            self._guard_refn += 1
            return
        changed = []
        for b in range(360):
            a, c = ref[b], bins[b]
            if a is None and c is not None and c < 4.0 and all(ref[(b + k) % 360] is None for k in (-2, -1, 1, 2)):
                a = 6.0
            if a is not None and c is not None and abs(a - c) > max(0.25, 0.08 * min(a, c)):
                changed.append(b)
        if not changed or len(changed) > 50:
            self._guard_prev = set()
            return
        groups, cur = [], [changed[0]]
        for b in changed[1:]:
            if b - cur[-1] <= 4:
                cur.append(b)
            else:
                groups.append(cur); cur = [b]
        groups.append(cur)
        if len(groups) > 1 and groups[0][0] <= 1 and groups[-1][-1] >= 358:
            groups[0] = groups[-1] + groups[0]
            groups.pop()
        keys = set()
        for g in groups:
            if not 2 <= len(g) <= 40:
                continue
            mid = g[len(g) // 2]
            key = mid // 8
            keys.add(key)
            if self._guard_found or not ({key - 1, key, key + 1} & self._guard_prev):
                continue
            r = min(x for x in (bins[mid], ref[mid]) if x is not None)
            ang = -math.radians(mid)
            lx = self.ox + r * math.cos(ang)
            ly = r * math.sin(ang)
            c, s = math.cos(pose[2]), math.sin(pose[2])
            wx = pose[0] + c * lx - s * ly
            wy = pose[1] + s * lx + c * ly
            self._guard_found = True
            self._face = {"x": wx, "y": wy, "turns": 0, "still": 0.0, "t0": time.monotonic()}
            self.log.info("Замечено движение: %.2f м, точка %.2f, %.2f", r, wx, wy)
            try:
                self.on_motion(wx, wy, r)
            except Exception:
                self.log.exception("on_motion")
        self._guard_prev = keys

    def _begin_turn(self, err, now):
        dur = abs(err) / self.turn_rate * 0.85
        dur = max(0.06, min(0.9 if self._turn_known else 0.3, dur))
        self._turn_dir = 1.0 if err > 0 else -1.0
        self._turn_dur = dur
        self._turn_end = now + dur
        self._turn_from = self._pose[2] if self.drive.current == "stop" else self._pose_now(now)[2]
        self._stuck = None
        self.mode = "turn"
        t = self.turn_speed * self._turn_dir
        self.drive.auto(-t, t)

    def _arrive(self):
        if self.exploring:
            self._next_target()
            return
        if self.goal_kind == "home" and self._exp_done:
            self._finish("Всё объехал, я дома")
            return
        self._finish("Приехал домой" if self.goal_kind == "home" else "Приехал")

    def status(self) -> dict:
        if np is None:
            return {"ok": False, "info": "нет numpy"}
        return {"ok": self.ready(), "info": ""}

    def ui_data(self) -> dict:
        if np is None:
            return {"ok": False, "why": "Не установлен numpy"}
        now = time.monotonic()
        if now > self._text_until:
            self.text = ""
            self.text_bad = False
        p = self._pose_now(now) if self.ready() else None
        hdg = None if p is None else (self.compass_c - math.degrees(p[2])) % 360.0
        if hdg is not None and self.drive.still_for() > 1.0:
            self._compass_save(hdg)
        path = None
        if self.goal is not None and self.path:
            pts = self.path[self.path_i::4]
            if pts and pts[-1] != self.path[-1]:
                pts.append(self.path[-1])
            path = [[round(a, 2), round(b, 2)] for a, b in pts[:150]]
        return {
            "ok": p is not None,
            "why": "" if p is not None else "Жду лидар",
            "pose": [round(p[0], 3), round(p[1], 3), round(p[2], 3)] if p else None,
            "goal": [round(self.goal[0], 2), round(self.goal[1], 2)] if self.goal else None,
            "home": self.goal_kind == "home",
            "path": path,
            "active": self.goal is not None,
            "exploring": self.exploring,
            "hold": self.holding,
            "text": self.text,
            "bad": self.text_bad,
            "lost": bool(self.slam.lost),
            "map": self.slam.version,
            "hdg": None if hdg is None else round(hdg, 1),
            "north": round(self.compass_c, 1),
        }

    def map_data(self) -> Optional[dict]:
        if np is None:
            return None
        v, t, data = self._map_cache
        now = time.monotonic()
        if data is not None and (v == self.slam.version or now - t < 0.7):
            return data
        with self._lock:
            res = self.slam.png()
            v = self.slam.version
        if res is None:
            return None
        png, x_top, y_left, w, h = res
        data = {"v": v, "png": base64.b64encode(png).decode("ascii"),
                "xt": round(x_top, 3), "yl": round(y_left, 3), "w": w, "h": h, "res": RES}
        self._map_cache = (v, now, data)
        return data

import base64
import math
import time

MAX_SNAPS = 40


class Report:

    def __init__(self):
        self.reset()

    def reset(self):
        self.started = None
        self.last_move = None
        self.path = []
        self.dist = 0.0
        self.snaps = []
        self.snap_n = 0
        self.measures = []

    def set_measures(self, items):
        out = []
        for it in items[:60]:
            pts = [[round(float(p[0]), 3), round(float(p[1]), 3)] for p in it.get("pts", [])[:60]]
            if len(pts) >= 2:
                out.append({"pts": pts})
        self.measures = out

    def snap_ui(self):
        return [[sn["n"], round(sn["x"], 2), round(sn["y"], 2)] for sn in self.snaps if sn["x"] is not None]

    def del_snap(self, n):
        self.snaps = [sn for sn in self.snaps if sn["n"] != n]

    def sample(self, x, y):
        if self.path:
            px, py = self.path[-1]
            d = math.hypot(x - px, y - py)
            if d < 0.15:
                return
            if d > 2.0:
                self.path.append((x, y))
                return
            self.dist += d
            self.last_move = time.time()
            if self.started is None:
                self.started = self.last_move
        self.path.append((round(x, 2), round(y, 2)))
        if len(self.path) > 3000:
            self.path = self.path[::2]

    def add_snap(self, jpeg, x, y, hdg):
        self.snap_n += 1
        now = time.time()
        if self.started is None:
            self.started = now
        self.snaps.append({"n": self.snap_n, "t": now, "x": x, "y": y, "hdg": hdg, "jpg": jpeg})
        if len(self.snaps) > MAX_SNAPS:
            self.snaps.pop(0)
        return self.snap_n

    def data(self):
        return {
            "started": self.started,
            "now": time.time(),
            "last_move": self.last_move,
            "dist": round(self.dist, 1),
            "measures": self.measures,
            "path": [[round(a, 2), round(b, 2)] for a, b in self.path],
            "snaps": [{"n": s["n"], "t": s["t"], "x": s["x"], "y": s["y"], "hdg": s["hdg"],
                       "img": base64.b64encode(s["jpg"]).decode("ascii")} for s in self.snaps],
        }

import time


class Marks:

    def __init__(self):
        self.items = {}

    def clear(self):
        self.items = {}

    def add(self, x, y, name=""):
        n = 1
        while n in self.items:
            n += 1
        self.items[n] = {"n": n, "name": name, "x": float(x), "y": float(y), "t": time.time()}
        return n

    def shift_time(self, dt):
        for m in self.items.values():
            m["t"] = m.get("t", 0) + dt

    def ui_data(self):
        return [[m["n"], m["name"], round(m["x"], 2), round(m["y"], 2)] for m in sorted(self.items.values(), key=lambda m: m["n"])]

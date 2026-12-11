import asyncio
import logging
import math
from array import array
import re
import shutil
import subprocess
import threading
import time

import numpy as np

import config

RATE = 16000
CHUNK = RATE // 10 * 2
LOUD_OVER = 12.0

log = logging.getLogger("audio")

NR_HOP = 160
NR_N = 2 * NR_HOP
NR_OVER = 1.3
NR_FLOOR = 0.1
NR_FLOOR_STILL = 0.4
NR_HIST = 600
NR_PCT = 0.2
NR_BIAS = 2.5
NR_K3 = np.array([0.25, 0.5, 0.25])


class Denoiser:
    def __init__(self):
        n = np.arange(NR_N)
        self.win = np.sqrt(0.5 - 0.5 * np.cos(2 * np.pi * n / NR_N))
        self.tail_in = np.zeros(NR_HOP)
        self.tail_out = np.zeros(NR_HOP)
        self.prof = {}

    def _noise(self, st, S):
        p = self.prof.setdefault(st, {"H": None, "n": 0, "i": 0, "N": None})
        if S.max() < 1.0:
            return p["N"]
        if p["H"] is None:
            p["H"] = np.zeros((NR_HIST, len(S)), dtype=np.float32)
        p["H"][p["i"]] = S
        p["i"] = (p["i"] + 1) % NR_HIST
        p["n"] = min(p["n"] + 1, NR_HIST)
        if p["N"] is None or p["i"] % 10 == 0:
            h = p["H"][:p["n"]]
            k = int(p["n"] * NR_PCT)
            p["N"] = np.partition(h, k, axis=0)[k].astype(np.float64) * NR_BIAS
        return p["N"]

    def process(self, x, state):
        buf = np.concatenate([self.tail_in, x])
        self.tail_in = buf[-NR_HOP:].copy()
        out = np.zeros(len(buf))
        S = None
        sm = self.prof.get(state, {}).get("S")
        for i in range(len(x) // NR_HOP):
            seg = buf[i * NR_HOP:i * NR_HOP + NR_N] * self.win
            F = np.fft.rfft(seg)
            P = np.convolve(F.real * F.real + F.imag * F.imag, NR_K3, mode="same")
            sm = P.copy() if sm is None else 0.5 * sm + 0.5 * P
            N = self._noise(state, sm)
            if N is None:
                g = 1.0
            else:
                g = np.maximum(1.0 - NR_OVER * N / np.maximum(sm, 1e-9), NR_FLOOR_STILL if state == "still" else NR_FLOOR)
            out[i * NR_HOP:i * NR_HOP + NR_N] += np.fft.irfft(F * g, NR_N) * self.win
        self.prof[state]["S"] = sm
        y = out[:len(x)]
        y[:NR_HOP] += self.tail_out
        self.tail_out = out[len(x):len(x) + NR_HOP].copy()
        return y


def find_mic():
    dev = getattr(config, "MIC_DEVICE", "auto")
    if dev and dev != "auto":
        return dev
    try:
        out = subprocess.run(["arecord", "-l"], capture_output=True, text=True, timeout=5).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    m = re.search(r"card (\d+):.*?device (\d+):", out)
    return f"plughw:{m.group(1)},{m.group(2)}" if m else None


class AudioHub:
    def __init__(self):
        self.subs = set()
        self.loop = None
        self.found = False
        self.info = "ищу микрофон…"
        self._stop = False
        self._proc = None
        self.level = -90.0
        self.floor = -90.0
        self._streak = 0
        self.thr = -20.0
        self.on_loud = None
        self._loud_t = 0.0
        self.nr = True
        self.state = lambda: "still"
        self._dn = Denoiser()

    def start(self, loop):
        self.loop = loop
        threading.Thread(target=self._run, name="audio", daemon=True).start()

    def stop(self):
        self._stop = True
        p = self._proc
        if p is not None:
            try:
                p.terminate()
            except OSError:
                pass

    def subscribe(self):
        q = asyncio.Queue(maxsize=4)
        self.subs.add(q)
        return q

    def unsubscribe(self, q):
        self.subs.discard(q)

    def status(self):
        return {"ok": self.found, "info": self.info}

    def ui(self):
        return {"lvl": round(self.level, 1) if self.found else None, "thr": self.thr,
                "floor": round(self.floor, 1) if self.found else None, "nr": self.nr}

    def _clean(self, data):
        try:
            st = self.state()
        except Exception:
            st = "still"
        x = np.frombuffer(data[: len(data) // 2 * 2], dtype="<i2").astype(np.float64)
        if len(x) % NR_HOP:
            return data
        y = self._dn.process(x, st)
        if not self.nr:
            return data
        return np.clip(np.round(y), -32768, 32767).astype("<i2").tobytes()

    def _measure(self, data):
        a = array("h")
        a.frombytes(data[: len(data) // 2 * 2])
        if not a:
            return
        ss = 0
        for v in a[::2]:
            ss += v * v
        rms = math.sqrt(ss / max(1, len(a[::2])))
        db = 20 * math.log10(max(rms, 1.0) / 32768.0)
        self.level = db if db > self.level else self.level * 0.85 + db * 0.15
        now = time.monotonic()
        if self.floor < -89:
            self.floor = db
        loud = db >= self.thr and db >= self.floor + LOUD_OVER
        self._streak = self._streak + 1 if loud else 0
        if not loud:
            self.floor = self.floor * 0.975 + db * 0.025
        elif self._streak > 30:
            self.floor = self.floor * 0.9 + db * 0.1
        if loud and self._streak <= 6 and now - self._loud_t > 3.0 and self.on_loud is not None:
            self._loud_t = now
            try:
                self.on_loud(round(db, 1))
            except Exception:
                log.exception("on_loud")

    def _push(self, data):
        for q in list(self.subs):
            if q.full():
                try:
                    q.get_nowait()
                except asyncio.QueueEmpty:
                    pass
            q.put_nowait(data)

    def _run(self):
        if not shutil.which("arecord"):
            self.info = "нет программы arecord (пакет alsa-utils)"
            return
        while not self._stop:
            dev = find_mic()
            if not dev:
                self.found = False
                self.info = "микрофон не найден"
                time.sleep(5)
                continue
            self.found = True
            try:
                p = subprocess.Popen(["arecord", "-q", "-D", dev, "-f", "S16_LE", "-r", str(RATE), "-c", "1", "-t", "raw"],
                                     stdout=subprocess.PIPE, stderr=subprocess.PIPE)
            except OSError as e:
                self.info = f"ошибка: {e}"
                time.sleep(3)
                continue
            self._proc = p
            self.info = "работает"
            log.info("Микрофон %s: передаю звук", dev)
            while not self._stop:
                data = p.stdout.read(CHUNK)
                if not data:
                    break
                try:
                    data = self._clean(data)
                except Exception:
                    log.exception("шумоподавление")
                self._measure(data)
                if self.subs:
                    self.loop.call_soon_threadsafe(self._push, data)
            try:
                p.terminate()
                p.wait(timeout=2)
            except (OSError, subprocess.SubprocessError):
                pass
            self._proc = None
            err = (p.stderr.read() or b"").decode("utf-8", "replace").strip() if p.stderr else ""
            if err:
                self.info = "ошибка: " + err.splitlines()[-1][:80]
                log.warning("Микрофон: %s", err)
                time.sleep(3)

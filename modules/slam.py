import math
import struct
import zlib

import numpy as np

RES = 0.05
INV = 1.0 / RES

L_HIT = 0.9
L_MISS = 0.3
L_MIN, L_MAX = -2.0, 2.7
OCC_T = 0.6
FREE_T = -0.2
FIELD_K = 6

GOOD_SCORE = 0.5
BAD_SCORE = 0.3


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _dilate4(b):
    o = b.copy()
    o[1:] |= b[:-1]; o[:-1] |= b[1:]; o[:, 1:] |= b[:, :-1]; o[:, :-1] |= b[:, 1:]
    return o


def _dilate8(b):
    h = b.copy()
    h[:, 1:] |= b[:, :-1]; h[:, :-1] |= b[:, 1:]
    o = h.copy()
    o[1:] |= h[:-1]; o[:-1] |= h[1:]
    return o


def dilate(b, steps):
    for k in range(steps):
        b = _dilate4(b) if k % 2 == 0 else _dilate8(b)
    return b


class Slam:
    def __init__(self, size_m=24.0, lidar_x=-0.065, min_range=0.12, max_range=8.0):
        self.n = int(round(size_m / RES / 2)) * 2
        self.half = self.n // 2
        self.ox = lidar_x
        self.min_range = min_range
        self.max_range = max_range
        self.reset()

    def reset(self):
        n = self.n
        self.L = np.zeros((n, n), np.float32)
        self.F = np.zeros((n, n), np.float32)
        self.pose = np.zeros(3)
        self.twist = np.zeros(2)
        self.t_last = None
        self.have_map = False
        self.score = 0.0
        self.lost = False
        self.bad = 0
        self.version = 0
        self.bbox = None
        self.scan_world = np.zeros((0, 2))
        self._upd_pose = np.zeros(3)
        self._upd_t = 0.0
        self._wide_t = 0.0

    @staticmethod
    def _advance(pose, v, w, dt):
        x, y, th = pose
        thm = th + w * dt / 2
        return np.array([x + v * dt * math.cos(thm), y + v * dt * math.sin(thm), wrap(th + w * dt)])

    @staticmethod
    def _twist_between(p0, p1, dt):
        dth = wrap(p1[2] - p0[2])
        thm = p0[2] + dth / 2
        v = ((p1[0] - p0[0]) * math.cos(thm) + (p1[1] - p0[1]) * math.sin(thm)) / dt
        return max(-1.0, min(1.0, v)), max(-5.0, min(5.0, dth / dt))

    @staticmethod
    def _deskew(px, py, frac, period, v, w):
        tau = (1.0 - frac) * period
        dth = -w * tau
        c = np.cos(dth); s = np.sin(dth)
        return np.stack([c * px - s * py - v * tau, s * px + c * py], axis=1)

    def cell(self, x, y):
        return int(math.floor(x * INV)) + self.half, int(math.floor(y * INV)) + self.half

    def _search(self, pts, center, th_offs, cell_offs):
        n = self.n
        Ff = self.F.ravel()
        px = pts[:, 0][None, :]; py = pts[:, 1][None, :]
        best = (-1.0, center)
        dxs = np.array([o[0] for o in cell_offs]); dys = np.array([o[1] for o in cell_offs])
        offs = (dys * n + dxs)[None, :, None]
        pen_xy = 0.02 * np.hypot(dxs, dys) / max(1.0, float(np.hypot(dxs, dys).max()))
        tmax = max(1e-6, float(np.max(np.abs(th_offs))))
        for i in range(0, len(th_offs), 24):
            tho = np.asarray(th_offs[i:i + 24])
            ths = center[2] + tho
            c = np.cos(ths)[:, None]; s = np.sin(ths)[:, None]
            U = np.floor((c * px - s * py + center[0]) * INV).astype(np.int64) + self.half
            V = np.floor((s * px + c * py + center[1]) * INV).astype(np.int64) + self.half
            np.clip(U, 3, n - 4, out=U); np.clip(V, 3, n - 4, out=V)
            idx = (V * n + U)[:, None, :] + offs
            np.clip(idx, 0, n * n - 1, out=idx)
            sc = Ff[idx].mean(axis=2) - pen_xy[None, :] - (0.02 * np.abs(tho) / tmax)[:, None]
            k = int(np.argmax(sc))
            ti, oi = divmod(k, sc.shape[1])
            if sc[ti, oi] > best[0]:
                best = (float(sc[ti, oi]),
                        np.array([center[0] + dxs[oi] * RES, center[1] + dys[oi] * RES, wrap(ths[ti])]))
        return best[1]

    def _lookup(self, pts, pose):
        n = self.n
        Ff = self.F.ravel()
        x, y, th = pose
        c = math.cos(th); s = math.sin(th)
        px = pts[:, 0]; py = pts[:, 1]
        u = (x + c * px - s * py) * INV + self.half - 0.5
        v = (y + s * px + c * py) * INV + self.half - 0.5
        i0 = np.floor(u).astype(np.int64); j0 = np.floor(v).astype(np.int64)
        np.clip(i0, 0, n - 2, out=i0); np.clip(j0, 0, n - 2, out=j0)
        fx = u - i0; fy = v - j0
        k = j0 * n + i0
        f00 = Ff[k]; f10 = Ff[k + 1]; f01 = Ff[k + n]; f11 = Ff[k + n + 1]
        m = f00 * (1 - fx) * (1 - fy) + f10 * fx * (1 - fy) + f01 * (1 - fx) * fy + f11 * fx * fy
        gx = ((f10 - f00) * (1 - fy) + (f11 - f01) * fy) * INV
        gy = ((f01 - f00) * (1 - fx) + (f11 - f10) * fx) * INV
        return m, gx, gy, k, c, s

    def _refine(self, pts, start, prior, lam, iters=8):
        pose = np.array(start, dtype=float)
        px = pts[:, 0]; py = pts[:, 1]
        lam = np.asarray(lam, dtype=float)
        for _ in range(iters):
            m, gx, gy, _k, c, s = self._lookup(pts, pose)
            r = 1.0 - m
            gt = gx * (-s * px - c * py) + gy * (c * px - s * py)
            H = np.array([[gx @ gx, gx @ gy, gx @ gt],
                          [gx @ gy, gy @ gy, gy @ gt],
                          [gx @ gt, gy @ gt, gt @ gt]])
            b = np.array([gx @ r, gy @ r, gt @ r])
            d_prior = np.array([prior[0] - pose[0], prior[1] - pose[1], wrap(prior[2] - pose[2])])
            H[0, 0] += lam[0]; H[1, 1] += lam[1]; H[2, 2] += lam[2]
            b += lam * d_prior
            try:
                d = np.linalg.solve(H + np.eye(3) * 1e-6, b)
            except np.linalg.LinAlgError:
                break
            d[0] = max(-0.1, min(0.1, d[0])); d[1] = max(-0.1, min(0.1, d[1])); d[2] = max(-0.1, min(0.1, d[2]))
            pose[0] += d[0]; pose[1] += d[1]; pose[2] = wrap(pose[2] + d[2])
            if abs(d[0]) < 0.001 and abs(d[1]) < 0.001 and abs(d[2]) < 0.0005:
                break
        return pose

    def _score(self, pts, pose):
        m, _gx, _gy, k, _c, _s = self._lookup(pts, pose)
        known = (self.L.ravel()[k] != 0) | (m > 0)
        nk = int(known.sum())
        return (float(m.sum()) / nk if nk else 0.0), nk

    def process(self, ang, rng, frac, t_end, period, turning=False, still=False):
        ok = (rng > self.min_range) & (rng < self.max_range)
        if int(ok.sum()) < 40:
            return False
        a = ang[ok]; r = rng[ok]; f = frac[ok]
        px = r * np.cos(a) + self.ox
        py = r * np.sin(a)

        if not self.have_map:
            pts = np.stack([px, py], axis=1)
            self._integrate(pts, self.pose)
            self._update_field()
            self.have_map = True
            self.t_last = t_end
            self.score = 1.0
            self._store_scan(pts, self.pose)
            return True

        dt = max(0.02, min(1.0, t_end - self.t_last))
        v, w = (0.0, 0.0) if still else self.twist
        pred = self._advance(self.pose, v, w, dt)
        pts = self._deskew(px, py, f, period, v, w)
        sub = pts[::max(1, len(pts) // 120)]

        if self.lost:
            th_w, xy_w = 40, 4
        elif turning:
            th_w, xy_w = 26, 2
        elif self.bad:
            th_w, xy_w = 16, 4
        elif still:
            th_w, xy_w = 4, 2
        else:
            th_w, xy_w = 8, 2
        th_offs = np.radians(np.arange(-th_w, th_w + 1, 2.0))
        cell_offs = [(i, j) for i in range(-xy_w, xy_w + 1, 2) for j in range(-xy_w, xy_w + 1, 2)]
        lam = (30.0, 30.0, 60.0)

        est = self._search(sub, pred, th_offs, cell_offs)
        est = self._refine(pts, est, pred, lam)
        v2, w2 = self._twist_between(self.pose, est, dt)
        if abs(w2 - w) > 0.2 or abs(v2 - v) > 0.06:
            pts = self._deskew(px, py, f, period, v2, w2)
            est = self._refine(pts, est, pred, lam)
            v2, w2 = self._twist_between(self.pose, est, dt)
        score, nk = self._score(pts, est)
        self.score = score

        good = score >= GOOD_SCORE and nk >= 30
        if good:
            self.bad = 0
            self.lost = False
        else:
            self.bad += 1
            if score < BAD_SCORE or nk < 30:
                est = pred
                v2, w2 = v, w
            if self.bad >= 8:
                self.lost = True
        if self.lost and still and t_end - self._wide_t > 1.5:
            self._wide_t = t_end
            found = self._relocalize(sub, pts, est)
            if found is not None:
                est = found
                v2 = w2 = 0.0
                self.lost = False
                self.bad = 0
                good = True

        self.pose = est
        self.twist = np.array([0.3 * self.twist[0] + 0.7 * v2, 0.3 * self.twist[1] + 0.7 * w2])
        if still:
            self.twist *= 0.0
        self.t_last = t_end
        self._store_scan(pts, est)

        if good and abs(w2) < 0.6:
            moved = math.hypot(est[0] - self._upd_pose[0], est[1] - self._upd_pose[1])
            turned = abs(wrap(est[2] - self._upd_pose[2]))
            if moved > 0.03 or turned > 0.05 or t_end - self._upd_t > 0.5:
                self._integrate(pts, est)
                self._update_field()
                self._upd_pose = est.copy()
                self._upd_t = t_end
        return True

    def _relocalize(self, sub, pts, around):
        th_offs = np.radians(np.arange(-180, 180, 3.0))
        cell_offs = [(i, j) for i in range(-12, 13, 2) for j in range(-12, 13, 2)]
        cand = self._search(sub[::max(1, len(sub) // 90)], around, th_offs, cell_offs)
        cand = self._refine(pts, cand, cand, (0.0, 0.0, 0.0))
        score, nk = self._score(pts, cand)
        if score >= 0.6 and nk >= 60:
            self.score = score
            return cand
        return None

    def _store_scan(self, pts, pose):
        c = math.cos(pose[2]); s = math.sin(pose[2])
        self.scan_world = np.stack([pose[0] + c * pts[:, 0] - s * pts[:, 1],
                                    pose[1] + s * pts[:, 0] + c * pts[:, 1]], axis=1)

    def _integrate(self, pts, pose):
        n = self.n
        c = math.cos(pose[2]); s = math.sin(pose[2])
        ex = pose[0] + c * pts[:, 0] - s * pts[:, 1]
        ey = pose[1] + s * pts[:, 0] + c * pts[:, 1]
        ox = pose[0] + c * self.ox
        oy = pose[1] + s * self.ox
        dx = ex - ox; dy = ey - oy
        ln = np.hypot(dx, dy)
        ln = np.where(ln < 1e-6, 1e-6, ln)
        K = int(min(self.max_range, float(ln.max())) * INV) + 1
        t = (np.arange(K) + 0.5) * RES
        m = t[None, :] < (ln[:, None] - RES)
        fx = np.floor((ox + (dx / ln)[:, None] * t[None, :]) * INV).astype(np.int64) + self.half
        fy = np.floor((oy + (dy / ln)[:, None] * t[None, :]) * INV).astype(np.int64) + self.half
        m &= (fx >= 0) & (fx < n) & (fy >= 0) & (fy < n)
        free = np.zeros(n * n, dtype=bool)
        free[(fy * n + fx)[m]] = True

        hx = np.floor(ex * INV).astype(np.int64) + self.half
        hy = np.floor(ey * INV).astype(np.int64) + self.half
        hm = (hx >= 0) & (hx < n) & (hy >= 0) & (hy < n)
        hx = hx[hm]; hy = hy[hm]
        hit = np.zeros(n * n, dtype=bool)
        hit[hy * n + hx] = True
        free &= ~hit

        Lf = self.L.ravel()
        fi = np.flatnonzero(free)
        hi = np.flatnonzero(hit)
        Lf[fi] = np.maximum(Lf[fi] - L_MISS, L_MIN)
        Lf[hi] = np.minimum(Lf[hi] + L_HIT, L_MAX)

        if len(hx):
            cx, cy = self.cell(ox, oy)
            x0 = min(int(hx.min()), cx); x1 = max(int(hx.max()), cx) + 1
            y0 = min(int(hy.min()), cy); y1 = max(int(hy.max()), cy) + 1
            if self.bbox is None:
                self.bbox = [x0, x1, y0, y1]
            else:
                b = self.bbox
                self.bbox = [min(b[0], x0), max(b[1], x1), min(b[2], y0), max(b[3], y1)]
        self.version += 1

    def _update_field(self):
        if self.bbox is None:
            return
        n = self.n
        pad = FIELD_K + 2
        x0 = max(0, self.bbox[0] - pad); x1 = min(n, self.bbox[1] + pad)
        y0 = max(0, self.bbox[2] - pad); y1 = min(n, self.bbox[3] + pad)
        b = self.L[y0:y1, x0:x1] > OCC_T
        acc = b.astype(np.float32)
        for k in range(1, FIELD_K):
            b = _dilate4(b) if k % 2 else _dilate8(b)
            acc += b
        self.F[y0:y1, x0:x1] = acc / FIELD_K

    def crop(self, margin=0):
        if self.bbox is None:
            return None
        n = self.n
        x0 = max(0, self.bbox[0] - margin); x1 = min(n, self.bbox[1] + margin)
        y0 = max(0, self.bbox[2] - margin); y1 = min(n, self.bbox[3] + margin)
        return self.L[y0:y1, x0:x1].copy(), x0, y0

    def png(self):
        if self.bbox is None:
            return None
        n = self.n
        r = 10
        x0 = max(0, (self.bbox[0] - 2) // r * r); x1 = min(n, -(-(self.bbox[1] + 2) // r) * r)
        y0 = max(0, (self.bbox[2] - 2) // r * r); y1 = min(n, -(-(self.bbox[3] + 2) // r) * r)
        Lc = self.L[y0:y1, x0:x1]
        img = np.zeros(Lc.shape, np.uint8)
        img[Lc < FREE_T] = 1
        img[Lc > OCC_T] = 2
        img = img.T[::-1, ::-1]
        h, w = img.shape
        raw = np.zeros((h, w + 1), np.uint8)
        raw[:, 1:] = img

        def chunk(tag, data):
            return struct.pack(">I", len(data)) + tag + data + struct.pack(">I", zlib.crc32(tag + data) & 0xFFFFFFFF)

        png = (b"\x89PNG\r\n\x1a\n"
               + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 3, 0, 0, 0))
               + chunk(b"PLTE", bytes([0, 0, 0, 0x1a, 0x29, 0x45, 0x22, 0xb8, 0xe6]))
               + chunk(b"tRNS", bytes([0, 255, 255]))
               + chunk(b"IDAT", zlib.compress(raw.tobytes(), 3))
               + chunk(b"IEND", b""))
        x_top = (x1 - self.half) * RES
        y_left = (y1 - self.half) * RES
        return png, x_top, y_left, w, h

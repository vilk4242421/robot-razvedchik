import heapq
import math

import numpy as np

from modules.slam import RES, INV, OCC_T, FREE_T, dilate

SOFT_STEPS = 5
SOFT_COST = 6.0
UNKNOWN_COST = 1.5
OFF_TRAIL_COST = 0.3
MAX_EXPAND = 90000
MARGIN = 14


class Costmap:
    def __init__(self, crop, half, lethal_cells, extra_pts=None, trail=None):
        L, self.x0, self.y0 = crop
        self.half = half
        self.h, self.w = L.shape
        occ = L > OCC_T
        nb = np.zeros(occ.shape, np.int8)
        o8 = occ.astype(np.int8)
        nb[1:, :] += o8[:-1, :]; nb[:-1, :] += o8[1:, :]; nb[:, 1:] += o8[:, :-1]; nb[:, :-1] += o8[:, 1:]
        nb[1:, 1:] += o8[:-1, :-1]; nb[:-1, :-1] += o8[1:, 1:]; nb[1:, :-1] += o8[:-1, 1:]; nb[:-1, 1:] += o8[1:, :-1]
        occ &= nb > 0
        if extra_pts is not None and len(extra_pts):
            ix = np.floor(extra_pts[:, 0] * INV).astype(np.int64) + half - self.x0
            iy = np.floor(extra_pts[:, 1] * INV).astype(np.int64) + half - self.y0
            ok = (ix >= 0) & (ix < self.w) & (iy >= 0) & (iy < self.h)
            occ[iy[ok], ix[ok]] = True
        unknown = (L >= FREE_T) & ~occ
        self.free = L < FREE_T
        self.unseen = (L == 0) & ~occ
        self.core = dilate(occ, 1)
        self.check = dilate(occ, max(1, lethal_cells - 1))
        lethal = dilate(self.check, 1) if lethal_cells > 1 else self.check
        cost = np.ones(L.shape, np.float32)
        d = lethal
        for j in range(SOFT_STEPS):
            d2 = dilate(d, 1)
            cost[d2 & ~d] += SOFT_COST * (1.0 - j / SOFT_STEPS)
            d = d2
        cost[unknown] += UNKNOWN_COST
        if trail is not None:
            cost[~trail] += OFF_TRAIL_COST
        cost[lethal] = 0.0
        cost[0, :] = cost[-1, :] = 0.0
        cost[:, 0] = cost[:, -1] = 0.0
        self.cost = cost
        self.core[0, :] = self.core[-1, :] = True
        self.core[:, 0] = self.core[:, -1] = True

    def cell(self, x, y):
        return (int(math.floor(x * INV)) + self.half - self.x0,
                int(math.floor(y * INV)) + self.half - self.y0)

    def world(self, ix, iy):
        return ((ix + self.x0 - self.half + 0.5) * RES, (iy + self.y0 - self.half + 0.5) * RES)

    def inside(self, ix, iy):
        return 1 <= ix < self.w - 1 and 1 <= iy < self.h - 1

    def blocked_at(self, x, y):
        ix, iy = self.cell(x, y)
        return (not self.inside(ix, iy)) or bool(self.check[iy, ix])

    def path_blocked(self, path, i_from, dist, skip=0):
        acc = 0.0
        for i in range(max(i_from, skip), len(path)):
            if i > i_from:
                acc += math.hypot(path[i][0] - path[i - 1][0], path[i][1] - path[i - 1][1])
            if acc > dist:
                break
            if self.blocked_at(path[i][0], path[i][1]):
                return True
        return False

    def _unseen_clean(self):
        f = self.free.astype(np.int8)
        n = np.zeros(f.shape, np.int8)
        n[1:, :] += f[:-1, :]; n[:-1, :] += f[1:, :]; n[:, 1:] += f[:, :-1]; n[:, :-1] += f[:, 1:]
        n[1:, 1:] += f[:-1, :-1]; n[:-1, :-1] += f[1:, 1:]; n[1:, :-1] += f[:-1, 1:]; n[:-1, 1:] += f[1:, :-1]
        return self.unseen & (n < 4)

    def frontiers(self, start, avoid=(), min_dist=0.5):
        unseen = self._unseen_clean()
        u = np.zeros_like(unseen)
        u[1:, :] |= unseen[:-1, :]; u[:-1, :] |= unseen[1:, :]; u[:, 1:] |= unseen[:, :-1]; u[:, :-1] |= unseen[:, 1:]
        front = self.free & u & (self.cost > 0)
        ys, xs = np.nonzero(front)
        if len(xs) == 0:
            return None
        dist = self.distances(start)
        if dist is None:
            return None
        B = 6
        groups = {}
        for ix, iy in zip(xs.tolist(), ys.tolist()):
            groups.setdefault((ix // B, iy // B), []).append((ix, iy))
        sx, sy = self.cell(*start)
        best = None
        for cells in groups.values():
            if len(cells) < 3:
                continue
            cx = sum(c[0] for c in cells) // len(cells); cy = sum(c[1] for c in cells) // len(cells)
            y0 = max(0, cy - 3); x0 = max(0, cx - 3)
            if int(unseen[y0:cy + 4, x0:cx + 4].sum()) < 6:
                continue
            reach = [(dist[iy * self.w + ix], ix, iy) for ix, iy in cells if dist[iy * self.w + ix] < float("inf")]
            if not reach:
                continue
            d, ix, iy = min(reach)
            wx, wy = self.world(ix, iy)
            if math.hypot(ix - sx, iy - sy) * RES < min_dist:
                continue
            if any(math.hypot(wx - ax, wy - ay) < 0.5 for ax, ay in avoid):
                continue
            score = d * RES - 0.02 * min(len(cells), 15)
            if best is None or score < best[0]:
                best = (score, wx, wy)
        return None if best is None else (best[1], best[2])

    def still_unseen(self, x, y, r=0.25):
        ix, iy = self.cell(x, y)
        k = int(r * INV)
        if not self.inside(ix, iy):
            return False
        sub = self._unseen_clean()[max(0, iy - k):iy + k + 1, max(0, ix - k):ix + k + 1]
        return int(sub.sum()) >= 4

    def distances(self, start):
        sx, sy = self.cell(*start)
        if not self.inside(sx, sy):
            return None
        if self.cost[sy, sx] == 0:
            esc = self._escape(sx, sy)
            if esc is None:
                return None
            sx, sy = esc[-1]
        w = self.w
        cost = self.cost.ravel().tolist()
        inf = float("inf")
        g = [inf] * len(cost)
        start_i = sy * w + sx
        g[start_i] = 0.0
        heap = [(0.0, start_i)]
        nbrs = ((1, 1.0), (-1, 1.0), (w, 1.0), (-w, 1.0),
                (w + 1, 1.4142), (w - 1, 1.4142), (-w + 1, 1.4142), (-w - 1, 1.4142))
        pop = heapq.heappop; push = heapq.heappush
        n = 0
        while heap:
            gc, cur = pop(heap)
            if gc > g[cur]:
                continue
            n += 1
            if n > 2 * MAX_EXPAND:
                break
            for d, dist in nbrs:
                nb = cur + d
                c = cost[nb]
                if c == 0.0:
                    continue
                ng = gc + dist * c
                if ng < g[nb]:
                    g[nb] = ng
                    push(heap, (ng, nb))
        return g

    def _escape(self, sx, sy, limit=14):
        w = self.w
        start = sy * w + sx
        prev = {start: -1}
        queue = [start]
        cost = self.cost; core = self.core
        qi = 0
        while qi < len(queue):
            cur = queue[qi]; qi += 1
            cx, cy = cur % w, cur // w
            if cost[cy, cx] > 0:
                out = []
                while cur != -1:
                    out.append((cur % w, cur // w)); cur = prev[cur]
                return out[::-1]
            for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                nx, ny = cx + dx, cy + dy
                if abs(nx - sx) > limit or abs(ny - sy) > limit or not self.inside(nx, ny):
                    continue
                k = ny * w + nx
                if k in prev or core[ny, nx]:
                    continue
                prev[k] = cur
                queue.append(k)
        return None

    def _nearest_free(self, gx, gy, limit=10):
        x0 = max(1, gx - limit); x1 = min(self.w - 1, gx + limit + 1)
        y0 = max(1, gy - limit); y1 = min(self.h - 1, gy + limit + 1)
        if x0 >= x1 or y0 >= y1:
            return None
        sub = self.cost[y0:y1, x0:x1] > 0
        if not sub.any():
            return None
        ys, xs = np.nonzero(sub)
        d = (xs + x0 - gx) ** 2 + (ys + y0 - gy) ** 2
        k = int(np.argmin(d))
        if d[k] > limit * limit:
            return None
        return int(xs[k]) + x0, int(ys[k]) + y0

    def plan(self, start, goal):
        sx, sy = self.cell(*start)
        gx, gy = self.cell(*goal)
        if not self.inside(sx, sy):
            return None, "none"
        if not self.inside(gx, gy):
            return None, "goal"
        goal_moved = False
        if self.cost[gy, gx] == 0:
            g = self._nearest_free(gx, gy)
            if g is None:
                return None, "goal"
            gx, gy = g
            goal_moved = True
        prefix = []
        if self.cost[sy, sx] == 0:
            esc = self._escape(sx, sy)
            if esc is None:
                return None, "none"
            prefix = esc[:-1]
            sx, sy = esc[-1]

        cells = self._astar(sx, sy, gx, gy)
        if cells is None:
            return None, "none"
        pts = [self.world(ix, iy) for ix, iy in cells]
        pts = self._smooth(pts)
        if not goal_moved:
            pts.append((float(goal[0]), float(goal[1])))
        pre = [self.world(ix, iy) for ix, iy in prefix]
        full = [(float(start[0]), float(start[1]))] + pre + pts
        return full, len(pre) + 1

    def _astar(self, sx, sy, gx, gy):
        w = self.w
        cost = self.cost.ravel().tolist()
        size = len(cost)
        start = sy * w + sx
        goal = gy * w + gx
        inf = float("inf")
        g = [inf] * size
        parent = [-1] * size
        closed = bytearray(size)
        g[start] = 0.0
        heap = [(0.0, start)]
        nbrs = ((1, 1.0), (-1, 1.0), (w, 1.0), (-w, 1.0),
                (w + 1, 1.4142), (w - 1, 1.4142), (-w + 1, 1.4142), (-w - 1, 1.4142))
        push = heapq.heappush; pop = heapq.heappop
        expanded = 0
        found = False
        while heap:
            _f, cur = pop(heap)
            if closed[cur]:
                continue
            if cur == goal:
                found = True
                break
            closed[cur] = 1
            expanded += 1
            if expanded > MAX_EXPAND:
                break
            gc = g[cur]
            for d, dist in nbrs:
                nb = cur + d
                c = cost[nb]
                if c == 0.0 or closed[nb]:
                    continue
                ng = gc + dist * c
                if ng < g[nb]:
                    g[nb] = ng
                    parent[nb] = cur
                    dx = abs(nb % w - gx); dy = abs(nb // w - gy)
                    push(heap, (ng + 1.2 * ((dx + dy) - 0.5858 * (dx if dx < dy else dy)), nb))
        if not found:
            return None
        out = []
        cur = goal
        while cur != -1:
            out.append((cur % w, cur // w))
            cur = parent[cur]
        return out[::-1]

    @staticmethod
    def _smooth(pts, k=3):
        n = len(pts)
        if n < 5:
            return list(pts)
        out = []
        for i in range(n):
            a = max(0, i - k); b = min(n, i + k + 1)
            m = min(i - a, b - 1 - i)
            a = i - m; b = i + m + 1
            out.append((sum(p[0] for p in pts[a:b]) / (b - a), sum(p[1] for p in pts[a:b]) / (b - a)))
        return out

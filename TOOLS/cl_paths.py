"""
cl_paths.py — 以刀心（CL）高度格點為基礎的精修刀路（numpy，不需 FreeCAD）

  waterline_paths   精確等高線：CL 格點取等高線，每個交點用 CLField.tip 精修（修掉 OCL Waterline 的外偏）
  scallop_paths     等殘料精修（scallop）：在 CL 曲面上算「離底緣的曲面距離」，取等距線當刀路
                    → 每個凸起各自往內收、凸起之間的等距線自動分岔 / 合併；多峰、不規則外框、孔都能處理
共用：cl_grid（CL 高度格點）、contours（marching squares + 交點精修 + 串成封閉迴圈）、
      路徑組裝（同一分支相鄰迴圈沿曲面連接、分支間抬刀；切向進/退刀；頂點降速；F 單位）

座標慣例：等高線方向「較高的一側在左邊」→ 圍住凸起的迴圈為逆時針；順銑（climb）時反轉成順時針。
"""
import heapq
import math

import numpy as np

from dome_spiral import _arc_points, _unit

__all__ = ["cl_grid", "contours", "waterline_paths", "scallop_paths", "geodesic_distance"]


# ---------------------------------------------------------------------------- 格點與等高線
def cl_grid(field, x0, y0, x1, y1, g=0.2):
    xs = x0 + np.arange(int(math.floor((x1 - x0) / g)) + 1) * g
    ys = y0 + np.arange(int(math.floor((y1 - y0) / g)) + 1) * g
    X, Y = np.meshgrid(xs, ys)
    return xs, ys, field.tip(X, Y)


# marching squares：角點 a=(i,j) b=(i+1,j) c=(i+1,j+1) d=(i,j+1)，bit a=1 b=2 c=4 d=8（高於 level）
# 邊：S=a-b  E=b-c  N=d-c  W=a-d
_CASES = {1: [("S", "W")], 2: [("S", "E")], 3: [("W", "E")], 4: [("E", "N")], 6: [("S", "N")], 7: [("W", "N")],
          8: [("N", "W")], 9: [("S", "N")], 11: [("E", "N")], 12: [("E", "W")], 13: [("S", "E")], 14: [("S", "W")]}


def contours(xs, ys, F, level, refine=None, valid=None):
    """回傳 list of (pts (n,2), closed)。方向：F 較高的一側在左。
    refine(px, py, qx, qy, t0, fp, fq) → t：精修邊上的交點位置（例如用 CLField.tip 做割線法）。
    valid：格點遮罩（False 視為低於 level）。"""
    ny, nx = F.shape
    g_x = xs[1] - xs[0]; g_y = ys[1] - ys[0]
    B = F > level
    if valid is not None:
        B = B & valid
    a = B[:-1, :-1]; b = B[:-1, 1:]; c = B[1:, 1:]; d = B[1:, :-1]
    code = a * 1 + b * 2 + c * 4 + d * 8
    jj, ii = np.nonzero((code != 0) & (code != 15))
    if not jj.size:
        return []
    OFF = ny * nx

    def eid(e, j, i):
        return {"S": j * nx + i, "N": (j + 1) * nx + i, "W": OFF + j * nx + i, "E": OFF + j * nx + i + 1}[e]

    segs = []
    Fv = np.where(valid, F, -1e30) if valid is not None else F
    for j, i in zip(jj.tolist(), ii.tolist()):
        cd = int(code[j, i])
        if cd in (5, 10):
            center = (Fv[j, i] + Fv[j, i + 1] + Fv[j + 1, i + 1] + Fv[j + 1, i]) / 4 > level
            if cd == 5:
                pairs = [("S", "E"), ("N", "W")] if center else [("S", "W"), ("E", "N")]
            else:
                pairs = [("S", "W"), ("E", "N")] if center else [("S", "E"), ("N", "W")]
        else:
            pairs = _CASES[cd]
        for e1, e2 in pairs:
            segs.append((j, i, e1, e2))
    # 交點位置（每條邊算一次）
    edges = {}
    for j, i, e1, e2 in segs:
        for e in (e1, e2):
            k = eid(e, j, i)
            if k in edges:
                continue
            if e == "S":
                p, q = (j, i), (j, i + 1)
            elif e == "N":
                p, q = (j + 1, i), (j + 1, i + 1)
            elif e == "W":
                p, q = (j, i), (j + 1, i)
            else:
                p, q = (j, i + 1), (j + 1, i + 1)
            edges[k] = (p, q)
    keys = list(edges.keys())
    P = np.array([edges[k][0] for k in keys]); Q = np.array([edges[k][1] for k in keys])
    fp = Fv[P[:, 0], P[:, 1]]; fq = Fv[Q[:, 0], Q[:, 1]]
    den = np.where(np.abs(fq - fp) < 1e-15, 1e-15, fq - fp)
    t = np.clip((level - fp) / den, 0.0, 1.0)
    px, py = xs[P[:, 1]], ys[P[:, 0]]; qx, qy = xs[Q[:, 1]], ys[Q[:, 0]]
    if refine is not None:
        t = refine(px, py, qx, qy, t, fp - level, fq - level)
    ex = px + (qx - px) * t; ey = py + (qy - py) * t
    pos = {k: (ex[m], ey[m]) for m, k in enumerate(keys)}
    # 線段定向：讓「高於 level」的一側在左。直接由拓撲決定（不用數值梯度：遮罩處的 −1e30 會讓梯度方向與拓撲矛盾，
    # 串接時迴圈斷掉）。每條線段不是切掉一個角，就是把格子分成兩半；看被切掉的角／那一半是否高於 level。
    MID = {"S": (0.5, 0.0), "E": (1.0, 0.5), "N": (0.5, 1.0), "W": (0.0, 0.5)}
    CORNER = {"a": (0.0, 0.0), "b": (1.0, 0.0), "c": (1.0, 1.0), "d": (0.0, 1.0)}
    CUT = {frozenset("SW"): "a", frozenset("SE"): "b", frozenset("EN"): "c", frozenset("NW"): "d"}
    HALF = {frozenset("SN"): "ad", frozenset("WE"): "ab"}
    nxt = {}
    for j, i, e1, e2 in segs:
        bits = {"a": bool(B[j, i]), "b": bool(B[j, i + 1]), "c": bool(B[j + 1, i + 1]), "d": bool(B[j + 1, i])}
        key = frozenset(e1 + e2)
        refs = CUT.get(key) or HALF[key]
        inside = bits[refs[0]]
        px_, py_ = MID[e1]; qx_, qy_ = MID[e2]
        cx_ = sum(CORNER[r][0] for r in refs) / len(refs); cy_ = sum(CORNER[r][1] for r in refs) / len(refs)
        left = (qx_ - px_) * (cy_ - py_) - (qy_ - py_) * (cx_ - px_) > 0       # 參考角在 e1→e2 的左邊？
        k1, k2 = eid(e1, j, i), eid(e2, j, i)
        if left != inside:
            k1, k2 = k2, k1
        nxt[k1] = k2
    out, seen = [], set()
    starts = [k for k in nxt if k not in set(nxt.values())] + list(nxt.keys())   # 開放曲線的起點優先
    for s in starts:
        if s in seen:
            continue
        chain, k = [s], s
        seen.add(s)
        closed = False
        while k in nxt:
            k = nxt[k]
            if k == s:
                closed = True
                break
            if k in seen:
                break
            chain.append(k); seen.add(k)
        if len(chain) >= 3:
            out.append((np.array([pos[q] for q in chain]), closed))
    return out


def _secant_refine(field, level):
    """邊上交點的割線法精修（兩次 regula falsi），用 CLField.tip 精確值"""
    def refine(px, py, qx, qy, t, f0, f1):
        lo, hi = np.zeros_like(t), np.ones_like(t)
        flo, fhi = f0.copy(), f1.copy()
        for _ in range(2):
            ft = field.tip(px + (qx - px) * t, py + (qy - py) * t) - level
            left = np.sign(ft) == np.sign(flo)
            lo = np.where(left, t, lo); flo = np.where(left, ft, flo)
            hi = np.where(left, hi, t); fhi = np.where(left, fhi, ft)
            den = np.where(np.abs(fhi - flo) < 1e-15, 1e-15, fhi - flo)
            t = np.clip(lo - flo * (hi - lo) / den, 0.0, 1.0)
        return t
    return refine


def _refine_batch(field, xs, ys, T, loops_levels, iters=2):
    """一次精修多條等高線（可跨不同高度）的所有交點：每點必在某條格線上，沿該格邊做 regula falsi。
    loops_levels: list of (pts, level)；回傳同順序的精修後 pts。"""
    if not loops_levels:
        return []
    g = xs[1] - xs[0]
    P = np.vstack([p for p, _ in loops_levels])
    LV = np.concatenate([np.full(len(p), lv) for p, lv in loops_levels])
    fx = (P[:, 0] - xs[0]) / g; fy = (P[:, 1] - ys[0]) / g
    on_h = np.abs(fy - np.round(fy)) < 1e-7                 # 在水平格線上 → 沿 x 變化
    ny, nx = T.shape
    i0 = np.where(on_h, np.floor(fx), np.round(fx)).astype(int).clip(0, nx - 1)
    j0 = np.where(on_h, np.round(fy), np.floor(fy)).astype(int).clip(0, ny - 1)
    i1 = np.where(on_h, np.minimum(i0 + 1, nx - 1), i0); j1 = np.where(on_h, j0, np.minimum(j0 + 1, ny - 1))
    px, py, qx, qy = xs[i0], ys[j0], xs[i1], ys[j1]
    flo = T[j0, i0] - LV; fhi = T[j1, i1] - LV
    span = np.where(on_h, qx - px, qy - py)
    t = np.where(np.abs(span) > 1e-12, np.where(on_h, P[:, 0] - px, P[:, 1] - py) / np.where(np.abs(span) > 1e-12, span, 1), 0.0)
    lo, hi = np.zeros_like(t), np.ones_like(t)
    ok = np.sign(flo) != np.sign(fhi)
    for _ in range(iters):
        ft = field.tip(px + (qx - px) * t, py + (qy - py) * t) - LV
        left = np.sign(ft) == np.sign(flo)
        lo = np.where(left, t, lo); flo = np.where(left, ft, flo)
        hi = np.where(left, hi, t); fhi = np.where(left, fhi, ft)
        den = np.where(np.abs(fhi - flo) < 1e-15, 1e-15, fhi - flo)
        t = np.where(ok, np.clip(lo - flo * (hi - lo) / den, 0.0, 1.0), t)
    R = np.column_stack([px + (qx - px) * t, py + (qy - py) * t])
    out, a = [], 0
    for p, _ in loops_levels:
        out.append(R[a:a + len(p)]); a += len(p)
    return out


def _area(p):
    x, y = p[:, 0], p[:, 1]
    return 0.5 * float(np.dot(x, np.roll(y, -1)) - np.dot(np.roll(x, -1), y))


def _inside(poly, x, y):
    """點是否在多邊形內（射線法）"""
    px, py = poly[:, 0], poly[:, 1]
    qx, qy = np.roll(px, -1), np.roll(py, -1)
    c = ((py > y) != (qy > y)) & (x < (qx - px) * (y - py) / np.where(qy == py, 1e-15, qy - py) + px)
    return bool(np.count_nonzero(c) % 2)


# ---------------------------------------------------------------------------- 測地距離
def geodesic_distance(xs, ys, T, mask, seed_d, pts=None):
    """測地距離（16 鄰域 Dijkstra）。
    pts=None：CL 曲面上，邊長 = √(dx² + dy² + dT²)。
    pts=(Px, Py, Pz)：每個格點對應的 3D 點（例如球刀與工件的接觸點），邊長 = 兩點 3D 距離
                      → 量的是「零件表面上」的間距（凹面處接觸點滑得比刀心快，不量接觸點的話步距會被拉寬）。
    mask：計算範圍；seed_d：種子格點的初始距離（其他格點 = inf）。"""
    ny, nx = T.shape
    g = xs[1] - xs[0]
    nb = [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1),
          (1, 2), (2, 1), (-1, 2), (-2, 1), (1, -2), (2, -1), (-1, -2), (-2, -1)]
    nbl = [(dj, di, g * math.hypot(di, dj)) for di, dj in nb]
    D = np.full(ny * nx, np.inf)
    Tf = T.ravel(); M = mask.ravel()
    if pts is not None:
        Pxf, Pyf, Pzf = (np.asarray(a, float).ravel() for a in pts)
    heap = []
    for k in np.nonzero(np.isfinite(seed_d.ravel()) & M)[0].tolist():
        D[k] = seed_d.flat[k]
        heap.append((D[k], k))
    heapq.heapify(heap)
    done = np.zeros(ny * nx, bool)
    while heap:
        d, k = heapq.heappop(heap)
        if done[k]:
            continue
        done[k] = True
        j, i = divmod(k, nx); tk = Tf[k]
        for dj, di, L in nbl:
            jj, ii = j + dj, i + di
            if 0 <= jj < ny and 0 <= ii < nx:
                q = jj * nx + ii
                if M[q] and not done[q]:
                    if pts is None:
                        nd = d + math.sqrt(L * L + (Tf[q] - tk) ** 2)
                    else:
                        nd = d + math.sqrt((Pxf[q] - Pxf[k]) ** 2 + (Pyf[q] - Pyf[k]) ** 2 + (Pzf[q] - Pzf[k]) ** 2)
                    if nd < D[q]:
                        D[q] = nd
                        heapq.heappush(heap, (nd, q))
    return D.reshape(ny, nx)


# ---------------------------------------------------------------------------- 路徑組裝與輸出
class _Emitter:
    def __init__(self, field, feed, plunge, feed_units, decimals, apex_slowdown, beta_ref_deg, min_feed_ratio,
                 feed_step, slope_fn):
        self.field = field; self.feed = feed; self.plunge = plunge
        self.fdiv = 60.0 if feed_units == "mm/s" else 1.0
        self.fmt = f"{{:.{decimals}f}}"
        self.apex, self.bref, self.fmin, self.fstep, self.slope_fn = apex_slowdown, beta_ref_deg, min_feed_ratio, feed_step, slope_fn
        self.out, self.cur_f, self.last = [], None, None
        self.L = 0.0; self.t = 0.0; self.retracts = 0

    def ratio(self, x, y):
        if not self.apex:
            return np.ones(np.size(x))
        sl = self.slope_fn(x, y)
        rt = np.clip(np.sin(np.arctan(sl)) / math.sin(math.radians(self.bref)), self.fmin, 1.0)
        if self.fstep:
            rt = np.maximum(self.fmin, np.ceil(rt / self.fstep - 1e-9) * self.fstep)
        return rt

    def g(self, code, p=None, f=None, z_only=None):
        w = [code]
        if z_only is not None:
            w.append("Z" + self.fmt.format(z_only))
        elif p is not None:
            w += ["X" + self.fmt.format(p[0]), "Y" + self.fmt.format(p[1]), "Z" + self.fmt.format(p[2])]
        if f is not None and code != "G0" and f != self.cur_f:
            w.append("F" + self.fmt.format(f / self.fdiv)); self.cur_f = f
        self.out.append(" ".join(w))

    def cut(self, p, f):
        if self.last is not None:
            d = math.dist(self.last, p); self.L += d; self.t += d / f
        self.g("G1", p, f); self.last = tuple(p)

    def cut_many(self, P):
        F = self.feed * self.ratio(P[:, 0], P[:, 1])
        for p, f in zip(P, F):
            self.cut((float(p[0]), float(p[1]), float(p[2])), float(f))

    def surface_link(self, a_xy, b_xy, step=0.2):
        """沿曲面從目前位置走到 b（每點再投影，不入料）"""
        n = max(1, int(math.ceil(math.dist(a_xy, b_xy) / step)))
        t = np.arange(1, n + 1) / n
        X = a_xy[0] + (b_xy[0] - a_xy[0]) * t; Y = a_xy[1] + (b_xy[1] - a_xy[1]) * t
        Z = self.field.tip(X, Y)
        self.cut_many(np.column_stack([X, Y, Z]))

    def retract_to(self, b, clear, safe_z, lead_r, chord):
        """抬刀 → 移到 b 上方 → 切向進刀弧著陸到 b（弧上每點不低於曲面）"""
        ax, ay = self.last[0], self.last[1]
        n = max(2, int(math.dist((ax, ay), b[:2]) / 0.5))
        t = np.linspace(0, 1, n)
        zline = float(np.max(self.field.tip(ax + (b[0] - ax) * t, ay + (b[1] - ay) * t)))
        zc = min(safe_z, max(zline, self.last[2], b[2]) + clear + lead_r)
        self.g("G0", z_only=zc)
        self.landing(b, zc, lead_r, chord, from_z=zc)
        self.retracts += 1

    def landing(self, b, z_from, lead_r, chord, from_z=None, tangent=None):
        n0 = self.field.normal(b[0], b[1])
        t0 = tangent if tangent is not None else _unit((-n0[1], n0[0], 0.0)) if abs(n0[2]) < 0.999 else (1.0, 0.0, 0.0)
        d = sum(a * c for a, c in zip(t0, n0)); t0 = _unit(tuple(a - d * c for a, c in zip(t0, n0)))
        arc = _arc_points(tuple(b), n0, tuple(-x for x in t0), lead_r, math.pi / 2, 0.0, chord)
        P = np.array([tuple(b[j] + lead_r * n0[j] - lead_r * t0[j] for j in range(3))] + arc)
        P[:, 2] = np.maximum(P[:, 2], self.field.tip(P[:, 0], P[:, 1]))
        self.g("G0", (P[0, 0], P[0, 1], z_from))
        self.g("G0", z_only=P[0, 2] + 1.0)
        self.last = (P[0, 0], P[0, 1], P[0, 2] + 1.0)
        self.cut(tuple(P[0]), self.plunge)
        f = float(self.feed * self.ratio(np.array([b[0]]), np.array([b[1]]))[0])
        for p in P[1:]:
            self.cut(tuple(p), f)

    def lead_out(self, lead_r, chord, safe_z, outward):
        pe = self.last
        ne = _unit((outward[0] * math.cos(math.radians(15)), outward[1] * math.cos(math.radians(15)), math.sin(math.radians(15))))
        P = np.array(_arc_points(pe, ne, _unit((-outward[1], outward[0], 0.0)), lead_r, 0.0, math.pi / 2, chord))
        P[:, 2] = np.maximum(P[:, 2], self.field.tip(P[:, 0], P[:, 1]))
        for p in P:
            self.cut(tuple(p), self.cur_f or self.feed)
        self.g("G0", z_only=safe_z)


def _slope_sampler(xs, ys, T):
    gy, gx = np.gradient(T, ys[1] - ys[0], xs[1] - xs[0])
    S = np.hypot(gx, gy)

    def f(x, y):
        i = np.clip(np.round((np.asarray(x) - xs[0]) / (xs[1] - xs[0])).astype(int), 0, len(xs) - 1)
        j = np.clip(np.round((np.asarray(y) - ys[0]) / (ys[1] - ys[0])).astype(int), 0, len(ys) - 1)
        return S[j, i]
    return f


def _decimate(p, tol=0.002, seg_max=0.4):
    """封閉迴圈簡化：弦高 ≤ tol、段長 ≤ seg_max（XY）。點數約減為 1/3，刀尖高度仍逐點精確查詢。"""
    n = len(p)
    if n < 8:
        return p
    keep = [0]
    a = 0
    while a < n - 1:
        b = a + 2
        best = a + 1
        while b < n:
            ax, ay = p[a]; bx, by = p[b]
            L = math.hypot(bx - ax, by - ay)
            if L > seg_max:
                break
            mid = p[a + 1:b]
            dev = np.abs((bx - ax) * (mid[:, 1] - ay) - (by - ay) * (mid[:, 0] - ax)) / max(L, 1e-12)
            if dev.max() > tol:
                break
            best = b
            b += 1
        keep.append(best)
        a = best
    if keep[-1] != n - 1:
        keep.append(n - 1)
    return p[keep]


def _orient(p, climb):
    """迴圈方向：等高線慣例是逆時針圍住高處；順銑 → 順時針"""
    ccw = _area(p) > 0
    return p[::-1].copy() if (climb and ccw) or (not climb and not ccw) else p


def _rotate_to(p, xy):
    k = int(np.argmin((p[:, 0] - xy[0]) ** 2 + (p[:, 1] - xy[1]) ** 2))
    return np.vstack([p[k:], p[:k + 1]])               # 封閉：回到起點


def _emit_loops(field, xs, ys, T, ordered, *, feed, plunge, feed_units, decimals, apex_slowdown, beta_ref_deg,
                min_feed_ratio, feed_step, lead_radius, chord, safe_z, link_max, climb, header, link_step=0.2):
    """ordered: list of (loop_xy, linkable_from_previous)。
    先把所有迴圈點與沿曲面連接點收集起來，一次查詢刀尖高度（避免大量小批次查詢），再輸出。"""
    em = _Emitter(field, feed, plunge, feed_units, decimals, apex_slowdown, beta_ref_deg, min_feed_ratio, feed_step,
                  _slope_sampler(xs, ys, T))
    em.out += header
    em.g("G0", z_only=safe_z)
    plan, chunks, prev = [], [], None
    for k, (lp, linkable) in enumerate(ordered):
        if k > 0 and linkable and math.dist(prev, lp[0]) <= link_max:
            n = max(1, int(math.ceil(math.dist(prev, lp[0]) / link_step)))
            t = (np.arange(1, n + 1) / n)[:, None]
            chunks.append(np.asarray(prev)[None, :] + (lp[0] - np.asarray(prev))[None, :] * t)
            plan.append(("link", len(chunks) - 1))
        elif k > 0:
            plan.append(("jump", None))
        chunks.append(lp); plan.append(("loop", len(chunks) - 1))
        prev = lp[-1]
    sizes = [len(c) for c in chunks]
    allxy = np.vstack(chunks)
    Zall = field.tip(allxy[:, 0], allxy[:, 1])
    offs = np.concatenate([[0], np.cumsum(sizes)])
    first = True
    for kind, ci in plan:
        if kind == "jump":
            continue
        P = np.column_stack([chunks[ci], Zall[offs[ci]:offs[ci + 1]]])
        if kind == "link":
            em.cut_many(P)
            continue
        if first:
            tang = _unit((P[1, 0] - P[0, 0], P[1, 1] - P[0, 1], P[1, 2] - P[0, 2]))
            em.landing(tuple(P[0]), safe_z, lead_radius, chord, tangent=tang)
            first = False
        elif math.dist(em.last[:2], P[0, :2]) > 1e-6:
            em.retract_to(tuple(P[0]), 2.0, safe_z, lead_radius, chord)
        em.cut_many(P[1:])
    cx, cy = float(np.mean(allxy[:, 0])), float(np.mean(allxy[:, 1]))
    out_dir = _unit((em.last[0] - cx, em.last[1] - cy, 0.0))
    em.lead_out(lead_radius, chord, safe_z, out_dir)
    return em.out, dict(g1_length=round(em.L, 1), est_min=round(em.t, 2), retracts=em.retracts, lines=len(em.out),
                        points=int(len(allxy)))


def _common_kw(kw):
    d = dict(feed=900.0, plunge=300.0, feed_units="mm/min", decimals=4, apex_slowdown=True, beta_ref_deg=20.0,
             min_feed_ratio=0.5, feed_step=0.05, lead_radius=None, chord=0.003, safe_z=None, climb=True)
    d.update(kw)
    if d["feed_units"] not in ("mm/min", "mm/s"):
        raise ValueError("feed_units must be 'mm/min' or 'mm/s'")
    return d


# ---------------------------------------------------------------------------- 精確等高線
def waterline_paths(field, xs, ys, T, z_top, z_bottom, dz, region=None, **kw):
    """精確等高線精修。xs, ys, T = cl_grid(...)；region：格點遮罩（只在這範圍內取等高線）。
    由上往下一層一層，同一層的迴圈各自封閉；上下層迴圈沿曲面連接（距離 ≤ 3·dz/sin 才連，否則抬刀）。"""
    o = _common_kw(kw)
    r = field.r
    L = o["lead_radius"] or max(r, 2.0)
    safe_z = o["safe_z"] if o["safe_z"] is not None else float(np.nanmax(T)) + 6.0
    n = max(1, int(math.ceil((z_top - z_bottom) / dz - 1e-9)))
    levels = [z_top - k * (z_top - z_bottom) / n for k in range(n + 1)]
    raw = []
    for z in levels:
        raw += [(p, z) for p, closed in contours(xs, ys, T, z, valid=region) if closed]
    fixed = _refine_batch(field, xs, ys, T, raw)          # 所有層的交點一次精修
    by_level = {}
    for (p, z), q in zip(raw, fixed):
        by_level.setdefault(z, []).append(_decimate(_orient(q, o["climb"])))
    ordered, prev = [], None
    for z in levels:
        rem = list(by_level.get(z, []))
        while rem:
            ref = prev if prev is not None else rem[0][0]
            k = int(np.argmin([np.min((lp[:, 0] - ref[0]) ** 2 + (lp[:, 1] - ref[1]) ** 2) for lp in rem]))
            lp = _rotate_to(rem.pop(k), ref)
            ordered.append((lp, True)); prev = lp[-1]
    if not ordered:
        raise ValueError("no contours in the given z range / region")
    hdr = [f"(waterline exact: z {z_top:.3f}->{z_bottom:.3f}, dz {dz}, {len(levels)} levels, {len(ordered)} loops, ball r{r:g})"]
    lines, st = _emit_loops(field, xs, ys, T, ordered, feed=o["feed"], plunge=o["plunge"], feed_units=o["feed_units"],
                            decimals=o["decimals"], apex_slowdown=False, beta_ref_deg=o["beta_ref_deg"],
                            min_feed_ratio=o["min_feed_ratio"], feed_step=o["feed_step"], lead_radius=L,
                            chord=o["chord"], safe_z=safe_z, link_max=max(4 * dz, 3.0), climb=o["climb"], header=hdr)
    st.update(levels=len(levels), loops=len(ordered))
    return lines, st


# ---------------------------------------------------------------------------- 等殘料精修
def scallop_paths(field, xs, ys, T, z_floor, scallop=0.005, region=None, floor_tol=1e-3, final_rev=True,
                  contact_metric=True, **kw):
    """等殘料精修（scallop）。
    範圍 M = 刀尖高於 z_floor 的格點（∩ region）。距離從 M 的邊緣（刀尖碰到底面的那一圈）往內算；
    取 D = s, 2s, ... 的等距線，依「每個凸起由頂往下、分岔處先各自做完、合併後再往下」排序，
    最後一圈是 z_floor 的精確等高線（底緣等高圈）。"""
    o = _common_kw(kw)
    r = field.r
    s = math.sqrt(8 * scallop * r)
    L = o["lead_radius"] or max(r, 2.0)
    safe_z = o["safe_z"] if o["safe_z"] is not None else float(np.nanmax(T)) + 6.0
    lev0 = z_floor + floor_tol
    M = T > lev0
    if region is not None:
        M &= region
    if not M.any():
        raise ValueError("nothing above z_floor in region")
    g = xs[1] - xs[0]
    # 種子：M 邊緣格點，初始距離 = 沿格線到底緣等高線的 3D 距離（線性內插交點）
    seed = np.full(T.shape, np.inf)

    def shift(A, dj, di, fill):
        """B[j, i] = A[j + dj, i + di]（超出範圍填 fill）"""
        B = np.full(A.shape, fill, dtype=A.dtype)
        ny_, nx_ = A.shape
        B[max(0, -dj):ny_ - max(0, dj), max(0, -di):nx_ - max(0, di)] = \
            A[max(0, dj):ny_ - max(0, -dj), max(0, di):nx_ - max(0, -di)]
        return B
    for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        nbM = shift(M, dj, di, False); nbT = shift(T, dj, di, np.nan)
        edge = M & ~nbM & np.isfinite(nbT)
        with np.errstate(invalid="ignore", divide="ignore"):
            tfrac = np.clip((T - lev0) / np.maximum(T - nbT, 1e-12), 0, 1)
            dd = tfrac * np.sqrt(g * g + (T - nbT) ** 2)
        seed = np.where(edge, np.minimum(seed, dd), seed)
    # 接觸點 = 球心 − r·n（n = CL 曲面法向）：在零件表面上量間距
    gyT, gxT = np.gradient(T, ys[1] - ys[0], g)
    nn = np.sqrt(1 + gxT ** 2 + gyT ** 2)
    Xg, Yg = np.meshgrid(xs, ys)
    Pc = (Xg - r * (-gxT / nn), Yg - r * (-gyT / nn), T + r - r * (1 / nn))
    D = geodesic_distance(xs, ys, T, M, seed, pts=Pc if contact_metric else None)
    Dg = np.where(np.isfinite(D), D, -1.0)
    dmax = float(Dg.max())
    nlev = max(1, int(math.floor(dmax / s)))
    # 各層等距線（以 D 為高度：凸起內側 D 大 → 逆時針圍住凸起）
    layers = []                                          # layers[k] = list of loops（k = 0 是底緣等高線）
    base_raw = contours(xs, ys, T, lev0, valid=region)
    if any(not c for _, c in base_raw):
        raise ValueError("bottom contour runs off the CL grid: enlarge the grid by at least the tool radius around the region")
    base = _refine_batch(field, xs, ys, T, [(p, lev0) for p, c in base_raw if c])
    layers.append(base)
    for k in range(1, nlev + 1):
        cs = contours(xs, ys, Dg, k * s, valid=M)
        lps = [p for p, c in cs if c and len(p) >= 4]
        if lps:
            layers.append(lps)
    # 巢狀樹：第 k+1 層的迴圈屬於包住它的第 k 層迴圈
    children = {}
    orphans = 0
    for k in range(len(layers) - 1, 0, -1):
        for ci, cl in enumerate(layers[k]):
            # 父迴圈 = 第 k-1 層中包住最多取樣點的迴圈（只測第一點時，貼近的兩圈若有交叉會判錯 → 子迴圈被漏掉）
            samp = cl[np.linspace(0, len(cl) - 1, min(9, len(cl))).astype(int)]
            best, bestc = None, 0
            for pi, pl in enumerate(layers[k - 1]):
                c = sum(_inside(pl, x, y) for x, y in samp)
                if c > bestc:
                    best, bestc = pi, c
            if best is None:                             # 沒有任何點在內：取最近的迴圈
                orphans += 1
                dmin = [float(np.min((pl[:, 0] - cl[0, 0]) ** 2 + (pl[:, 1] - cl[0, 1]) ** 2)) for pl in layers[k - 1]]
                best = int(np.argmin(dmin)) if dmin else None
            if best is not None:
                children.setdefault((k - 1, best), []).append((k, ci))
    order = []

    def visit(node):
        stack = [(node, False)]
        while stack:
            nd, expanded = stack.pop()
            if expanded:
                order.append(nd)
                continue
            stack.append((nd, True))
            kids = children.get(nd, [])
            for ch in reversed(kids):
                stack.append((ch, False))
    roots = [(0, i) for i in range(len(layers[0]))]
    if not final_rev:
        roots = [ch for rt in roots for ch in children.get(rt, [])]
    for rt in roots:
        visit(rt)
    # 組成路徑：同一條鏈（父 = 上一個的父節點）沿曲面連接
    ordered, prev_node, prev_end = [], None, None
    parent_of = {ch: p for p, chs in children.items() for ch in chs}
    for nd in order:
        lp = _decimate(_orient(layers[nd[0]][nd[1]], o["climb"]))
        ref = prev_end if prev_end is not None else lp[0]
        lp = _rotate_to(lp, ref)
        # 沿曲面連接：同一條鏈（父節點）一定可以；其他迴圈只要距離 ≤ link_max 也沿曲面走（峰頂細碎的小迴圈），
        # 太遠才抬刀。沿曲面連接每點都重新投影，不會入料。
        linkable = prev_node is not None
        ordered.append((lp, linkable)); prev_node = nd; prev_end = lp[-1]
    hdr = [f"(scallop geodesic: ball r{r:g} scallop {scallop} -> 3D stepover {s:.4f}, z_floor {z_floor}, "
           f"{len(layers) - 1} levels, {len(ordered)} loops, grid {g:g})"]
    lines, st = _emit_loops(field, xs, ys, T, ordered, feed=o["feed"], plunge=o["plunge"], feed_units=o["feed_units"],
                            decimals=o["decimals"], apex_slowdown=o["apex_slowdown"], beta_ref_deg=o["beta_ref_deg"],
                            min_feed_ratio=o["min_feed_ratio"], feed_step=o["feed_step"], lead_radius=L,
                            chord=o["chord"], safe_z=safe_z, link_max=3 * s, climb=o["climb"], header=hdr)
    st.update(stepover_3d=round(s, 4), levels=len(layers) - 1, loops=len(ordered), d_max=round(dmax, 2),
              peaks=sum(1 for nd in order if nd not in children), roots=len(roots), orphans_fixed=orphans,
              leaf_loops=[(round(float(layers[nd[0]][nd[1]][:, 0].mean()), 2), round(float(layers[nd[0]][nd[1]][:, 1].mean()), 2),
                           nd[0], round(float(np.sum(np.hypot(*np.diff(layers[nd[0]][nd[1]], axis=0).T))), 2))
                          for nd in order if nd not in children][:30],
              total_loops=sum(len(l) for l in layers))
    return lines, st


# ---------------------------------------------------------------------------- 球刀可達性（殘料區偵測）
def ball_envelope(xs, ys, T, r):
    """刀具走遍所有 CL 位置時，球刀能切出的最低表面（形態學 opening 的第二步）：
    E(p) = min_{|C−p| ≤ r} [ T(C) + r − √(r² − |C−p|²) ]。與設計高度場比較：E − H > 公差 的地方球刀物理上碰不到
    （凹面曲率半徑 < 刀具半徑、凸台根部直角…），需要更小的刀或平底刀清角（＝殘料加工的偵測依據）。"""
    g = xs[1] - xs[0]
    K = int(math.ceil(r / g))
    ny, nx = T.shape
    E = np.full(T.shape, np.inf)
    Tp = np.pad(T, K, mode="constant", constant_values=np.inf)
    for dj in range(-K, K + 1):
        for di in range(-K, K + 1):
            d2 = (di * g) ** 2 + (dj * g) ** 2
            if d2 > r * r:
                continue
            np.minimum(E, Tp[K + dj:K + dj + ny, K + di:K + di + nx] + (r - math.sqrt(r * r - d2)), out=E)
    return E

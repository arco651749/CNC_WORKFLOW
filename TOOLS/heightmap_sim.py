"""
heightmap_sim.py — 3 軸高度場 (dexel) 切削模擬器 + 快速移動撞刀檢查（numpy，不需 FreeCAD）

為什麼要有它：3 軸垂直刀具切出的成品必為高度場 z = H(x, y)，每一格可精確算出刀具下包絡，
不像體素模擬 (PathSim) 有 ±√3·res 的量化雜訊。可用來判定 0.005 mm 等級的過切 / 殘料。

    from gcode_parser import parse_nc
    from heightmap_sim import Tool, simulate
    moves, ops = parse_nc("job.nc")
    res = simulate(moves, tools={1: Tool("flat", 3.0), 2: Tool("ball", 3.0)},
                   stock=(-1, -1, 0, 81, 81, 36), res=0.1, feeds={1: 1200, 2: 900})
    res.hm.H            # 最終高度場 (ny, nx)，H[j, i] 對應 (hm.xs[i], hm.ys[j])
    res.gouges          # G0 撞入「當下」殘留材料的清單
    res.op_stats        # 每工序 G1 範圍 (minZ/maxZ/minR/maxR/minX...)、長度
    res.est_minutes     # 估算工時（長度 ÷ 進給；G1 用檔案中實際的模態 F，沒有 F 才用 feeds；G0 用 rapid_feed）
                        # op_stats 另有 minF / maxF（實際 G1 進給範圍），可在 Tier 1 檢查 F 單位錯誤（例如 F54000）

限制：只適用 3 軸、刀軸垂直、無倒勾；刀具只模擬切削刃形狀（不含刀柄/夾頭碰撞）。
刀型：flat（平底）、ball（球刀）、bull（圓鼻，corner_r）。
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Tool:
    kind: str            # "flat" | "ball" | "bull"
    r: float             # 刀具半徑
    corner_r: float = 0  # bull 刀圓角半徑

    def bottom(self, d2):
        """回傳刀具底面相對刀尖的高度偏移 (d2 = 到刀軸距離平方)"""
        if self.kind == "flat":
            return np.zeros_like(d2)
        if self.kind == "ball":
            R = self.r
            return R - np.sqrt(np.clip(R * R - d2, 0, None))
        rc = self.corner_r
        d = np.sqrt(d2)
        flat_r = self.r - rc
        dd = np.clip(d - flat_r, 0, None)
        return np.where(d <= flat_r, 0.0, rc - np.sqrt(np.clip(rc * rc - dd * dd, 0, None)))


class HeightMap:
    def __init__(self, xmin, ymin, xmax, ymax, ztop, res=0.1):
        self.x0, self.y0, self.res = xmin, ymin, res
        self.nx = int(round((xmax - xmin) / res))
        self.ny = int(round((ymax - ymin) / res))
        self.xs = xmin + (np.arange(self.nx) + 0.5) * res
        self.ys = ymin + (np.arange(self.ny) + 0.5) * res
        self.H = np.full((self.ny, self.nx), float(ztop))

    def _window(self, a, b, R):
        i0 = max(0, int((min(a[0], b[0]) - R - self.x0) / self.res))
        i1 = min(self.nx, int((max(a[0], b[0]) + R - self.x0) / self.res) + 2)
        j0 = max(0, int((min(a[1], b[1]) - R - self.y0) / self.res))
        j1 = min(self.ny, int((max(a[1], b[1]) + R - self.y0) / self.res) + 2)
        return i0, i1, j0, j1

    def _seg(self, a, b, win):
        i0, i1, j0, j1 = win
        cx = self.xs[i0:i1][None, :]
        cy = self.ys[j0:j1][:, None]
        dx, dy = b[0] - a[0], b[1] - a[1]
        dd = dx * dx + dy * dy
        if dd > 1e-12:
            t = np.clip(((cx - a[0]) * dx + (cy - a[1]) * dy) / dd, 0, 1)
        else:
            t = np.zeros((j1 - j0, i1 - i0))
        d2 = (cx - a[0] - t * dx) ** 2 + (cy - a[1] - t * dy) ** 2
        return d2, t

    def _pieces(self, p0, p1, tool):
        L = math.dist(p0, p1)
        if abs(p1[2] - p0[2]) <= 1e-9:
            n = 1
        else:   # 斜線段細分：球/圓鼻 0.2 mm、平底 0.5 mm
            n = max(1, int(math.ceil(L / (0.5 if tool.kind == "flat" else 0.2))))
        p0 = np.asarray(p0, float); p1 = np.asarray(p1, float)
        for k in range(n):
            yield p0 + (p1 - p0) * (k / n), p0 + (p1 - p0) * ((k + 1) / n)

    def _bottom(self, a, b, tool, d2, t):
        if tool.kind == "flat":
            return np.full(d2.shape, min(a[2], b[2]))
        return a[2] + t * (b[2] - a[2]) + tool.bottom(d2)

    def carve(self, p0, p1, tool):
        R = tool.r
        for a, b in self._pieces(p0, p1, tool):
            win = self._window(a, b, R)
            if win[0] >= win[1] or win[2] >= win[3]:
                continue
            d2, t = self._seg(a, b, win)
            inside = d2 <= R * R
            if not inside.any():
                continue
            bot = np.where(inside, self._bottom(a, b, tool, d2, t), np.inf)
            sub = self.H[win[2]:win[3], win[0]:win[1]]
            np.minimum(sub, bot, out=sub)

    def penetration(self, p0, p1, tool):
        """刀具沿線段移動時最深入料量 (mm) 與位置；不修改高度場"""
        worst = (0.0, None, None)
        R = tool.r
        for a, b in self._pieces(p0, p1, tool):
            win = self._window(a, b, R)
            if win[0] >= win[1] or win[2] >= win[3]:
                continue
            d2, t = self._seg(a, b, win)
            inside = d2 <= R * R
            if not inside.any():
                continue
            bot = np.where(inside, self._bottom(a, b, tool, d2, t), np.inf)
            pen = self.H[win[2]:win[3], win[0]:win[1]] - bot
            m = float(pen.max())
            if m > worst[0]:
                jj, ii = np.unravel_index(int(np.argmax(pen)), pen.shape)
                worst = (m, float(self.xs[win[0] + ii]), float(self.ys[win[2] + jj]))
        return worst

    def max_under(self, path_xy, R, margin=0.5):
        """XY 折線下方（刀具半徑 + margin 範圍內）目前最高材料高度"""
        m = -1e9
        for a, b in zip(path_xy[:-1], path_xy[1:]):
            win = self._window(a, b, R + margin)
            if win[0] >= win[1] or win[2] >= win[3]:
                continue
            d2, _ = self._seg(a, b, win)
            sub = np.where(d2 <= (R + margin) ** 2, self.H[win[2]:win[3], win[0]:win[1]], -1e9)
            m = max(m, float(sub.max()))
        return m


@dataclass
class SimResult:
    hm: HeightMap
    op_stats: dict
    gouges: list
    est_minutes: dict = field(default_factory=dict)


def simulate(moves, tools, stock, res=0.1, feeds=None, rapid_feed=3000.0, gouge_tol=0.02,
             center_xy=None):
    """stock = (xmin, ymin, zmin, xmax, ymax, zmax)；center_xy 用於 op_stats 的 minR/maxR"""
    x0, y0, _, x1, y1, ztop = stock
    hm = HeightMap(x0, y0, x1, y1, ztop, res)
    cx, cy = center_xy if center_xy else ((x0 + x1) / 2, (y0 + y1) / 2)
    op_stats, gouges = {}, []
    for mv in moves:
        tool = tools.get(mv["tool"])
        if tool is None:
            continue
        st = op_stats.setdefault(mv["op"], dict(tool=mv["tool"], g1=0, g0=0, len_g1=0.0, len_g0=0.0,
                                                minZ=1e9, maxZ=-1e9, minR=1e9, maxR=0.0,
                                                minX=1e9, maxX=-1e9, minY=1e9, maxY=-1e9,
                                                minF=None, maxF=None, min_g1=0.0))
        L = math.dist(mv["p0"], mv["p1"])
        if mv["g"] == 0:
            st["g0"] += 1; st["len_g0"] += L
            w = hm.penetration(mv["p0"], mv["p1"], tool)
            if w[0] > gouge_tol:
                gouges.append(dict(op=mv["op"], line=mv["line"], depth=round(w[0], 3), x=w[1], y=w[2]))
        else:
            st["g1"] += 1; st["len_g1"] += L
            f = mv.get("f") or (feeds or {}).get(mv["tool"])
            if mv.get("f"):
                st["minF"] = f if st["minF"] is None else min(st["minF"], f)
                st["maxF"] = f if st["maxF"] is None else max(st["maxF"], f)
            st["min_g1"] += L / (f or 1000.0)
            x, y, z = mv["p1"]
            r = math.hypot(x - cx, y - cy)
            st["minZ"] = min(st["minZ"], z); st["maxZ"] = max(st["maxZ"], z)
            st["minR"] = min(st["minR"], r); st["maxR"] = max(st["maxR"], r)
            st["minX"] = min(st["minX"], x); st["maxX"] = max(st["maxX"], x)
            st["minY"] = min(st["minY"], y); st["maxY"] = max(st["maxY"], y)
        hm.carve(mv["p0"], mv["p1"], tool)        # 快速移動撞到也會切掉材料
    est = {}
    if feeds:
        cut = sum(s["min_g1"] for s in op_stats.values())
        rap = sum(s["len_g0"] / rapid_feed for s in op_stats.values())
        est = dict(cut=round(cut, 1), rapid=round(rap, 1), total=round(cut + rap, 1))
    return SimResult(hm, op_stats, gouges, est)

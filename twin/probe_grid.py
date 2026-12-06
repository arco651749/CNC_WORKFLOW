"""
probe_grid.py — 探棒連續探測：一支 G-code 把範圍內所有點探完（中間不用主機介入），真機與 twin 都能跑

    python3 twin/probe_grid.py --points "-30,-30 -10,-32 -32,-10" --top 137 -o probe.nc        # 產生真機用 G-code
    python3 twin/probe_grid.py --grid -40,-40,40,40 --n 3x3 --top 137 -o probe.nc

    from probe_grid import probe_program, run_probe
    res = run_probe(tw, points, z_top_guess=137)      # twin：grblHAL 模擬器（探棒接觸由 twin 的表面算）+ 碰撞檢查

流程（全部用 G53 機械座標，不動 G54；探測用 G91 增量，跟座標系無關）
  G53 G0 Z 最上 → 放下探棒（M64 P1 + 等待）→ 每點：G53 G0 到點上方（預估頂面 + clear）→ G38.2 快探 → 退 back →
  G38.2 慢探（記錄這次）→ 回到上方 → 下一點 … → 收探棒（M65 P1）→ Z 最上
  grblHAL 每次探測回報 [PRB:x,y,z:1]（機械座標）→ 球心 → 表面 z = 球心 z − 球半徑。

真機要確認
  探棒放下用 Aux 1（M64 P1 / M65 P1）、放下等待時間（G4）；探棒訊號接 grblHAL probe 輸入。
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from machine_path import (BALL, SAFE_Z, PROBE_STROKE, probe_at, ball_point, mach, axes_of, g53, in_travel,  # noqa: E402
                          surface_z, check_path)

PROBE_PORT = 1


def probe_program(points, z_top_guess, clear=5.0, search=15.0, fast=300, slow=50, back=1.0, dwell=0.6,
                  port=PROBE_PORT, two_touch=True):
    """points = [(x, y), ...] 工作台座標；z_top_guess = 預估表面 z（可給每點一個值）。回傳 G-code 行"""
    zs = z_top_guess if np.ndim(z_top_guess) else [z_top_guess] * len(points)
    L = [f"(probe grid: {len(points)} points, clear {clear}, search {search}, F{fast}/{slow})", "G21 G90 G94",
         g53("G0", Z=SAFE_Z), f"M64 P{port} (probe down)", f"G4 P{dwell}"]
    for k, ((x, y), zt) in enumerate(zip(points, zs)):
        a = probe_at(x, y, zt + BALL["radius"] + clear)            # 球底在預估頂面上 clear
        bad = in_travel(a)
        if bad:
            raise ValueError(f"point {k} ({x}, {y}) out of travel: {bad}")
        m = mach(a)
        L += [f"(P{k} table {x:.3f} {y:.3f})", g53("G0", X=m[0], Y=m[1]), g53("G0", Z=m[2]),
              f"G91 G38.2 Z{-(clear + search):.4f} F{fast}"]
        if two_touch:
            L += [f"G0 Z{back:.4f}", f"G38.2 Z{-(back + 1.0):.4f} F{slow}"]
        L += ["G90", g53("G0", Z=m[2])]
    L += [f"M65 P{port} (probe up)", f"G4 P{dwell}", g53("G0", Z=SAFE_Z)]
    return L


def probe_contact_map(tw, points, margin=3.0, res=0.25):
    """twin：探棒接觸高度圖（機械座標）。球底碰到表面時的機械 Z；表面取球半徑範圍內最高（邊緣保守）"""
    b = BALL["centre"]
    pts = np.array(points, float)
    tx0, ty0 = pts.min(0) - margin; tx1, ty1 = pts.max(0) + margin
    xs = np.arange(tx0, tx1 + res / 2, res); ys = np.arange(ty0, ty1 + res / 2, res)
    TX, TY = np.meshgrid(xs, ys)
    S = surface_z(tw, TX, TY)
    from scipy import ndimage
    k = int(np.ceil(BALL["radius"] / res))
    yy, xx = np.mgrid[-k:k + 1, -k:k + 1]
    S = ndimage.maximum_filter(S, footprint=(xx ** 2 + yy ** 2) <= k * k)
    Zc = S + BALL["radius"] - (b[2] - PROBE_STROKE)                 # 球心 = 表面 + r 時的軸 Z
    # 機械座標：mx = X = tx − b0，my = −Y = ty − b1
    return (tx0 - b[0], ty0 - b[1], res, res, Zc)


def run_probe(tw, points, z_top_guess, start_axes=None, report_dt=0.01, **kw):
    """twin 上跑探測程式。回傳 dict(points=[{table, z, z_fast}], duration_s, program, path, controller)"""
    from grblhal_runner import run_gcode
    L = probe_program(points, z_top_guess, **kw)
    sa = dict(start_axes or {k: tw.sb.axes[k] for k in ("X", "Y", "Z")})
    t0 = time.time()
    g = run_gcode(L, report_dt=report_dt, start_machine=mach(sa), probe_map=probe_contact_map(tw, points),
                  probe_gate=kw.get("port", PROBE_PORT))
    path = check_path(tw, g, probe_port=kw.get("port", PROBE_PORT))
    per = 2 if kw.get("two_touch", True) else 1
    pr = g["probes"]
    out = []
    for k, (x, y) in enumerate(points):
        hits = pr[k * per:(k + 1) * per]
        if len(hits) < per or not all(h["ok"] for h in hits):
            out.append(dict(table=(x, y), z=None, ok=False)); continue
        bp = [ball_point(axes_of(h["pos"])) for h in hits]
        out.append(dict(table=(round(bp[-1][0], 4), round(bp[-1][1], 4)), z=round(bp[-1][2] - BALL["radius"], 4),
                        z_fast=round(bp[0][2] - BALL["radius"], 4), ok=True))
    end = axes_of(g["machine"][-1]) if len(g["machine"]) else sa
    tw.sb._set(dict(end, P=0.0))
    return dict(points=out, ok=bool(all(p["ok"] for p in out) and not path["crashes"] and not path["out_of_travel"]
                                     and not g["errors"] and not g["alarms"]),
                duration_s=round(g["duration_s"], 2), program=L, path=path,
                controller=dict(errors=g["errors"][:10], alarms=g["alarms"][:5]), wall_s=round(time.time() - t0, 1))


def _main():
    ap = argparse.ArgumentParser(description="產生探棒連續探測 G-code（G53 機械座標）")
    ap.add_argument("--points", help='工作台座標 "x,y x,y ..."')
    ap.add_argument("--grid", help="x0,y0,x1,y1（工作台座標）")
    ap.add_argument("--n", default="3x3", help="格點數 NxM（配 --grid）")
    ap.add_argument("--top", type=float, required=True, help="預估表面 z（工作台座標，台面 110）")
    ap.add_argument("--clear", type=float, default=5.0); ap.add_argument("--search", type=float, default=15.0)
    ap.add_argument("--fast", type=float, default=300); ap.add_argument("--slow", type=float, default=50)
    ap.add_argument("-o", "--out", default="probe_grid.nc")
    a = ap.parse_args()
    if a.points:
        pts = [tuple(map(float, p.split(","))) for p in a.points.split()]
    else:
        x0, y0, x1, y1 = map(float, a.grid.split(",")); nx, ny = map(int, a.n.lower().split("x"))
        pts = [(x, y) for j, y in enumerate(np.linspace(y0, y1, ny))
               for x in (np.linspace(x0, x1, nx) if j % 2 == 0 else np.linspace(x1, x0, nx))]
    L = probe_program(pts, a.top, clear=a.clear, search=a.search, fast=a.fast, slow=a.slow)
    open(a.out, "w", encoding="utf-8").write("\n".join(L) + "\n")
    print(f"{len(pts)} points -> {a.out} ({len(L)} lines)")


if __name__ == "__main__":
    _main()

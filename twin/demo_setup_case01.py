"""
demo_setup_case01.py — 完整上機流程演練：校刀 → 量工件高度 → 拍全景 → 修 G-code → grblHAL 加工 → 刀具檢查

    python3 twin/demo_setup_case01.py [--tag v7s] [nc] [--out DIR] [--video] [--no-fault] [--naive]

預設用縮小版 case01（tag v7s：80 × 80 × 5 底座 + R19 半球，毛坯 82 × 82 × 25，和 CNC-DESIGN sandbox 的工件同高，
頂面在相機焦平面範圍內）。--tag v6 = 原版（毛坯 36 高，相機只能離焦拍）。尺寸讀 claude_case01/out/stage1_<tag>.json。

情境（真相，agent 不知道）：毛坯實際位置偏了 (+2.37, −1.84) mm、歪 0.6°、底下墊了 2 mm 犧牲板；
T1 伸出 41.27、T2 伸出 33.60（名目都是 40）；T2 在半球螺旋精修中途斷掉 1.8 mm（--no-fault 關掉）。
agent 只知道名目值：毛坯尺寸、放在台面 (−40, −40) 附近、刀具伸出約 40。

--naive：另外用名目值（不量測）直接跑一次，看會發生什麼。
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from cnc_twin import CNCTwin, MAN                    # noqa: E402
from setup_session import SetupSession              # noqa: E402
from gcode_postprocess import sanitize_comments     # noqa: E402
sys.path.insert(0, os.path.join(HERE, "..", "claude_case01"))
import case_geom                                    # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("nc", nargs="?", default=None, help="預設 claude_case01/out/case01_<tag>arc.nc")
ap.add_argument("--tag", default="v7s")
ap.add_argument("--out", default=os.path.join(HERE, "out", "setup_case01"))
ap.add_argument("--video", action="store_true")
ap.add_argument("--no-fault", action="store_true")
ap.add_argument("--naive", action="store_true")
a = ap.parse_args()
a.nc = a.nc or os.path.join(HERE, "..", "claude_case01", "out", f"case01_{a.tag}arc.nc")
os.makedirs(a.out, exist_ok=True)
G = case_geom.from_tag(a.tag)

# ---------------------------------------------------------------- 名目值（agent 知道的）
STOCK_MIN = tuple(G.stock[:3])                                      # 設計座標（case01 Job）
STOCK_SIZE = tuple(G.stock[k + 3] - G.stock[k] for k in range(3))
NOMINAL_ORIGIN = (-40.0, -40.0, 110.0)                              # 設計原點大約在工作台這裡
NOMINAL_STICKOUT = 40.0
# ---------------------------------------------------------------- 真相（只有 twin 知道）
TRUE_ORIGIN = (-37.63, -41.84, 112.0)                               # 底下墊 2 mm
TRUE_YAW = 0.6
TRUE_TOOLS = {1: dict(kind="flat", d=6, flute=22, stickout=41.27),
              2: dict(kind="ball", d=6, flute=22, stickout=33.60)}



def op_lines(nc, name):
    """工序 name 在 nc 裡的行號範圍"""
    L = open(nc, encoding="utf-8").read().split("\n")
    i0 = next(i for i, l in enumerate(L) if l.startswith("(Begin operation: " + name))
    i1 = next((i for i in range(i0 + 1, len(L)) if L[i].startswith("(Begin operation:")), len(L))
    return i0 + 1, i1


if not a.no_fault:
    l0, l1 = op_lines(a.nc, "T2_07")
    TRUE_TOOLS[2].update(break_at_line=(l0 + l1) // 2, break_loss=1.8)     # 半球螺旋精修中途


def make_twin():
    tw = CNCTwin()
    tw.set_tools({k: dict(v) for k, v in TRUE_TOOLS.items()})
    tw.set_stock(size=STOCK_SIZE, work_min=STOCK_MIN, work_origin_table=TRUE_ORIGIN, yaw=TRUE_YAW)
    for nm, cx, cy in (("clamp_w", -16, 40), ("clamp_e", 96, 40), ("clamp_s", 40, -16), ("clamp_n", 40, 96)):
        sx, sy = (12, 30) if nm in ("clamp_w", "clamp_e") else (30, 12)
        tw.add_fixture(nm, size=(sx, sy, 12), centre_work=(cx, cy))
    return tw


def case01_design(xs, ys):
    """case01 設計高度（設計座標）：底座 + 半球（case_geom）；底座外是外框留的 0.15 肉厚"""
    X, Y = np.meshgrid(xs, ys)
    r2 = (X - G.cx) ** 2 + (Y - G.cy) ** 2
    z = np.where(r2 < G.R ** 2, G.base + np.sqrt(np.clip(G.R ** 2 - r2, 0, None)), G.base)
    inside = (X >= 0) & (X <= G.size) & (Y >= 0) & (Y <= G.size)
    return np.where(inside, z, 0.15), X, Y, r2


def compare(tw):
    """加工結果（twin 高度場，0.5 mm）vs 設計：底座平面、半球、整體"""
    hm = tw.hm
    D, X, Y, r2 = case01_design(hm.xs, hm.ys)
    E = hm.H - D
    inner = (X > 1.5) & (X < G.size - 1.5) & (Y > 1.5) & (Y < G.size - 1.5)
    base = inner & (r2 > (G.R + 3) ** 2)
    dome = inner & (r2 < (G.R - 2) ** 2)
    f = lambda m: dict(median=round(float(np.median(E[m])), 3), min=round(float(E[m].min()), 3), max=round(float(E[m].max()), 3))
    return dict(base_plane=f(base), dome=f(dome), overcut_cells=int((E[inner] < -0.1).sum()), cells=int(inner.sum()))


nc_src = os.path.join(a.out, "case01_src.nc")
lines, _ = sanitize_comments(open(a.nc, encoding="utf-8").read().split("\n"))
open(nc_src, "w", encoding="utf-8").write("\n".join(lines))
REPORT = dict(tag=a.tag, model=G.as_dict(), stock=G.stock,
              truth=dict(origin=TRUE_ORIGIN, yaw=TRUE_YAW, stickout={k: v["stickout"] for k, v in TRUE_TOOLS.items()},
                         fault=None if a.no_fault else f"T2 breaks 1.8 mm at line {TRUE_TOOLS[2]['break_at_line']}"))

if a.naive:
    tw = make_twin()
    ses = SetupSession(tw, os.path.join(a.out, "naive"))
    nc_n = ses.adjust_gcode(nc_src, os.path.join(a.out, "case01_naive.nc"), NOMINAL_ORIGIN, {1: NOMINAL_STICKOUT, 2: NOMINAL_STICKOUT},
                            note="nominal values, nothing measured")
    t0 = time.time(); r = ses.run(nc_n)
    REPORT["naive"] = dict(ok=r["ok"], stopped=r["stopped"], first=(r["crashes"] or r["fixture_hits"] or r["out_of_travel"] or [None])[0],
                           wall_s=round(time.time() - t0, 1))
    print("NAIVE:", json.dumps(REPORT["naive"], default=str)[:600])

tw = make_twin()
ses = SetupSession(tw, a.out)
T0 = time.time()
# 1. 校刀
ts = {n: ses.tool_setting(n, NOMINAL_STICKOUT) for n in sorted(TRUE_TOOLS)}
print("1 tool setting:", {n: (r["stickout"], r["diameter"], r["tries"]) for n, r in ts.items()})
# 2. 探棒量工件高度：名目毛坯頂面，在毛坯 −X−Y 那一側取三點（刀子會在探針右後方 43.5 / 53 mm，不能壓在毛坯上方太低）
ox, oy, oz = NOMINAL_ORIGIN
pts = [(ox + 10, oy + 10), (ox + 30, oy + 8), (ox + 8, oy + 30)]
pr = ses.probe_points(pts, z_top_guess=oz + STOCK_SIZE[2] + 6)          # 連續探測（一支 G-code）；預估頂面再高 6（墊板未知）
zs = [p["z"] for p in pr["points"]]
top = float(np.mean(zs))
print("2 probe top z:", zs, "-> flatness", round(max(zs) - min(zs), 4), f"({pr['duration_s']} s machine time)")
# 3. 全景（名目毛坯 ±10 mm）
x0, y0 = ox + STOCK_MIN[0] - 10, oy + STOCK_MIN[1] - 10
pano = ses.panorama_fly(x0, y0, x0 + STOCK_SIZE[0] + 20, y0 + STOCK_SIZE[1] + 20, z_focus=top)    # 飛拍 60 mm/s
st = pano["stock"]
print("3 panorama:", pano["images"], "images; stock", st["centre"], st["size"], "yaw", st["yaw"], "; fixtures", len(pano["fixtures"]),
      "; defocus", pano["defocus_mm"], "mm;", pano["duration_s"], "s machine time, blur", pano["blur_um_max"], "um")
(oxm, oym), yaw_m = ses.origin_from_rect(st, STOCK_MIN)
origin_m = (oxm, oym, round(top - (STOCK_MIN[2] + STOCK_SIZE[2]), 4))
# 4. 修 G-code
nc_adj = ses.adjust_gcode(nc_src, os.path.join(a.out, "case01_setup.nc"), origin_m, {n: r["stickout"] for n, r in ts.items()}, yaw=yaw_m)
meas = dict(origin=origin_m, yaw=yaw_m, stickout={n: r["stickout"] for n, r in ts.items()}, probe=zs, stock_rect=st,
            probe_time_s=pr["duration_s"], panorama_time_s=pano["duration_s"], panorama_images=pano["images"], blur_um=pano["blur_um_max"],
            fixtures=pano["fixtures"], defocus_mm=pano["defocus_mm"], measure_wall_s=round(time.time() - T0, 1))
err = dict(origin=[round(m - t, 4) for m, t in zip(origin_m, TRUE_ORIGIN)], yaw=round(yaw_m - TRUE_YAW, 4),
           stickout={n: round(meas["stickout"][n] - TRUE_TOOLS[n]["stickout"], 4) for n in TRUE_TOOLS})
print("4 measured origin", origin_m, "yaw", yaw_m, "| error vs truth", err)
# 5. 加工
t0 = time.time()
rep = ses.run(nc_adj, video=os.path.join(a.out, "run.mp4") if a.video else None, video_every_s=4.0, report_dt=0.02)
print(f"5 run: ok={rep['ok']} stopped={rep['stopped']} errors={rep['controller']['n_errors']} {rep['duration_min']} min "
      f"tool events {rep['tool_events']} wall {time.time() - t0:.0f}s")
# 6. 刀具檢查
chk = {n: ses.tool_check(n) for n in sorted(TRUE_TOOLS)}
print("6 tool check:", {n: (c["status"], c["d_length"]) for n, c in chk.items()})
cmp_ = compare(tw)
print("result vs design:", cmp_)
REPORT.update(measured=meas, error=err, run={k: rep[k] for k in ("ok", "stopped", "duration_min", "manual_tool_changes", "crashes",
                                                                   "fixture_hits", "out_of_travel", "tool_events", "clearance_warnings",
                                                                   "removed_mm3", "video", "controller")},
              tool_check=chk, result_vs_design=cmp_, log=[dict(what=l["what"], ok=l["ok"], time_s=l["time_s"]) for l in ses.log])
json.dump(REPORT, open(os.path.join(a.out, "report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
print("report", os.path.join(a.out, "report.json"))

"""
view_twin.py — 用 MuJoCo 互動視窗即時播放 v14 機台加工（可旋轉、縮放、暫停、調速）

    python twin/view_twin.py [nc] [--speed 40] [--setup clamps|vise] [--stock 82,82,36]

- 機台、夾具、刀具與 demo_case01.py 相同（完美對位）。毛坯高度場邊播邊切，主軸頭照軌跡移動。
- 軌跡直接取自 G-code（gcode_parser，G2/G3 已插補），依各段 F 與 G0 = 3000 mm/min 計時，
  所以可以立刻開始播放（grblHAL 的精確軌跡與碰撞檢查請用 demo_case01.py / fc_twin.py）。
- 操作：滑鼠左鍵拖曳旋轉、右鍵平移、滾輪縮放；空白鍵 暫停/繼續；+/- 加速/減速；R 從頭重播；E 描邊（零件真實邊界，先跑 freecadcmd twin/fc_edges.py）開 / 關；
  J 暫停播放改成手動寸動（方向鍵 X/Y、PageUp/PageDown Z、[ ] 寸動量，或右邊 Control 滑桿），再按 J 回到播放。
  Windows 不需設定；Linux 需要有顯示器（不能用 MUJOCO_GL=egl）。
"""
import argparse
import math
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
if os.environ.get("MUJOCO_GL") in ("egl", "osmesa"):      # 互動視窗需要 glfw
    del os.environ["MUJOCO_GL"]
os.environ["MUJOCO_GL"] = "glfw"

import numpy as np                                  # noqa: E402
import mujoco                                       # noqa: E402
import mujoco.viewer                                # noqa: E402
from cnc_twin import CNCTwin                        # noqa: E402
from gcode_parser import parse_nc                   # noqa: E402
from heightmap_sim import Tool                      # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("nc", nargs="?", default=os.path.join(HERE, "..", "claude_case01", "out", "case01_v6arc.nc"))
ap.add_argument("--speed", type=float, default=40.0, help="播放倍速（機台時間 / 實際時間）")
ap.add_argument("--setup", default="clamps", choices=["clamps", "vise"])
ap.add_argument("--stock", default="82,82,36", help="毛坯尺寸 X,Y,Z（工件座標從 -1,-1,0 起）")
ap.add_argument("--rapid", type=float, default=3000.0, help="G0 速度 mm/min（只影響播放計時）")
a = ap.parse_args()

# ---------------------------------------------------------------- 機台設定（同 demo_case01）
sx, sy, sz = (float(v) for v in a.stock.split(","))
tw = CNCTwin()
tw.set_tools({1: dict(kind="flat", d=6, flute=22, stickout=40), 2: dict(kind="ball", d=6, flute=22, stickout=40)})
tw.set_stock(size=(sx, sy, sz), work_min=(-1, -1, 0), work_origin_table=(-40, -40, 110))
if a.setup == "vise":
    tw.add_fixture("jaw_left", size=(12, 100, 8), centre_work=(-7, 40))
    tw.add_fixture("jaw_right", size=(12, 100, 8), centre_work=(sx + 5, 40))
else:
    for nm, cx, cy in (("clamp_w", -16, 40), ("clamp_e", sx + 14, 40), ("clamp_s", 40, -16), ("clamp_n", 40, sy + 14)):
        w, h = (12, 30) if nm in ("clamp_w", "clamp_e") else (30, 12)
        tw.add_fixture(nm, size=(w, h, 12), centre_work=(cx, cy))
tw.edges = True                                     # 描邊（CAD 真實邊界，E 切換）
tw._build()
m, d = tw.sb.m, tw.sb.d
hf_id = m.hfield("STOCK_hf").id
from view_common import Jog, keep_vis_flags, hide_stand, nice_lighting, toggle_edges   # noqa: E402
hide_stand(m, d)                                    # 只畫 CNC 本體
nice_lighting(m)                                    # 陰影平滑（只影響檢視）
jog = Jog(tw)                                       # J：暫停播放、手動寸動
H0 = tw.hm.H.copy()

# ---------------------------------------------------------------- 軌跡（工件座標 + 時間）
moves, ops = parse_nc(a.nc)
tools_in = sorted({mv["tool"] for mv in moves if mv["tool"] in tw.tools})
first_tool = tools_in[0] if tools_in else 1
seg = []                        # (t0, t1, p0, p1, tool, op, g)
t = 0.0
for mv in moves:
    n = mv["tool"] if mv["tool"] in tw.tools else first_tool
    L = math.dist(mv["p0"], mv["p1"])
    if L < 1e-9:
        continue
    f = a.rapid if mv["g"] == 0 else (mv.get("f") or 1000.0)
    dt = L / f * 60.0
    seg.append((t, t + dt, np.array(mv["p0"]), np.array(mv["p1"]), n, mv["op"], mv["g"]))
    t += dt
T_END = t
print(f"{len(seg)} 段，播放計時 {T_END / 60:.1f} min（機台時間），倍速 {a.speed:g}x → 約 {T_END / a.speed:.0f} s")
print("操作：空白鍵 暫停/繼續、+/- 調速、R 重播、E 描邊、J 手動寸動；滑鼠拖曳旋轉、滾輪縮放")

state = dict(paused=False, speed=a.speed, reset=False)


def on_key(key):
    if jog.key(key):                                # J 切換寸動；寸動中方向鍵、[ ]、Home 給寸動
        return
    if key == 32:                                   # space
        state["paused"] = not state["paused"]
    elif key in (61, 334):                          # '=' / keypad +
        state["speed"] *= 1.5; print(f"speed {state['speed']:.0f}x")
    elif key in (45, 333):                          # '-' / keypad -
        state["speed"] /= 1.5; print(f"speed {state['speed']:.0f}x")
    elif key == 82:                                 # 'R'
        state["reset"] = True
    elif key == 69:                                 # 'E' 描邊 開 / 關
        toggle_edges(m)


def tool_of(n, lost=False):
    tl = tw.tools[n]
    return Tool(tl["kind"], tl["d"] / 2, tl.get("corner_r", 0))


def set_pose(p, n):
    if tw._active != n:
        tw._activate(n)
    ax = tw.axes_for(float(p[0]), float(p[1]), float(p[2]), n)
    tw.sb._set(ax)
    mujoco.mj_forward(m, d)
    return ax


with mujoco.viewer.launch_passive(m, d, key_callback=on_key) as v:
    v.opt.geomgroup[3] = 0                          # 不畫紅色碰撞方塊
    v.cam.lookat[:] = [-0.0, -0.03, 0.15]
    v.cam.distance = 0.45; v.cam.azimuth = 120; v.cam.elevation = -28
    k = 0                                           # 目前段落索引
    sim_t = 0.0
    last = time.time()
    last_op = None
    jog_on = False
    cur_pose = (seg[0][2], seg[0][4])
    with v.lock():
        set_pose(seg[0][2], seg[0][4])
    while v.is_running():
        now = time.time(); wall_dt = now - last; last = now
        if jog.active:                              # 手動寸動：播放暫停
            with v.lock():
                texts = jog.update(tw._active or first_tool)
            v.set_texts(texts)
            jog_on = True
            keep_vis_flags(v)
            v.sync(); time.sleep(1 / 60)
            continue
        if jog_on:                                  # 離開寸動：回到播放位置
            jog_on = False
            v.set_texts([])
            with v.lock():
                set_pose(cur_pose[0], cur_pose[1])
        if state["reset"]:
            tw.hm.H[:] = H0; k = 0; sim_t = 0.0; state["reset"] = False
        if not state["paused"] and k < len(seg):
            sim_t += wall_dt * state["speed"]
            with v.lock():
                while k < len(seg) and seg[k][1] <= sim_t:          # 走完的段落整段切掉
                    t0, t1, p0, p1, n, op, g = seg[k]
                    tw.hm.carve(tuple(p0), tuple(p1), tool_of(n))
                    k += 1
                if k < len(seg):
                    t0, t1, p0, p1, n, op, g = seg[k]
                    u = (sim_t - t0) / max(t1 - t0, 1e-9)
                    p = p0 + (p1 - p0) * min(max(u, 0.0), 1.0)
                    tw.hm.carve(tuple(p0), tuple(p), tool_of(n))     # 目前段落切到現在位置
                    set_pose(p, n); cur_pose = (p, n)
                    if op != last_op:
                        print(f"[{sim_t / 60:5.1f} min] {op}  (T{n})"); last_op = op
                tw._upload_stock()
            v.update_hfield(hf_id)
            if k >= len(seg):
                print(f"完成：{T_END / 60:.1f} min（機台時間）。按 R 重播，或關閉視窗。")
        keep_vis_flags(v)
        v.sync()
        time.sleep(1 / 60)

"""
view_jog.py — 自己動 X/Y/Z（手動寸動）看機台：鍵盤或右邊 Control 滑桿，即時顯示座標與干涉

    python twin/view_jog.py [--setup clamps|vise] [--stock 82,82,36] [--tool 1]

- 鍵盤（機械座標 MPos 方向，跟 grblHAL 一樣）：
    ←/→ = X−/X+    ↑/↓ = Y+/Y−    PageUp/PageDown = Z+/Z−
    [ / ] = 寸動量 0.1 / 1 / 10 mm 切換    Home = 回到 0,0,0    E = 描邊 開/關
- 右邊 Control 面板的 aX / aY / aZ / aP（探棒伸出）/ aC（稜鏡蓋）滑桿也可以直接拉，單位是 m。
  注意 aY 是工作台的方向：工作台往 +Y = 刀相對工件往 −Y，所以 MPos Y = −aY。
- view_twin.py / view_setup.py 播放中也可以按 J 切到寸動（從目前位置接手），再按 J 回到播放。
- 左上角顯示 MPos、刀尖的工件座標（G54，毛坯左下角上緣 = 0）；碰到東西時列出碰撞的零件（紅字）。
  刀碰到毛坯也會列出（這個檢視不切削）。
"""
import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
if os.environ.get("MUJOCO_GL") in ("egl", "osmesa"):
    del os.environ["MUJOCO_GL"]
os.environ["MUJOCO_GL"] = "glfw"

import mujoco                                       # noqa: E402
import mujoco.viewer                                # noqa: E402
from cnc_twin import CNCTwin                        # noqa: E402
from view_common import Jog, keep_vis_flags, hide_stand, nice_lighting, toggle_edges   # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--setup", default="clamps", choices=["clamps", "vise"])
ap.add_argument("--stock", default="82,82,36")
ap.add_argument("--tool", type=int, default=1, choices=[1, 2])
a = ap.parse_args()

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
tw.edges = True
tw._build()
m, d, sb = tw.sb.m, tw.sb.d, tw.sb
hide_stand(m, d)
nice_lighting(m)
tw._activate(a.tool)

jog = Jog(tw, active=True)


def on_key(key):
    if key == 74:                                   # 這支只有寸動，J 不切換
        return
    if not jog.key(key) and key == 69:              # E
        toggle_edges(m)


print("鍵盤：←→ X、↑↓ Y、PageUp/PageDown Z、[ ] 寸動量、Home 歸零、E 描邊；或拉右邊 Control 的 aX/aY/aZ 滑桿")
with mujoco.viewer.launch_passive(m, d, key_callback=on_key) as v:
    v.opt.geomgroup[3] = 0
    v.cam.lookat[:] = [0.0, -0.03, 0.15]
    v.cam.distance = 0.6; v.cam.azimuth = 120; v.cam.elevation = -25
    while v.is_running():
        with v.lock():
            texts = jog.update(a.tool)
        v.set_texts(texts)
        keep_vis_flags(v)
        v.sync()
        time.sleep(1 / 60)

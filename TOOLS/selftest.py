"""
selftest.py — TOOLS 自我測試（以 case01 半球為基準）。需 freecadcmd：
    freecadcmd.exe selftest.py
檢查：
  1. target_heightmap 從實體算出的高度場 vs 解析半球公式（差 <= 三角化弦高）
  2. analytic_paths 球面螺旋 / 球根清角的刀位幾何（球心距離 = R + r，平底刀相切）
  3. heightmap_sim 對單一球刀刀位的切削形狀（解析解）
  4. gcode_parser 圓弧插補弦高
"""
import os, sys, math, tempfile, functools
print = functools.partial(print, flush=True)
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np

fails = []


def check(name, cond, detail=""):
    print(f"[{'PASS' if cond else ' NG '}] {name} {detail}")
    if not cond:
        fails.append(name)


# 1. target_heightmap
import FreeCAD as App, Part
from target_heightmap import heightmap_from_shape
box = Part.makeBox(80, 80, 10)
hemi = Part.makeSphere(25, App.Vector(40, 40, 10), App.Vector(0, 0, 1), 0, 90)
shape = box.fuse(hemi).removeSplitter()
res = 0.2
xs = -1 + (np.arange(410) + 0.5) * res; ys = xs.copy()
h, part = heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.002)
X, Y = np.meshgrid(xs, ys)
r2 = (X - 40) ** 2 + (Y - 40) ** 2
inside = (X > 0.3) & (X < 79.7) & (Y > 0.3) & (Y < 79.7)
ha = np.where(r2 < 625, 10 + np.sqrt(np.clip(625 - r2, 0, None)), 10.0)
far_from_edge = inside & (np.abs(np.sqrt(r2) - 25) > 0.3)       # 球根交界斜率無限大處不比
d = (h - ha)[far_from_edge]
check("target_heightmap vs 解析半球", d.min() > -0.01 and d.max() < 1e-6, f"diff [{d.min():.4f}, {d.max():.4f}] mm")
check("target_heightmap part mask", part[inside].all() and not part[(X < -0.3) | (X > 80.3)].any())

# 2. analytic paths
from analytic_paths import Sphere, sphere_spiral, sphere_root_flat_contours
from gcode_parser import parse_nc
sp = Sphere(40, 40, 10, 25, 10)
lines, info = sphere_spiral(sp, 3.0, theta_start_deg=90, scallop=0.003)
tmp = os.path.join(tempfile.gettempdir(), "_selftest.nc")
open(tmp, "w").write("(Begin operation: S)\nM6 T2\n" + "\n".join(lines))
mv, _ = parse_nc(tmp)
devs = [math.sqrt((m["p1"][0] - 40) ** 2 + (m["p1"][1] - 40) ** 2 + (m["p1"][2] + 3 - 10) ** 2) - 28
        for m in mv if m["g"] == 1 and m["p1"][2] < 35]
check("sphere_spiral 球心在 R+r 球面", max(abs(x) for x in devs) < 1e-3, f"max |dev| {max(abs(x) for x in devs):.5f}; {info}")
check("sphere_spiral 最低點 = z_floor", abs(min(m["p1"][2] for m in mv) - 10) < 1e-3)
root = sphere_root_flat_contours(sp, 3.0, z_top=13, dz=0.2)
open(tmp, "w").write("(Begin operation: R)\nM6 T1\n" + "\n".join(root))
mv, _ = parse_nc(tmp)
bad = 0
for m in mv:
    if m["g"] == 1:
        x, y, z = m["p1"]
        if 10 <= z <= 13:
            rr = math.hypot(x - 40, y - 40)
            if rr < sp.r_at(z) + 3 - 1e-3:
                bad += 1
check("sphere_root_flat_contours 不侵入球面", bad == 0, f"{bad} 點侵入")

# 3. heightmap_sim 單點球刀
from heightmap_sim import HeightMap, Tool
hm = HeightMap(-5, -5, 5, 5, 10.0, 0.05)
hm.carve((0, 0, 5), (0, 0, 5), Tool("ball", 3.0))
Xh, Yh = np.meshgrid(hm.xs, hm.ys)
d2 = Xh ** 2 + Yh ** 2
exp = np.where(d2 <= 9, 5 + 3 - np.sqrt(np.clip(9 - d2, 0, None)), 10.0)
check("heightmap_sim 球刀包絡", np.abs(hm.H - np.minimum(exp, 10)).max() < 1e-9)

# 4. gcode_parser 弦高
open(tmp, "w").write("G0 X10 Y0 Z0\nG2 X10 Y0 I-10 J0\n")
mv, _ = parse_nc(tmp, arc_tol=0.0005)
sag = max(10 - math.hypot((m["p0"][0] + m["p1"][0]) / 2, (m["p0"][1] + m["p1"][1]) / 2) for m in mv if m.get("arc"))
check("gcode_parser 整圈圓弧弦高 <= 0.0005", sag <= 0.0005 + 1e-9, f"sag {sag:.6f}")

print("SELFTEST:", "OK" if not fails else f"NG {fails}")

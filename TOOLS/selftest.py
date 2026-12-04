"""
selftest.py — TOOLS 自我測試（以 case01 半球為基準）。需 freecadcmd：
    freecadcmd.exe selftest.py
檢查：
  1. target_heightmap 從實體算出的高度場 vs 解析半球公式（差 <= 三角化弦高）
  2. analytic_paths 球面螺旋 / 球根清角的刀位幾何（球心距離 = R + r，平底刀相切）
  3. heightmap_sim 對單一球刀刀位的切削形狀（解析解）
  4. gcode_parser 圓弧插補弦高
  5. dome_spiral 整顆球面螺旋（刀位、切向進刀、頂點降速、F 單位、高度場殘料）
  6. fc_dome_spiral 在雙刀 Job 中建立 Custom 工序，後處理後 F 單位正確
  7. surface_spiral.CLField 刀尖高度 vs 解析解（含近垂直壁）
  8. surface_spiral 在小半球上：不入料、到底面、最後等高圈、切向進刀
  9. fc_surface_spiral 從實體面建立 Custom 工序（雙刀 Job）
 10. cl_paths.waterline_paths 精確等高線（小半球：球心偏差在 [-0.002, +0.005]，對照 OCL 外偏 0.04~0.35）
 11. cl_paths.scallop_paths 多峰（兩峰 + 分離小凸起）：找到所有峰、不入料、到底面、底面不被切低
 12. gcode_postprocess.fit_arcs 圓弧擬合：螺旋圓（Z 線性下降）擬合成 G2/G3，解析後的點仍在容差內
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

# 5. dome_spiral（純 Python）：球心在 R+r 球面、頂點 → z_floor、進刀弧相切且不入料、頂點降速、F 單位
from dome_spiral import dome_spiral
from heightmap_sim import simulate
lines, info = dome_spiral(sp, 3.0, scallop=0.005, feed=900, plunge=300)
open(tmp, "w").write("(Begin operation: D)\nM6 T2\n" + "\n".join(lines))
mv, _ = parse_nc(tmp)
g1 = [m for m in mv if m["g"] == 1]
cd = [math.dist((m["p1"][0], m["p1"][1], m["p1"][2] + 3), (40, 40, 10)) - 28 for m in g1]
check("dome_spiral 無任何 G1 進入 R+r 球面內", min(cd) > -1e-3, f"min dev {min(cd):.5f}")
check("dome_spiral 最低點 = z_floor、通過頂點",
      abs(min(m["p1"][2] for m in g1) - 10) < 1e-3 and min(math.hypot(m["p1"][0] - 40, m["p1"][1] - 40) for m in g1) < 0.01)
# 進刀弧最後一段方向 = 螺旋第一段方向（相切）
i0 = next(i for i, m in enumerate(g1) if abs(cd[i]) < 1e-4)
def _dir(m):
    v = [b - a for a, b in zip(m["p0"], m["p1"])]; n = math.sqrt(sum(c * c for c in v)); return [c / n for c in v]
cosang = sum(a * b for a, b in zip(_dir(g1[i0]), _dir(g1[i0 + 1])))
check("dome_spiral 切向進刀（進刀弧末段與螺旋首段夾角 < 5°）", cosang > math.cos(math.radians(5)), f"cos {cosang:.4f}")
fs = [m["f"] for m in g1 if m["f"]]
check("dome_spiral 頂點降速（頂點 0.5F、坡面 F）", min(f for f in fs if f > 300) == 450 and max(fs) == 900,
      f"F {sorted(set(fs))[:3]}...{max(fs)}")
l2, _ = dome_spiral(sp, 3.0, scallop=0.005, feed=900, plunge=300, feed_units="mm/s")
check("dome_spiral feed_units=mm/s 寫 F/60", any(" F15.0000" in x for x in l2) and not any(" F900" in x for x in l2))
sim = simulate(mv, {2: Tool("ball", 3.0)}, (14, 14, 9, 66, 66, 36), res=0.2, feeds={2: 900}, center_xy=(40, 40))
Xs, Ys = np.meshgrid(sim.hm.xs, sim.hm.ys)
Rr = np.hypot(Xs - 40, Ys - 40)
e = (np.sqrt(Rr ** 2 + (sim.hm.H - 10) ** 2) - 25)[Rr < 24]
check("dome_spiral 高度場：零過切、殘料 <= scallop + 量化", e.min() > -0.003 and e.max() < 0.0065 and not sim.gouges,
      f"[{e.min():+.4f}, {e.max():+.4f}] gouges {len(sim.gouges)}")

# 6. fc_dome_spiral（FreeCAD）：從球面建立 Custom 工序，後處理後 F = 900（不是 54000）
import Path.Main.Job as PathJob
from cam_helpers import setup_tc, add_tool_controller, post_grbl
from fc_dome_spiral import add_dome_spiral_op, sphere_from_face
doc = App.newDocument("selftest_dome")
tgt = doc.addObject("Part::Feature", "Target"); tgt.Shape = shape; doc.recompute()
job = PathJob.Create("Job", [tgt])
setup_tc(job.Tools.Group[0], "T1", 1, 6.0, 12000, 1200, 300)
tc2 = add_tool_controller(job, "ballend.fcstd", "T2 Ball", 2, 6.0, 16000, 900, 300)   # 兩把刀：測無頭多刀
model = job.Model.Group[0]
fsph = next(f"Face{i+1}" for i, f in enumerate(model.Shape.Faces) if f.Surface.__class__.__name__ == "Sphere")
spf, th_top = sphere_from_face(model.Shape.getElement(fsph))
check("fc_dome_spiral sphere_from_face", abs(spf.R - 25) < 1e-6 and abs(spf.z_floor - 10) < 1e-6 and th_top == 90.0,
      f"{spf} theta_top {th_top}")
op, finfo = add_dome_spiral_op(job, tc2, base=model, face=fsph, scallop=0.005, name="DomeSpiral")
check("fc_dome_spiral 建立 Custom 工序", op.ToolController == tc2 and finfo["cmds"] > 1000 and op in job.Operations.Group,
      f"cmds {finfo['cmds']}")
ncp = os.path.join(tempfile.gettempdir(), "_selftest_dome.nc")
post_grbl(job, ncp)
mv, _ = parse_nc(ncp)
fs = [m["f"] for m in mv if m["g"] == 1 and m["op"] == "DomeSpiral" and m["f"]]
check("fc_dome_spiral 後處理 F 單位正確", fs and max(fs) == 900.0 and min(fs) == 300.0, f"F [{min(fs) if fs else None}, {max(fs) if fs else None}]")
App.closeDocument(doc.Name)

# 7. CLField 刀尖高度（R10 半球，含近垂直壁）
from surface_spiral import CLField, surface_spiral
rs = 0.1
gx_ = -1 + (np.arange(int(42 / rs)) + .5) * rs
Gx, Gy = np.meshgrid(gx_, gx_)
q2 = (Gx - 20) ** 2 + (Gy - 20) ** 2
Hs = np.where(q2 < 100, 10 + np.sqrt(np.clip(100 - q2, 0, None)), 10.0)
qq = np.sqrt(np.clip(100 - q2, 1e-6, None))
GX_ = np.where(q2 < 100, -(Gx - 20) / qq, 0.0); GY_ = np.where(q2 < 100, -(Gy - 20) / qq, 0.0)
gm = np.hypot(GX_, GY_); sc = np.where(gm > 60, 60 / np.maximum(gm, 1e-9), 1.0)
fld = CLField(Hs, -1, -1, rs, 3.0, outside_z=0, GX=GX_ * sc, GY=GY_ * sc)
rng = np.random.default_rng(1)
rq = np.sqrt(rng.random(3000)) * 12.9; aq = rng.random(3000) * 2 * np.pi
xq, yq = 20 + rq * np.cos(aq), 20 + rq * np.sin(aq)
exact = np.where(rq < 13, 10 + np.sqrt(np.clip(169 - rq ** 2, 0, None)) - 3, 10.0)
exact = np.maximum(exact, 10.0)
dz = fld.tip(xq, yq) - exact
reach = rq < 13 * math.cos(math.radians(15))          # 接觸點仰角 > 15°（近垂直壁的最邊緣不比上限）
check("CLField 刀尖高度：全區不低估（不過切）", dz.min() > -0.002, f"min diff {dz.min():+.4f}")
dn = dz * np.sqrt(np.clip(1 - (rq / 13) ** 2, 0, 1))       # 垂直誤差 → 法向（球心）誤差
check("CLField 刀尖高度：可達區法向誤差 < 0.005", np.abs(dn[reach]).max() < 0.005, f"normal diff [{dn[reach].min():+.4f}, {dn[reach].max():+.4f}]")

# 8. surface_spiral 小半球：不入料、到底、最後等高圈、切向進刀
ls_, inf_ = surface_spiral(fld, (20, 20), 0.005, z_floor=10.0, n_rays=120, feed=900, plunge=300)
open(tmp, "w").write("(Begin operation: S)\nM6 T2\n" + "\n".join(ls_))
mv, _ = parse_nc(tmp)
g1 = [m for m in mv if m["g"] == 1]
cd = [math.dist((m["p1"][0], m["p1"][1], m["p1"][2] + 3), (20, 20, 10)) - 13 for m in g1]
check("surface_spiral 不入料（球心不進入 R+r 球面）", min(cd) > -0.002, f"min {min(cd):+.4f}; {inf_['loops']} loops")
check("surface_spiral 到底面 z_floor", abs(min(m["p1"][2] for m in g1) - 10) < 2e-3, f"minZ {min(m['p1'][2] for m in g1):.4f}")
fz = inf_["final_rev_z"]
check("surface_spiral 最後一圈等高（= z_floor）", fz[0] >= 10 - 1e-4 and fz[1] - 10 <= 2e-3, f"z {fz}")
i0 = next(i for i, m in enumerate(g1) if abs(cd[i]) < 2e-3)
cosang = sum(a * b for a, b in zip(_dir(g1[i0]), _dir(g1[i0 + 1])))
check("surface_spiral 切向進刀（夾角 < 8°）", cosang > math.cos(math.radians(8)), f"cos {cosang:.4f}")

# 9. fc_surface_spiral：從實體面建立工序，F 單位正確
from fc_surface_spiral import add_surface_spiral_op
doc = App.newDocument("selftest_surf")
small = Part.makeBox(40, 40, 10).fuse(Part.makeSphere(10, App.Vector(20, 20, 10), App.Vector(0, 0, 1), 0, 90)).removeSplitter()
tgt = doc.addObject("Part::Feature", "Target"); tgt.Shape = small; doc.recompute()
job = PathJob.Create("Job", [tgt])
setup_tc(job.Tools.Group[0], "T1", 1, 6.0, 12000, 1200, 300)
tc2 = add_tool_controller(job, "ballend.fcstd", "T2 Ball", 2, 6.0, 16000, 900, 300)
model = job.Model.Group[0]
fsph = next(f"Face{i+1}" for i, f in enumerate(model.Shape.Faces) if f.Surface.__class__.__name__ == "Sphere")
op, sinfo = add_surface_spiral_op(job, tc2, model, [fsph], name="SurfSpiral", scallop=0.005, n_rays=120)
check("fc_surface_spiral 中心 / 底面自動偵測", abs(sinfo["center"][0] - 20) < 0.2 and abs(sinfo["center"][1] - 20) < 0.2 and abs(sinfo["z_floor"] - 10) < 1e-6,
      f"center {sinfo['center']} z_floor {sinfo['z_floor']} ({sinfo['total_secs']} s)")
ncp = os.path.join(tempfile.gettempdir(), "_selftest_surf.nc")
post_grbl(job, ncp)
mv, _ = parse_nc(ncp)
g1 = [m for m in mv if m["g"] == 1 and m["op"] == "SurfSpiral"]
fs = [m["f"] for m in g1 if m["f"]]
cd = [math.dist((m["p1"][0], m["p1"][1], m["p1"][2] + 3), (20, 20, 10)) - 13 for m in g1]
check("fc_surface_spiral F 單位正確、不入料", fs and max(fs) == 900.0 and min(cd) > -0.003,
      f"F max {max(fs) if fs else None}, centre dev min {min(cd):+.4f}")
App.closeDocument(doc.Name)

# 10. 精確等高線（沿用第 7 項的 R10 半球 CLField）
from cl_paths import cl_grid, waterline_paths, scallop_paths, ball_envelope
cgx, cgy, CT = cl_grid(fld, 3, 3, 37, 37, 0.25)
lw, iw = waterline_paths(fld, cgx, cgy, CT, 18.0, 11.0, 1.0)
open(tmp, "w").write("(Begin operation: W)\nM6 T2\n" + "\n".join(lw))
mv, _ = parse_nc(tmp)
cdw = [math.dist((m["p1"][0], m["p1"][1], m["p1"][2] + 3), (20, 20, 10)) - 13 for m in mv
       if m["g"] == 1 and abs(m["p1"][2] - round(m["p1"][2])) < 1e-6 and 11 <= m["p1"][2] <= 18]
check("waterline_paths 球心偏差：不入料 > -0.002、殘料側 < 0.005（同第 7 項高度場精度）",
      cdw and min(cdw) > -0.002 and max(cdw) < 0.005,
      f"[{min(cdw):+.5f}, {max(cdw):+.5f}], {iw['levels']} levels")

# 11. 等殘料精修：多峰
def _bmp(X_, Y_, cx_, cy_, a_, b_, h_):
    q_ = ((X_ - cx_) / a_) ** 2 + ((Y_ - cy_) / b_) ** 2
    return np.where(q_ < 1, h_ * (1 - q_) ** 2, 0.0)
rm = 0.1
mx_ = -1 + (np.arange(int(62 / rm)) + .5) * rm; my_ = -1 + (np.arange(int(42 / rm)) + .5) * rm
MX, MY = np.meshgrid(mx_, my_)
HM = 10 + _bmp(MX, MY, 16, 20, 12, 10, 6) + _bmp(MX, MY, 33, 20, 9, 8, 4) + _bmp(MX, MY, 51, 20, 6, 6, 3)
gyM, gxM = np.gradient(HM, rm, rm)
fm = CLField(HM, -1, -1, rm, 3.0, outside_z=0, GX=gxM, GY=gyM)
sgx, sgy, ST = cl_grid(fm, 0, 0, 60, 40, 0.25)
lsm, ism = scallop_paths(fm, sgx, sgy, ST, 10.0, 0.01)
open(tmp, "w").write("(Begin operation: C)\nM6 T2\n" + "\n".join(lsm))
mv, _ = parse_nc(tmp)
check("scallop_paths 找到 3 個峰（2 個分離區）", ism["peaks"] == 3 and ism["roots"] == 2, f"peaks {ism['peaks']} roots {ism['roots']}")
hmm = HeightMap(-1, -1, 61, 41, 30.0, rm)
feat = HM > 10.001
hmm.H[:] = np.where(feat, HM + 0.2, HM)
for m in mv:
    hmm.carve(m["p0"], m["p1"], Tool("ball", 3.0))
ev = hmm.H - HM
check("scallop_paths 不入料、到底面、底面不被切低", ev.min() > -0.01 and abs(min(m["p1"][2] for m in mv if m["g"] == 1) - 10) < 2e-3,
      f"min err {ev.min():+.4f}")
check("scallop_paths 曲面都有切到（無 > 0.15 的未加工區）", float((ev[feat] > 0.15).mean()) < 0.001,
      f"untouched {100 * float((ev[feat] > 0.15).mean()):.3f}%")

# 12. 圓弧擬合
from gcode_postprocess import fit_arcs
hel = [(40 + 10 * math.cos(math.radians(a_)), 40 + 10 * math.sin(math.radians(a_)), 20.0 - a_ / 360) for a_ in range(0, 721, 3)]
L0 = ["(Begin operation: A)", "M6 T2", "G0 X50 Y40 Z25", "G1 X50.0000 Y40.0000 Z20.0000 F900"] + \
     [f"G1 X{x_:.4f} Y{y_:.4f} Z{z_:.4f}" for x_, y_, z_ in hel[1:]] + ["G0 Z30"]
L1, sa = fit_arcs(L0, 0.002)
open(tmp, "w").write("\n".join(L1))
mv, _ = parse_nc(tmp)
rdev = max(abs(math.hypot(m["p1"][0] - 40, m["p1"][1] - 40) - 10) for m in mv if m["g"] == 1 and m["p1"][2] < 20.01)
zend = [m["p1"][2] for m in mv if m["g"] == 1][-1]
check("fit_arcs 螺旋圓擬合成 G2/G3、解析後半徑誤差 < 0.002、終點正確",
      sa["arcs"] >= 3 and len(L1) < 20 and rdev < 0.002 and abs(zend - 18.0) < 1e-3,
      f"{len(L0)} -> {len(L1)} lines, {sa['arcs']} arcs, radial dev {rdev:.5f}")

# 13. 註解括號（grblHAL 註解內有巢狀括號會回 error:93，之後每一行都拒收）
from gcode_postprocess import sanitize_comments
sc_in = ["(dome spiral @ (40,40,10) R25)", "G1 X1 (a) Y2", "(unclosed", "stray) G0 Z5", "G1 X2",
         "(dome spiral R25 c40,40,10) zf 10 est 13.96 min)"]                  # FreeCAD 後處理吃掉內層 ( 的樣子
sc_out, sc_n = sanitize_comments(sc_in)
check("sanitize_comments 巢狀→方括號、補齊不成對括號、一般行不動",
      sc_out == ["(dome spiral @ [40,40,10] R25)", "G1 X1 (a) Y2", "(unclosed)", "stray G0 Z5", "G1 X2",
                "(dome spiral R25 c40,40,10] zf 10 est 13.96 min)"] and sc_n == 4,
      f"{sc_out} n={sc_n}")

print("SELFTEST:", "OK" if not fails else f"NG {fails}")

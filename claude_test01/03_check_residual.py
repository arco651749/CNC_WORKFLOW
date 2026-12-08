"""
Stage 3 - 03_check_residual.py（test01，呼叫 ../TOOLS/residual_check.py）
目標幾何、Tier 1 規則、分區、公差都在這裡。用法: freecadcmd.exe 03_check_residual.py <tag>
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, HERE)
import numpy as np
import residual_check as RC
import case_geom as G

OUT = os.path.join(HERE, "out")
args = [a for a in sys.argv[1:] if not a.endswith(".py")]
TAG = args[0] if args else "raw"
st2 = json.load(open(os.path.join(OUT, f"stage2_{TAG}.json"), encoding="utf-8"))
H = np.load(os.path.join(OUT, f"heightmap_{TAG}.npy"))
res = 0.1
xs = G.STOCK[0] + (np.arange(H.shape[1]) + 0.5) * res
ys = G.STOCK[1] + (np.arange(H.shape[0]) + 0.5) * res
LX, LY, ZB, ZT = G.LX, G.LY, G.BASE, G.ZTOP
CX, CY, BR, FR, ZF = G.CX, G.CY, G.BR, G.FR, G.Z_FILLET0
RT = BR - FR                                              # 頂平面半徑 12
PER = dict(enabled=True, skin=0.0, last=False)
try:
    PER.update(json.load(open(os.path.join(OUT, f"stage1_{TAG.replace('arc','').replace('opt','')}.json"), encoding="utf-8"))["cfg"]["perimeter"])
except Exception as e:
    print("stage1 cfg 讀不到，用預設", e)
SKIN = PER["skin"]
print(f"perimeter: {PER}")


def target(X, Y):
    inside = (X >= 0) & (X <= LX) & (Y >= 0) & (Y <= LY)
    r = np.hypot(X - CX, Y - CY)
    fil = ZF + np.sqrt(np.clip(FR ** 2 - (r - RT) ** 2, 0, None))
    h = np.where(r < RT, ZT, np.where(r < BR, fil, ZB))
    return np.where(inside, h, SKIN)


def normal_error(X, Y, H, h):
    """圓角區 = 到環面距離（球心環 r=12, z=11, 半徑 3）；其餘 = 垂直誤差"""
    r = np.hypot(X - CX, Y - CY)
    e = H - h
    d_tor = np.sqrt((r - RT) ** 2 + (H - ZF) ** 2) - FR
    return np.where((r >= RT) & (r < BR) & (H >= ZF), d_tor, e)


gate = RC.Gate()
print("== Tier 1: toolpath coverage ==")
S = st2["op_stats"]
rules = [
    dict(name="T1 頂面掃平深度", op="T1_01", key="minZ", eq=ZT),
    dict(name=f"T1 肩部精修到 Z{ZB:g}", op="T1_03", key="minZ", eq=ZB),
    dict(name=f"T1 凸台壁清角到 Z{ZB:g}", op="T1_05", key="minZ", eq=ZB),
    dict(name="T1 凸台壁刀心半徑 = 18 (maxR)", op="T1_05", key="maxR", ge=BR + 3.0),
    dict(name="T2 曲面螺旋通過凸台軸心 (minR)", op="T2_07", key="minR", le=0.05),
    dict(name=f"T2 曲面螺旋刀尖到圓角起點下緣 (minZ >= Z{ZF-3:g})", op="T2_07", key="minZ", ge=ZF - FR - 0.001),
    dict(name="T2 曲面螺旋最低刀尖未過深 (minZ <= 8.6)", op="T2_07", key="minZ", le=ZF - FR + 0.6),
    dict(name="T2 曲面螺旋到頂平面 (maxZ)", op="T2_07", key="maxZ", ge=ZT - 0.01),
]
PO = "T1_09" if PER["last"] else "T1_04"
if PER["enabled"]:
    rules += [
        dict(name=f"外框精修到留肉厚 Z{SKIN}", op=PO, key="minZ", eq=SKIN),
        dict(name="外框偏置 = R (X min)", op=PO, key="minX", eq=-3.0, tol=0.01),
        dict(name="外框偏置 = R (X max)", op=PO, key="maxX", eq=LX + 3.0, tol=0.01),
        dict(name="外框偏置 = R (Y min)", op=PO, key="minY", eq=-3.0, tol=0.01),
        dict(name="外框偏置 = R (Y max)", op=PO, key="maxY", eq=LY + 3.0, tol=0.01),
    ]
    if PER["last"]:
        rules.append(dict(name=f"外框粗銑到留肉厚 Z{SKIN}", op="T1_08", key="minZ", eq=SKIN))
if PER["last"]:
    for k, v in S.items():
        if not k.startswith(("T1_04", "T1_08", "T1_09")) and v["g1"]:
            rules.append(dict(name=f"非外框工序不低於 Z{ZB:g}: {k[:24]}", op=k, key="minZ", ge=ZB - 0.001))
FEED_MAX = {1: 1200.0, 2: 900.0}
for k, v in S.items():
    if v.get("maxF") is not None and v["tool"] in FEED_MAX:
        rules.append(dict(name=f"進給上限 {k[:28]}", op=k, key="maxF", le=FEED_MAX[v["tool"]] * 1.001))
RC.check_coverage(S, rules, gate)
if PER["enabled"] and PER["last"]:
    last = [k for k, v in S.items() if v["g1"]][-1]
    gate("外框排在程式最後", last.startswith("T1_09"), f"最後一道 G1 工序 = {last}")

print("== Tier 2: overcut ==")
F = RC.full_field_errors(H, xs, ys, target, normal_error_fn=normal_error)
X, Y = F["X"], F["Y"]
R = np.hypot(X - CX, Y - CY)
inside = (X >= 0) & (X <= LX) & (Y >= 0) & (Y <= LY)
near = (X > -0.15) & (X < LX + 0.15) & (Y > -0.15) & (Y < LY + 0.15)
F["wall"] = (inside & ((X < 0.15) | (X > LX - 0.15) | (Y < 0.15) | (Y > LY - 0.15))) | (~inside & near) \
    | (np.abs(R - BR) < 0.15)                          # 底座四周、凸台壁（高度跳變）不評
RC.overcut_check(F, gate, tol=0.010)
gate("快速移動撞刀 (G0 入料)", st2["rapid_gouge_count"] == 0,
     f"{st2['rapid_gouge_count']} 次 " + json.dumps(st2["rapid_gouges"][:3], ensure_ascii=False))

try:
    import Mesh
    mesh = Mesh.Mesh(os.path.join(OUT, f"cut_{TAG}_in.stl"))
    P = np.array([[p.x, p.y, p.z] for p in mesh.Points]); px, py, pz = P.T
    pr = np.hypot(px - CX, py - CY)
    dom = (pr < RT - 0.5) & (pz > ZT - 2)
    d = pz[dom] - ZT
    gate("PathSim 粗篩 (頂平面, 門檻 2.5×0.12)", d.min() > -0.30, f"n={dom.sum()} 高度誤差 [{d.min():.3f}, {d.max():.3f}]")
except Exception as e:
    print("PathSim 粗篩略過:", e)

print("== Tier 3: regional residual ==")
valid = ~F["wall"]
corner = ~near & (((X < 0) | (X > LX)) & ((Y < 0) | (Y > LY)))
regions = {
    "outer_stock": ~near & ~corner, "corners": corner,
    "shoulder": inside & valid & (R >= BR + 0.15), "boss_top": inside & valid & (R < RT),
    "fillet": inside & valid & (R >= RT) & (R < BR),
    "wall_foot": inside & (R >= BR + 0.15) & (R < BR + 0.6),
}
tol = dict(outer_stock=0.02, corners=0.02, shoulder=0.02, boss_top=0.02, fillet=0.03, wall_foot=0.03)
regional = RC.regional_report(F, regions, tol, gate)
rings = RC.ring_profile(F, (CX, CY), BR + 5, mask=inside)
RC.save_error_map(F, os.path.join(OUT, f"errormap_{TAG}.png"), f"test01 [{TAG}] full-field error map")
RC.write_result(os.path.join(OUT, f"stage3_{TAG}.json"), gate, tag=TAG, regional=regional, rings=rings,
                est_minutes=st2.get("est_minutes"))
print("VERDICT:", gate.verdict)

"""
Stage 3 - 03_check_residual.py（case01，呼叫 ../TOOLS/residual_check.py）
本檔只放「這個案例專屬」的東西：目標幾何、Tier 1 規則、分區定義、公差。
用法: freecadcmd.exe 03_check_residual.py <tag>
"""
import os, sys, json, math
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
import numpy as np
import residual_check as RC

OUT = os.path.join(HERE, "out")
args = [a for a in sys.argv[1:] if not a.endswith(".py")]
TAG = args[0] if args else "raw"
st2 = json.load(open(os.path.join(OUT, f"stage2_{TAG}.json"), encoding="utf-8"))
H = np.load(os.path.join(OUT, f"heightmap_{TAG}.npy"))
res = 0.1
xs = -1 + (np.arange(H.shape[1]) + 0.5) * res
ys = -1 + (np.arange(H.shape[0]) + 0.5) * res
C, RS = (40.0, 40.0, 10.0), 25.0


def target(X, Y):
    inside = (X >= 0) & (X <= 80) & (Y >= 0) & (Y <= 80)
    r2 = (X - C[0]) ** 2 + (Y - C[1]) ** 2
    h = np.where(r2 < RS ** 2, C[2] + np.sqrt(np.clip(RS ** 2 - r2, 0, None)), 10.0)
    return np.where(inside, h, 0.0)


def normal_error(X, Y, H, h):
    """解析精確法向誤差：球面區 = 到球心距離 - R；球根帶 = 到設計實體距離；其餘 = 垂直誤差"""
    R = np.hypot(X - C[0], Y - C[1])
    inside = (X >= 0) & (X <= 80) & (Y >= 0) & (Y <= 80)
    dist_c = np.sqrt(R ** 2 + (H - C[2]) ** 2) - RS
    e = H - h
    e = np.where(inside & (R < RS), dist_c, e)
    root = inside & (R >= RS) & (R < 28.5)
    return np.where(root, np.minimum(np.maximum(dist_c, 0), H - 10), e)


gate = RC.Gate()
print("== Tier 1: toolpath coverage ==")
RC.check_coverage(st2["op_stats"], [
    dict(name="T1 頂面掃平深度", op="T1_01", key="minZ", eq=35.0),
    dict(name="T1 肩部精修到 Z10", op="T1_03", key="minZ", eq=10.0),
    dict(name="T1 外框到 Z0", op="T1_04", key="minZ", eq=0.0),
    dict(name="T1 外框偏置 = R (X min)", op="T1_04", key="minX", eq=-3.0, tol=0.01),
    dict(name="T1 外框偏置 = R (X max)", op="T1_04", key="maxX", eq=83.0, tol=0.01),
    dict(name="T2 上半球到頂點 (maxZ)", op="T2_05", key="maxZ", ge=34.99),
    dict(name="T2 上半球到頂點 (minR)", op="T2_05", key="minR", le=0.5),
    dict(name="T2 下半球到 Z10", op="T2_06", key="minZ", eq=10.0, tol=0.005),
    dict(name="T2 下半球球心半徑 >= 27.8", op="T2_06", key="maxR", ge=27.8),
], gate)
S = st2["op_stats"]
up = next((v for k, v in S.items() if k.startswith("T2_05")), {})
lo = next((v for k, v in S.items() if k.startswith("T2_06")), {})
ov = lo.get("maxZ", 0) - up.get("minZ", 99)
gate("T2 上下半球重疊 >= 1 mm (Z)", ov >= 1.0, f"overlap={ov:.2f} mm")

print("== Tier 2: overcut ==")
F = RC.full_field_errors(H, xs, ys, target, normal_error_fn=normal_error)
# 垂直牆：底座四周 0.15 mm 帶（高度跳變）不評
X, Y = F["X"], F["Y"]
inside = (X >= 0) & (X <= 80) & (Y >= 0) & (Y <= 80)
near = (X > -0.15) & (X < 80.15) & (Y > -0.15) & (Y < 80.15)
F["wall"] = (inside & ((X < 0.15) | (X > 79.85) | (Y < 0.15) | (Y > 79.85))) | (~inside & near)
RC.overcut_check(F, gate, tol=0.010)
gate("快速移動撞刀 (G0 入料)", st2["rapid_gouge_count"] == 0,
     f"{st2['rapid_gouge_count']} 次 " + json.dumps(st2["rapid_gouges"][:3], ensure_ascii=False))

# PathSim 粗篩（門檻 2.5×體素）
try:
    import Mesh
    mesh = Mesh.Mesh(os.path.join(OUT, f"cut_{TAG}_in.stl"))
    P = np.array([[p.x, p.y, p.z] for p in mesh.Points]); px, py, pz = P.T
    pr = np.hypot(px - 40, py - 40)
    dom = (px > 0.3) & (px < 79.7) & (py > 0.3) & (py < 79.7) & (pr < 24.0) & (pz > 10.5)
    d = np.sqrt(pr[dom] ** 2 + (pz[dom] - 10) ** 2) - 25
    gate("PathSim 粗篩 (球面頂點, 門檻 2.5×0.12)", d.min() > -0.30, f"n={dom.sum()} 法向誤差 [{d.min():.3f}, {d.max():.3f}]")
except Exception as e:
    print("PathSim 粗篩略過:", e)

print("== Tier 3: regional residual ==")
R = np.hypot(X - 40, Y - 40)
valid = ~F["wall"]
on_dome = inside & (R < 25)
z45 = 10 + 25 * math.sin(math.radians(45))
Hz = F["h"] + F["err_v"]
corner = ~near & (((X < 0) | (X > 80)) & ((Y < 0) | (Y > 80)))
regions = {
    "outer_stock": ~near & ~corner, "corners": corner,
    "shoulder": inside & valid & (R >= 28.5), "dome_root": inside & valid & (R >= 25) & (R < 28.5),
    "lower_dome": on_dome & (Hz < z45), "upper_dome": on_dome & (Hz >= z45),
}
tol = dict(outer_stock=0.02, corners=0.02, shoulder=0.02, upper_dome=0.03, lower_dome=0.03, dome_root=0.05)
regional = RC.regional_report(F, regions, tol, gate)
rings = RC.ring_profile(F, (40, 40), 30, mask=inside)
RC.save_error_map(F, os.path.join(OUT, f"errormap_{TAG}.png"), f"case01 [{TAG}] full-field error map")
RC.write_result(os.path.join(OUT, f"stage3_{TAG}.json"), gate, tag=TAG, regional=regional, rings=rings,
                est_minutes=st2.get("est_minutes"))
print("VERDICT:", gate.verdict)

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
sys.path.insert(0, HERE)
import case_geom

OUT = os.path.join(HERE, "out")
args = [a for a in sys.argv[1:] if not a.endswith(".py")]
TAG = args[0] if args else "raw"
st2 = json.load(open(os.path.join(OUT, f"stage2_{TAG}.json"), encoding="utf-8"))
H = np.load(os.path.join(OUT, f"heightmap_{TAG}.npy"))
res = 0.1
xs = -1 + (np.arange(H.shape[1]) + 0.5) * res
ys = -1 + (np.arange(H.shape[0]) + 0.5) * res
G = case_geom.from_tag(TAG)
C, RS, ZB, L = (G.cx, G.cy, G.base), G.R, G.base, G.size     # 原版 (40, 40, 10), 25, 10, 80
RB = G.root_band                                             # 球根帶外緣（原版 28.5）
# 外框設定取自 Stage 1（留肉厚 = 外框外側的目標高度；外框是否最後銑）
PER = dict(enabled=True, skin=0.0, last=False)
PER.update(case_geom.stage1_cfg(TAG, OUT).get("perimeter", {}))
SKIN = PER["skin"]
print(f"perimeter: {PER}")


def target(X, Y):
    inside = (X >= 0) & (X <= L) & (Y >= 0) & (Y <= L)
    r2 = (X - C[0]) ** 2 + (Y - C[1]) ** 2
    h = np.where(r2 < RS ** 2, C[2] + np.sqrt(np.clip(RS ** 2 - r2, 0, None)), ZB)
    return np.where(inside, h, SKIN)


def normal_error(X, Y, H, h):
    """解析精確法向誤差：球面區 = 到球心距離 - R；球根帶 = 到設計實體距離；其餘 = 垂直誤差"""
    R = np.hypot(X - C[0], Y - C[1])
    inside = (X >= 0) & (X <= L) & (Y >= 0) & (Y <= L)
    dist_c = np.sqrt(R ** 2 + (H - C[2]) ** 2) - RS
    e = H - h
    e = np.where(inside & (R < RS), dist_c, e)
    root = inside & (R >= RS) & (R < RB)
    return np.where(root, np.minimum(np.maximum(dist_c, 0), H - ZB), e)


gate = RC.Gate()
print("== Tier 1: toolpath coverage ==")
S = st2["op_stats"]
DOME = any(k.startswith("T2_07") for k in S)          # cfg dome.enabled：整顆一條螺旋取代 T2_05 + T2_06
rules = [
    dict(name="T1 頂面掃平深度", op="T1_01", key="minZ", eq=G.ztop),
    dict(name=f"T1 肩部精修到 Z{ZB:g}", op="T1_03", key="minZ", eq=ZB),
    dict(name=f"T1 球根清角到 Z{ZB:g}", op="T1_05", key="minZ", eq=ZB),
]
PO = "T1_09" if PER["last"] else "T1_04"            # 外框精修工序
if PER["enabled"]:
    rules += [
        dict(name=f"外框精修到留肉厚 Z{SKIN}", op=PO, key="minZ", eq=SKIN),
        dict(name="外框偏置 = R (X min)", op=PO, key="minX", eq=-3.0, tol=0.01),
        dict(name="外框偏置 = R (X max)", op=PO, key="maxX", eq=L + 3.0, tol=0.01),
    ]
    if PER["last"]:
        rules.append(dict(name=f"外框粗銑到留肉厚 Z{SKIN}", op="T1_08", key="minZ", eq=SKIN))
# 除外框外，任何工序都不得低於底座頂 Z10（外框最後銑時，工件在精修期間必須和料框連在一起）
if PER["last"]:
    for k, v in S.items():
        if not k.startswith(("T1_04", "T1_08", "T1_09")) and v["g1"]:
            rules.append(dict(name=f"非外框工序不低於 Z{ZB:g}: {k[:24]}", op=k, key="minZ", ge=ZB - 0.001))
if DOME:
    rules += [
        # maxZ / maxR 會被空中的切向進/退刀弧拉高，不拿來判定；到頂點看 minR，曲面品質由 Tier 2/3 判定
        dict(name="T2 球面螺旋通過頂點 (minR)", op="T2_07", key="minR", le=0.05),
        dict(name=f"T2 球面螺旋到 Z{ZB:g}", op="T2_07", key="minZ", eq=ZB, tol=0.005),
        dict(name=f"T2 球面螺旋球心半徑 >= {RS + 2.8:g}", op="T2_07", key="maxR", ge=RS + 2.8),
    ]
else:
    rules += [
        dict(name="T2 上半球到頂點 (maxZ)", op="T2_05", key="maxZ", ge=G.ztop - 0.01),
        dict(name="T2 上半球到頂點 (minR)", op="T2_05", key="minR", le=0.5),
        dict(name=f"T2 下半球到 Z{ZB:g}", op="T2_06", key="minZ", eq=ZB, tol=0.005),
        dict(name=f"T2 下半球球心半徑 >= {RS + 2.8:g}", op="T2_06", key="maxR", ge=RS + 2.8),
    ]
# 進給上限：抓 Custom 工序 F 單位錯誤（FreeCAD 把 Custom 文字的 F 當 mm/s → F54000 / F72000）
FEED_MAX = {1: 1200.0, 2: 900.0}
for k, v in S.items():
    if v.get("maxF") is not None and v["tool"] in FEED_MAX:
        rules.append(dict(name=f"進給上限 {k[:28]}", op=k, key="maxF", le=FEED_MAX[v["tool"]] * 1.001))
RC.check_coverage(S, rules, gate)
if PER["enabled"] and PER["last"]:
    last = [k for k, v in S.items() if v["g1"]][-1]
    gate("外框排在程式最後", last.startswith("T1_09"), f"最後一道 G1 工序 = {last}")
if not DOME:
    up = next((v for k, v in S.items() if k.startswith("T2_05")), {})
    lo = next((v for k, v in S.items() if k.startswith("T2_06")), {})
    ov = lo.get("maxZ", 0) - up.get("minZ", 99)
    gate("T2 上下半球重疊 >= 1 mm (Z)", ov >= 1.0, f"overlap={ov:.2f} mm")

print("== Tier 2: overcut ==")
F = RC.full_field_errors(H, xs, ys, target, normal_error_fn=normal_error)
# 垂直牆：底座四周 0.15 mm 帶（高度跳變）不評
X, Y = F["X"], F["Y"]
inside = (X >= 0) & (X <= L) & (Y >= 0) & (Y <= L)
near = (X > -0.15) & (X < L + 0.15) & (Y > -0.15) & (Y < L + 0.15)
F["wall"] = (inside & ((X < 0.15) | (X > L - 0.15) | (Y < 0.15) | (Y > L - 0.15))) | (~inside & near)
RC.overcut_check(F, gate, tol=0.010)
gate("快速移動撞刀 (G0 入料)", st2["rapid_gouge_count"] == 0,
     f"{st2['rapid_gouge_count']} 次 " + json.dumps(st2["rapid_gouges"][:3], ensure_ascii=False))

# PathSim 粗篩（門檻 2.5×體素）
try:
    import Mesh
    mesh = Mesh.Mesh(os.path.join(OUT, f"cut_{TAG}_in.stl"))
    P = np.array([[p.x, p.y, p.z] for p in mesh.Points]); px, py, pz = P.T
    pr = np.hypot(px - C[0], py - C[1])
    dom = (px > 0.3) & (px < L - 0.3) & (py > 0.3) & (py < L - 0.3) & (pr < RS - 1.0) & (pz > ZB + 0.5)
    d = np.sqrt(pr[dom] ** 2 + (pz[dom] - ZB) ** 2) - RS
    gate("PathSim 粗篩 (球面頂點, 門檻 2.5×0.12)", d.min() > -0.30, f"n={dom.sum()} 法向誤差 [{d.min():.3f}, {d.max():.3f}]")
except Exception as e:
    print("PathSim 粗篩略過:", e)

print("== Tier 3: regional residual ==")
R = np.hypot(X - C[0], Y - C[1])
valid = ~F["wall"]
on_dome = inside & (R < RS)
z45 = ZB + RS * math.sin(math.radians(45))
Hz = F["h"] + F["err_v"]
corner = ~near & (((X < 0) | (X > L)) & ((Y < 0) | (Y > L)))
regions = {
    "outer_stock": ~near & ~corner, "corners": corner,
    "shoulder": inside & valid & (R >= RB), "dome_root": inside & valid & (R >= RS) & (R < RB),
    "lower_dome": on_dome & (Hz < z45), "upper_dome": on_dome & (Hz >= z45),
}
tol = dict(outer_stock=0.02, corners=0.02, shoulder=0.02, upper_dome=0.03, lower_dome=0.03, dome_root=0.05)
regional = RC.regional_report(F, regions, tol, gate)
rings = RC.ring_profile(F, (C[0], C[1]), RS + 5, mask=inside)
RC.save_error_map(F, os.path.join(OUT, f"errormap_{TAG}.png"), f"case01 [{TAG}] full-field error map")
RC.write_result(os.path.join(OUT, f"stage3_{TAG}.json"), gate, tag=TAG, regional=regional, rings=rings,
                est_minutes=st2.get("est_minutes"))
print("VERDICT:", gate.verdict)

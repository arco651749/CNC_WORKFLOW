"""
Stage 1 - 01_generate_toolpath.py（test01：70x50x6 底座 + D30x8 圓柱凸台，頂邊 R3 圓角）
用法: set CASE_CFG=cfg.json ; freecadcmd.exe 01_generate_toolpath.py
輸出: out/test01_<tag>.FCStd, out/test01_<tag>.nc, out/stage1_<tag>.json
工序: T1_01 頂面掃平 -> T1_02 Adaptive 粗銑 -> T1_03 肩部精修 -> T1_05 凸台壁清角(自訂等高)
      -> T2_07 曲面螺旋(頂平面 + R3 圓角) -> T1_08/09 外框(最後, 留肉厚)
"""
import os, sys, json, time, math
import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, HERE)
import case_geom as G
from cam_helpers import setup_tc, add_tool_controller, clear_expr, timed_recompute, post_grbl, using_tc

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
CFG = {
    "tag": "raw",
    "stock_ext": dict(ExtXneg=1, ExtXpos=1, ExtYneg=1, ExtYpos=1, ExtZneg=0, ExtZpos=1),
    "t1": dict(dia=6.0, rpm=12000, feed=1200, plunge=300),
    "t2": dict(dia=6.0, rpm=16000, feed=900, plunge=300),
    "leave_xy": 0.3, "leave_z": 0.3,
    "rough": dict(stepdown=2.0, stepover=25),
    "wall": dict(dz=2.5),
    "spiral": dict(scallop=0.005, final_rev=True, z_floor_margin=0.5),   # z_floor（刀尖）= 圓角起點 - 球刀R + margin：球刀沿垂直壁切線可下到 8.0 但那裡刀尖對 rho 不連續，留 0.5
    "perimeter": dict(skin=0.15, last=True, stepdown=2.5, rough_offset=0.2),
}
_cfg = os.environ.get("CASE_CFG")
if _cfg:
    with open(_cfg, encoding="utf-8") as f:
        for k, v in json.load(f).items():
            if isinstance(v, dict):
                CFG[k].update(v)
            else:
                CFG[k] = v
report = {"cfg": CFG, "ops": []}
PER = CFG["perimeter"]
T0 = time.time()
ZB, ZT, SAFE = G.BASE, G.ZTOP, G.SAFE

# ---------------------------------------------------------------- 模型（STEP，設計座標）
doc = App.newDocument("test01")
shape = Part.read(G.STEP)
target = doc.addObject("Part::Feature", "Target")
target.Shape = shape
doc.recompute()
F_TOP = F_FIL = F_WALL = F_SHO = F_BOT = None
for i, f in enumerate(shape.Faces):
    nm = f"Face{i+1}"
    st = f.Surface.__class__.__name__
    if st == "Toroid":
        F_FIL = nm
    elif st == "Cylinder":
        F_WALL = nm
    elif st == "Plane":
        n = f.normalAt(0, 0)
        z = f.CenterOfMass.z
        if abs(n.z - 1) < 1e-6 and abs(z - ZT) < 1e-6:
            F_TOP = nm
        elif abs(n.z - 1) < 1e-6 and abs(z - ZB) < 1e-6:
            F_SHO = nm
        elif abs(n.z + 1) < 1e-6 and abs(z) < 1e-6:
            F_BOT = nm
print("faces: top", F_TOP, "fillet", F_FIL, "wall", F_WALL, "shoulder", F_SHO, "bottom", F_BOT, "vol", round(shape.Volume, 2))
assert all([F_TOP, F_FIL, F_WALL, F_SHO, F_BOT])
report["target_volume"] = shape.Volume

# ---------------------------------------------------------------- Job / 刀具
import Path.Main.Job as PathJob
import Path.Op.MillFace as OpFace
import Path.Op.Profile as OpProfile
import Path.Op.Adaptive as OpAdaptive
import Path.Op.Custom as OpCustom

job = PathJob.Create("Job", [target])
for k, v in CFG["stock_ext"].items():
    setattr(job.Stock, k, v)
job.Stock.recompute()
model = job.Model.Group[0]
job.SetupSheet.SafeHeightOffset = 2.0
job.SetupSheet.ClearanceHeightOffset = 5.0
t1 = CFG["t1"]
tc1 = setup_tc(job.Tools.Group[0], "T1 6mm Flat", 1, t1["dia"], t1["rpm"], t1["feed"], t1["plunge"])
STOCK_TOP = job.Stock.Shape.BoundBox.ZMax
print("stock", job.Stock.Shape.BoundBox)
assert abs(STOCK_TOP - G.STOCK[5]) < 1e-6

ops_t1, ops_t2 = [], []

# 1. 頂面掃平 15 -> 14
op = OpFace.Create("T1_01_TopFacing")
op.ToolController = tc1
op.BoundaryShape = "Stock"
op.ClearEdges = True
op.Base = [(model, [F_TOP])]
op.ExcludeRaisedAreas = False
clear_expr(op)
op.StartDepth = STOCK_TOP
op.FinalDepth = STOCK_TOP - 1.0
op.StepDown = 1.0
op.StepOver = 50
ops_t1.append(op)

# 2. Adaptive 粗銑（外框最後銑 -> 只到底座頂，Gotcha 17）
r = CFG["rough"]
op = OpAdaptive.Create("T1_02_AdaptiveRough")
op.ToolController = tc1
op.OperationType = "Clearing"
op.Side = "Outside"
op.ModelAwareExperiment = True
op.StepOver = r["stepover"]
op.StockToLeave = CFG["leave_xy"]
op.ZStockToLeave = CFG["leave_z"]
clear_expr(op)
op.StartDepth = STOCK_TOP - 1.0
op.FinalDepth = ZB if PER["last"] else 0.0
op.StepDown = r["stepdown"]
op.Tolerance = 0.1
op.KeepToolDownRatio = 0.0
ops_t1.append(op)

# 3. 肩部平面精修 6.3 -> 6
op = OpFace.Create("T1_03_ShoulderFinish")
op.ToolController = tc1
op.BoundaryShape = "Stock"
op.ClearEdges = True
op.Base = [(model, [F_SHO])]
op.ExcludeRaisedAreas = True
clear_expr(op)
op.StartDepth = ZB + CFG["leave_z"]
op.FinalDepth = ZB
op.StepDown = CFG["leave_z"]
op.StepOver = 30
ops_t1.append(op)

# 5. 凸台圓柱壁清角：T1 等高圓，刀心半徑 = BR + 刀半徑，由圓角起點下方往下到肩部（逆時針 G3 = 順銑）
rt = t1["dia"] / 2
Rc = G.BR + rt
fplunge = t1["plunge"] / 60.0
ffeed = t1["feed"] / 60.0
zs = []
z = G.Z_FILLET0 - CFG["wall"]["dz"]
while z > ZB + 1e-6:
    zs.append(round(z, 3)); z -= CFG["wall"]["dz"]
zs.append(ZB)
lines = ["(T1 boss wall contour)", "G0 Z%.3f" % SAFE, "G0 X%.4f Y%.4f" % (G.CX + Rc + 4, G.CY)]
for zz in zs:
    lines += ["G1 X%.4f Y%.4f F%.3f" % (G.CX + Rc + 4, G.CY, ffeed),
              "G1 Z%.3f F%.3f" % (zz, fplunge),
              "G1 X%.4f Y%.4f F%.3f" % (G.CX + Rc, G.CY, ffeed),
              "G3 X%.4f Y%.4f I%.4f J0 F%.3f" % (G.CX + Rc, G.CY, -Rc, ffeed)]
lines += ["G1 X%.4f Y%.4f F%.3f" % (G.CX + Rc + 4, G.CY, ffeed), "G0 Z%.3f" % SAFE]
op = OpCustom.Create("T1_05_BossWall_Contour")
op.ToolController = tc1
op.Source = "Text"
op.Gcode = lines
ops_t1.append(op)

# 外框 Profile（底面 -> 外框）
def make_perimeter(name, offset, start_z, stepdown):
    op = OpProfile.Create(name)
    op.ToolController = tc1
    op.Side = "Outside"
    op.processPerimeter = True
    op.processHoles = False
    op.processCircles = False
    op.Base = [(model, [F_BOT])]
    clear_expr(op)
    op.StartDepth = start_z
    op.FinalDepth = PER["skin"]
    op.StepDown = stepdown
    op.OffsetExtra = offset
    return op

if not PER["last"]:
    ops_t1.append(make_perimeter("T1_04_PerimeterFinish", 0.0, ZB, ZB))

# 加第二把刀（球刀），之後建 T2 曲面螺旋
t2 = CFG["t2"]
tc2 = add_tool_controller(job, "ballend.fcstd", "T2 6mm Ball", 2, t2["dia"], t2["rpm"], t2["feed"], t2["plunge"])

# 7. 曲面螺旋：頂平面 + R3 圓角（多選相鄰面；中心自動 = 平頂面形心，邊界 = 兩面外框聯集）
#    圓角下面是垂直側壁 → z_floor 給數值 = 圓角下緣 − 球刀 R + margin（FreeCAD_CNC_Workflow.md「球刀精修貼著垂直壁」）；
#    刀尖掉到 z_floor 以下的點由 surface_spiral 拉回（info["floor_clamped"]）
from fc_surface_spiral import add_surface_spiral_op
sp = CFG["spiral"]
op, info = add_surface_spiral_op(job, tc2, model, [F_TOP, F_FIL], name="T2_07_SurfaceSpiral",
                                 z_floor=G.Z_FILLET0 - G.FR + sp["z_floor_margin"], scallop=sp["scallop"], final_rev=sp["final_rev"],
                                 safe_z=SAFE)
print("  spiral centre", info.get("center"), "floor_clamped", info.get("floor_clamped"))
report["spiral_info"] = {k: info.get(k) for k in ("center", "z_floor", "loops", "floor_clamped")}
ops_t2.append(op)
report["surface_spiral"] = info
print("  surface spiral:", {k: v for k, v in info.items() if k != "feed_profile"})

ops_t1b = []
if PER["last"]:
    with using_tc(tc1):
        ops_t1b.append(make_perimeter("T1_08_PerimeterRough", PER["rough_offset"], ZB, PER["stepdown"]))
        ops_t1b.append(make_perimeter("T1_09_PerimeterFinish", 0.0, ZB, ZB - PER["skin"]))
    for op in ops_t1b:
        op.ToolController = tc1

print("recompute ops:")
for op in ops_t1 + ops_t1b:
    timed_recompute(op, report["ops"])

tag = CFG["tag"]
nc_path = os.path.join(OUT, f"test01_{tag}.nc")
gcode = post_grbl(job, nc_path)
doc.saveAs(os.path.join(OUT, f"test01_{tag}.FCStd"))
report.update(nc=nc_path, nc_lines=gcode.count("\n") + 1, secs_total=round(time.time() - T0, 1))
json.dump(report, open(os.path.join(OUT, f"stage1_{tag}.json"), "w", encoding="utf-8"), indent=1, ensure_ascii=False)
print("wrote", nc_path, report["nc_lines"], "lines in", report["secs_total"], "s")

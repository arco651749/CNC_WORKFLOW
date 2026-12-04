"""
Stage 1 - 01_generate_toolpath.py（case01：80x80x10 底座 + R25 凸半球；cfg "model" 可改尺寸，見 case_geom.py；呼叫 ../TOOLS）

用法:  set CASE_CFG=cfg_v4.json   (可選，覆寫 CFG)
       freecadcmd.exe 01_generate_toolpath.py
輸出:  out/case01_<tag>.FCStd, out/case01_<tag>.nc, out/stage1_<tag>.json
"""
import os, sys, json, time
import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, HERE)
import case_geom
from cam_helpers import setup_tc, add_tool_controller, clear_expr, timed_recompute, post_grbl, using_tc
import analytic_paths as AP

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)

CFG = {
    "tag": "raw",
    "model": dict(case_geom.DEFAULT),   # 底座邊長、厚、半球半徑（case_geom.py）
    "stock_ext": dict(ExtXneg=1, ExtXpos=1, ExtYneg=1, ExtYpos=1, ExtZneg=0, ExtZpos=1),
    "t1": dict(dia=6.0, rpm=12000, feed=1200, plunge=300),
    "t2": dict(dia=6.0, rpm=16000, feed=900, plunge=300),
    "leave_xy": 0.3,          # 粗銑側向留量
    "leave_z": 0.3,           # 粗銑底面留量
    # 粗銑：Adaptive（恆定切削負載，模型感知）；keep_down=0 避免穿料 G0
    "rough": dict(enabled=True, stepdown=2.0, stepover=20, model_aware=True, keep_down=0.0),
    # 球根清角：T1 平底刀解析等高（球刀物理上做不出直角根部）
    "root": dict(enabled=True, z_top=None, dz=0.2),     # z_top None = case_geom.root_z_top()（原版 13）
    # 上半球：3D Surface
    "upper": dict(pattern="ZigZag", stepover=6.0, sample=0.5, angle=45.0,
                  boundary_adjust=3.6, final_z=19.0),
    # 下半球 mode: "spiral" = 解析球面螺旋 (Custom op)；"waterline" = FreeCAD OCL Waterline
    "lower": dict(mode="spiral", theta_start=50.0, scallop=0.003, stepdown=0.25, sample=0.25,
                  start_z=28.5, final_z=10.0, boundary_adjust=0.0, algorithm="OCL Dropcutter", lin_defl=None),
    # 整顆球面一條螺旋（TOOLS/fc_dome_spiral）。enabled=True 時取代 upper + lower 兩道 T2 工序
    "dome": dict(enabled=False, scallop=0.005, apex_slowdown=True, beta_ref=20.0, min_ratio=0.5, lead=3.0,
                 final_rev=True),
    # 外框（規劃前必問：料是否已是成品尺寸？要留多少肉厚？）
    #   enabled=False：叫來的料已是成品外形，不銑外框
    #   skin：外框底部留肉厚（工件不會在最後一刀飛出去，下機後再去除），0 = 切穿到 Z0
    #   last=True：外框排在整支程式最後（球刀精修之後再換回 T1），精修期間工件與料框仍連成一體
    "perimeter": dict(enabled=True, skin=0.0, last=False, stepdown=2.5, rough_offset=0.2),
}
_cfg = os.environ.get("CASE_CFG")   # 用環境變數傳設定（freecadcmd 會把 .json 參數當檔案開啟）
if _cfg:
    with open(_cfg, encoding="utf-8") as f:
        for k, v in json.load(f).items():
            if isinstance(v, dict):
                CFG[k].update(v)
            else:
                CFG[k] = v

G = case_geom.from_cfg(CFG)
CFG["model"] = G.as_dict()
report = {"cfg": CFG, "ops": []}
PER = CFG["perimeter"]
T0 = time.time()
ZB, ZT, SAFE = G.base, G.ztop, G.safe
SPHERE = AP.Sphere(cx=G.cx, cy=G.cy, cz=ZB, R=G.R, z_floor=ZB)

# ---------------------------------------------------------------- 模型
doc = App.newDocument("case01")
box = Part.makeBox(G.size, G.size, ZB)
hemi = Part.makeSphere(G.R, App.Vector(G.cx, G.cy, ZB), App.Vector(0, 0, 1), 0, 90)
shape = box.fuse(hemi).removeSplitter()
target = doc.addObject("Part::Feature", "Target")
target.Shape = shape
doc.recompute()
F_TOP = F_SPH = None
for i, f in enumerate(shape.Faces):
    if f.Surface.__class__.__name__ == "Sphere":
        F_SPH = f"Face{i+1}"
    elif abs(f.CenterOfMass.z - ZB) < 1e-6 and abs(f.normalAt(0, 0).z - 1) < 1e-6:
        F_TOP = f"Face{i+1}"
report["target_volume"] = shape.Volume
print("faces: shoulder", F_TOP, "sphere", F_SPH, "vol", round(shape.Volume, 2))

# ---------------------------------------------------------------- Job / 刀具
import Path.Main.Job as PathJob
import Path.Op.MillFace as OpFace
import Path.Op.Profile as OpProfile
import Path.Op.Adaptive as OpAdaptive
import Path.Op.Surface as OpSurface
import Path.Op.Waterline as OpWaterline
import Path.Op.Custom as OpCustom

job = PathJob.Create("Job", [target])
for k, v in CFG["stock_ext"].items():
    setattr(job.Stock, k, v)
job.Stock.recompute()
model = job.Model.Group[0]          # Job 會複製模型，工序要參照這個 clone
job.SetupSheet.SafeHeightOffset = 2.0
job.SetupSheet.ClearanceHeightOffset = 5.0
t1 = CFG["t1"]
tc1 = setup_tc(job.Tools.Group[0], "T1 6mm Flat", 1, t1["dia"], t1["rpm"], t1["feed"], t1["plunge"])
STOCK_TOP = job.Stock.Shape.BoundBox.ZMax
print("stock", job.Stock.Shape.BoundBox)

ops_t1, ops_t2 = [], []

# 1. 頂面掃平 毛坯頂 -> 成品頂（原版 36 -> 35；MillFace 無 Base 時無頭模式刀路為空）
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

# 2. 3D 粗銑：Adaptive 模型感知
if CFG["rough"]["enabled"]:
    r = CFG["rough"]
    op = OpAdaptive.Create("T1_02_AdaptiveRough")
    op.ToolController = tc1
    op.OperationType = "Clearing"
    op.Side = "Outside"
    op.ModelAwareExperiment = r["model_aware"]
    op.StepOver = r["stepover"]
    op.StockToLeave = CFG["leave_xy"]
    op.ZStockToLeave = CFG["leave_z"]
    clear_expr(op)
    op.StartDepth = STOCK_TOP - 1.0
    # 外框最後銑時，粗銑只到底座頂面高度：毛坯每邊只多 1 mm，粗到 Z0 等於粗銑時就把工件切離料框
    op.FinalDepth = ZB if PER["last"] else 0.0
    op.StepDown = r["stepdown"]
    op.Tolerance = 0.1
    op.KeepToolDownRatio = r["keep_down"]
    ops_t1.append(op)

# 3. 底座肩部平面精修 底座頂 + 0.3 -> 底座頂（避讓半球）
op = OpFace.Create("T1_03_ShoulderFinish")
op.ToolController = tc1
op.BoundaryShape = "Stock"
op.ClearEdges = True
op.Base = [(model, [F_TOP])]
op.ExcludeRaisedAreas = True
clear_expr(op)
op.StartDepth = ZB + CFG["leave_z"]
op.FinalDepth = ZB
op.StepDown = CFG["leave_z"]
op.StepOver = 30
ops_t1.append(op)

# 4. 外框側壁精修（不是最後銑的舊排法：Z10 以上圍牆由 Adaptive 清除）
def make_perimeter(name, offset, start_z, stepdown):
    op = OpProfile.Create(name)
    op.ToolController = tc1
    op.Side = "Outside"
    op.processPerimeter = True
    op.processHoles = False
    op.processCircles = False
    op.Base = [(model, ["Face5"])]          # 底面 -> 80x80 外框
    clear_expr(op)
    op.StartDepth = start_z
    op.FinalDepth = PER["skin"]
    op.StepDown = stepdown
    op.OffsetExtra = offset
    return op


if PER["enabled"] and not PER["last"]:
    ops_t1.append(make_perimeter("T1_04_PerimeterFinish", 0.0, ZB, ZB))

# 5. 球根清角（解析，Custom op）
if CFG["root"]["enabled"]:
    rt = CFG["root"]
    op = OpCustom.Create("T1_05_DomeRoot_FlatContour")
    op.ToolController = tc1
    op.Source = "Text"
    op.Gcode = AP.sphere_root_flat_contours(SPHERE, tool_r=t1["dia"] / 2, z_top=rt["z_top"] or G.root_z_top(t1["dia"] / 2),
                                            dz=rt["dz"], safe=SAFE, feed=t1["feed"], plunge=t1["plunge"], feed_units="mm/s")
    ops_t1.append(op)

# T2 球刀工序先用 tc1 建立（避開無頭雙刀 UnboundLocalError），之後再換 tc2
t2 = CFG["t2"]
DOME = CFG["dome"]["enabled"]
if not DOME:
    u = CFG["upper"]
    op = OpSurface.Create("T2_05_UpperDome_Surface")
    op.ToolController = tc1
    op.Base = [(model, [F_SPH])]
    op.ScanType = "Planar"
    op.CutPattern = u["pattern"]
    op.CutPatternAngle = u["angle"]
    op.StepOver = u["stepover"]
    op.SampleInterval = u["sample"]
    op.BoundaryAdjustment = u["boundary_adjust"]
    op.BoundaryEnforcement = True
    op.LayerMode = "Single-pass"
    op.OptimizeLinearPaths = True
    op.OptimizeStepOverTransitions = True
    op.CircularUseG2G3 = False
    clear_expr(op)
    op.StartDepth = ZT
    op.FinalDepth = u["final_z"]
    ops_t2.append(op)

    l = CFG["lower"]
    if l["mode"] == "spiral":
        op = OpCustom.Create("T2_06_LowerDome_Spiral")
        op.ToolController = tc1
        op.Source = "Text"
        lines, info = AP.sphere_spiral(SPHERE, tool_r=t2["dia"] / 2, theta_start_deg=l["theta_start"],
                                       scallop=l["scallop"], safe=SAFE, feed=t2["feed"], plunge=t2["plunge"],
                                       feed_units="mm/s")
        op.Gcode = lines
        report["lower_spiral"] = info
        print("  spiral:", info)
    else:
        op = OpWaterline.Create("T2_06_LowerDome_Waterline")
        op.ToolController = tc1
        op.Base = [(model, [F_SPH])]
        op.Algorithm = l["algorithm"]
        if l["lin_defl"]:
            op.LinearDeflection = l["lin_defl"]; op.AngularDeflection = 0.05
        op.LayerMode = "Multi-pass"
        op.BoundaryAdjustment = l["boundary_adjust"]
        op.SampleInterval = l["sample"]
        op.CutMode = "Climb"
        op.OptimizeLinearPaths = True
        clear_expr(op)
        op.StartDepth = l["start_z"]
        op.FinalDepth = l["final_z"]
        op.StepDown = l["stepdown"]
    ops_t2.append(op)

tc2 = add_tool_controller(job, "ballend.fcstd", "T2 6mm Ball", 2, t2["dia"], t2["rpm"], t2["feed"], t2["plunge"])
for op in ops_t2:
    op.ToolController = tc2

if DOME:   # 整顆球面一條螺旋：直接從模型的球面建立（fc_dome_spiral 自行處理無頭多刀問題）
    from fc_dome_spiral import add_dome_spiral_op
    d = CFG["dome"]
    op, info = add_dome_spiral_op(job, tc2, base=model, face=F_SPH, name="T2_07_DomeSpiral",
                                  scallop=d["scallop"], apex_slowdown=d["apex_slowdown"], beta_ref_deg=d["beta_ref"],
                                  min_feed_ratio=d["min_ratio"], lead_radius=d["lead"], final_rev=d["final_rev"],
                                  safe_z=SAFE)
    ops_t2.append(op)
    report["dome_spiral"] = info
    print("  dome spiral:", {k: v for k, v in info.items() if k != "feed_profile"})

# 外框最後銑：球刀精修之後換回 T1，分層側銑到留肉厚（粗 + 精）
ops_t1b = []
if PER["enabled"] and PER["last"]:
    with using_tc(tc1):
        ops_t1b.append(make_perimeter("T1_08_PerimeterRough", PER["rough_offset"], ZB, PER["stepdown"]))
        ops_t1b.append(make_perimeter("T1_09_PerimeterFinish", 0.0, ZB, ZB - PER["skin"]))
    for op in ops_t1b:
        op.ToolController = tc1

print("recompute ops:")
for op in ops_t1 + ops_t2 + ops_t1b:
    timed_recompute(op, report["ops"])

tag = CFG["tag"]
nc_path = os.path.join(OUT, f"case01_{tag}.nc")
gcode = post_grbl(job, nc_path)
doc.saveAs(os.path.join(OUT, f"case01_{tag}.FCStd"))
report.update(nc=nc_path, nc_lines=gcode.count("\n") + 1, secs_total=round(time.time() - T0, 1))
json.dump(report, open(os.path.join(OUT, f"stage1_{tag}.json"), "w", encoding="utf-8"), indent=1, ensure_ascii=False)
print("wrote", nc_path, report["nc_lines"], "lines in", report["secs_total"], "s")

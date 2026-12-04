"""
compare_spiral.py — 螺旋精修方法比較（需 freecadcmd）

用法: freecadcmd compare_spiral.py hemi|freeform [方法 ...]
  方法省略 = 該案例全部方法；每個方法的結果存成 out/cmp_<case>_<method>.json，最後彙整所有已完成的結果
  hemi     : case01 的 R25 半球（解析解可對照）：dome_spiral / surface_spiral / FreeCAD 內建 3D Surface Spiral
  freeform : case02 自由曲面凸起：surface_spiral / FreeCAD 內建 3D Surface Spiral / 等殘料精修（scallop）
  multipeak: case03 多峰（兩峰鞍部相連 + 分離小凸起）：scallop / surface_spiral
  hemi 另有 waterline（cl_paths 精確等高線）與 ocl_waterline（FreeCAD 內建 OCL Waterline）：比較球心偏差

公平條件：同一模型、同一把 Ø6 球刀（F900 / 下刀 F300）、同一殘料目標（3D 步距 √(8·0.005·3) = 0.346 mm；
內建 Spiral 的 StepOver 設成同樣的 XY 間距），同一份半精加工毛坯（曲面上留 0.3 mm，底面已完成），
都走「FreeCAD Job → grbl 後處理 → 解析 .nc → 高度場模擬」同一條路徑。
評估範圍：曲面本身（殘料、過切，依坡度分帶）＋曲面周圍的底面（不得被切低超過 0.010 mm）；兩者都過、且無快移撞刀才 PASS。
輸出: out/cmp_<case>_<method>.nc, out/cmp_<case>.json, out/cmp_<case>_<method>.png
"""
import os, sys, json, math, time, functools
print = functools.partial(print, flush=True)
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS")); sys.path.insert(0, HERE)
import numpy as np
import FreeCAD as App
import Part

from cam_helpers import setup_tc, add_tool_controller, clear_expr, timed_recompute, post_grbl, using_tc
from gcode_parser import parse_nc
from heightmap_sim import HeightMap, Tool
from target_heightmap import heightmap_from_shape
import residual_check as RC

ARGS = [a for a in sys.argv[1:] if not a.endswith(".py")]
CASE = ARGS[0]
OUT = os.path.join(HERE, "out"); os.makedirs(OUT, exist_ok=True)
SCALLOP, R_TOOL, FEED, PLUNGE = 0.005, 3.0, 900, 300
S3D = math.sqrt(8 * SCALLOP * R_TOOL)

# ------------------------------------------------------------------ 模型
if CASE == "hemi":
    box = Part.makeBox(80, 80, 10)
    hemi = Part.makeSphere(25, App.Vector(40, 40, 10), App.Vector(0, 0, 1), 0, 90)
    shape = box.fuse(hemi).removeSplitter()
    ALL = ["dome", "surface", "builtin", "scallop", "waterline", "ocl_waterline"]
    XY = (-1.0, -1.0, 81.0, 81.0)
elif CASE == "multipeak":
    import freeform_model as FM
    shape = FM.make_part(height_fn=FM.height_multipeak)
    ALL = ["scallop", "surface", "rest"]
    XY = (-1.0, -1.0, 101.0, 81.0)
else:
    import freeform_model as FM
    shape = FM.make_part()
    ALL = ["surface", "builtin", "scallop"]
    XY = (-1.0, -1.0, 101.0, 81.0)
Z_FLOOR = 10.0
METHODS = ARGS[1:] or ALL
doc = App.newDocument("cmp")
target = doc.addObject("Part::Feature", "Target"); target.Shape = shape; doc.recompute()
fname = next(f"Face{i+1}" for i, f in enumerate(shape.Faces) if f.Surface.__class__.__name__ in ("Sphere", "BSplineSurface"))
print(f"case {CASE}: face {fname}, 3D stepover {S3D:.4f}")

import Path.Main.Job as PathJob
import Path.Op.Surface as OpSurface


def new_job(label):
    job = PathJob.Create(label, [target])
    job.Stock.ExtXneg = job.Stock.ExtXpos = job.Stock.ExtYneg = job.Stock.ExtYpos = 1.0
    job.Stock.ExtZneg = 0.0; job.Stock.ExtZpos = 1.0; job.Stock.recompute()
    setup_tc(job.Tools.Group[0], "T1 unused", 1, 6.0, 12000, 1200, 300)
    tc = add_tool_controller(job, "ballend.fcstd", "T2 6mm Ball", 2, 6.0, 16000, FEED, PLUNGE)
    return job, tc, job.Model.Group[0]


results = {}
for meth in METHODS:
    job, tc, model = new_job(f"Job_{meth}")
    t0 = time.time(); info = {}
    if meth == "dome":
        from fc_dome_spiral import add_dome_spiral_op
        op, info = add_dome_spiral_op(job, tc, base=model, face=fname, scallop=SCALLOP, name="M_dome")
    elif meth == "scallop":
        from fc_cl_paths import add_scallop_op
        op, info = add_scallop_op(job, tc, model, [fname], name="M_scallop", scallop=SCALLOP)
    elif meth == "rest":
        # 殘料加工：先 R3 等殘料精修，模擬出在製毛坯，再用 R1 小球刀只做殘料區
        from fc_cl_paths import add_scallop_op, add_rest_op
        op1, info1 = add_scallop_op(job, tc, model, [fname], name="M_scallop_r3", scallop=SCALLOP)
        nc1 = os.path.join(OUT, f"cmp_{CASE}_rest_stage1.nc")
        post_grbl(job, nc1)
        res_s = 0.1
        xs_s = XY[0] + (np.arange(int(round((XY[2] - XY[0]) / res_s))) + 0.5) * res_s
        ys_s = XY[1] + (np.arange(int(round((XY[3] - XY[1]) / res_s))) + 0.5) * res_s
        T_s, part_s = heightmap_from_shape(shape, xs_s, ys_s, floor_z=0.0, deflection=0.002)
        hm_s = HeightMap(XY[0], XY[1], XY[2], XY[3], 40.0, res_s)
        hm_s.H[:] = np.where(part_s & (T_s > Z_FLOOR + 0.001), T_s + 0.3, T_s)
        for m_ in parse_nc(nc1)[0]:
            if m_["tool"] == 2:
                hm_s.carve(m_["p0"], m_["p1"], Tool("ball", R_TOOL))
        tc3 = add_tool_controller(job, "ballend.fcstd", "T3 2mm Ball", 3, 2.0, 20000, 600, 200)
        op, info = add_rest_op(job, tc3, model, [fname], name="M_rest_r1", stock_hm=(hm_s.H, XY[0], XY[1], res_s),
                               rest_tol=0.01, scallop=0.003)
        info["stage1"] = {k: info1[k] for k in ("est_min", "loops", "g1_length")}
    elif meth == "waterline":
        from fc_cl_paths import add_waterline_op
        op, info = add_waterline_op(job, tc, model, [fname], name="M_waterline", dz=0.25, z_top=30.0, z_bottom=12.7)
    elif meth == "ocl_waterline":
        import Path.Op.Waterline as OpWaterline
        with using_tc(tc):
            op = OpWaterline.Create("M_ocl_waterline", parentJob=job)
        op.ToolController = tc
        op.Base = [(model, [fname])]
        op.Algorithm = "OCL Dropcutter"; op.LayerMode = "Multi-pass"
        op.BoundaryAdjustment = 0.0; op.SampleInterval = 0.25; op.CutMode = "Climb"; op.OptimizeLinearPaths = True
        clear_expr(op)
        op.StartDepth = 30.0; op.FinalDepth = 12.7; op.StepDown = 0.25
        timed_recompute(op)
    elif meth == "surface":
        from fc_surface_spiral import add_surface_spiral_op
        op, info = add_surface_spiral_op(job, tc, model, [fname], name="M_surface", scallop=SCALLOP,
                                         res=os.environ.get("SS_RES", "auto") if os.environ.get("SS_RES", "auto") == "auto" else float(os.environ["SS_RES"]))
    else:
        with using_tc(tc):
            op = OpSurface.Create("M_builtin", parentJob=job)
        op.ToolController = tc
        op.Base = [(model, [fname])]
        op.ScanType = "Planar"; op.CutPattern = "Spiral"
        op.StepOver = S3D / 6.0 * 100.0                 # XY 間距 = 目標 3D 步距
        op.SampleInterval = 0.25
        op.LinearDeflection = 0.002
        op.BoundaryAdjustment = R_TOOL                   # 讓球刀可以滾到曲面邊界外（Gotcha 2）
        op.BoundaryEnforcement = True
        op.LayerMode = "Single-pass"; op.CutMode = "Climb"
        op.OptimizeLinearPaths = True; op.CircularUseG2G3 = False
        clear_expr(op)
        op.StartDepth = shape.BoundBox.ZMax + 0.5; op.FinalDepth = Z_FLOOR
        timed_recompute(op)
    secs = time.time() - t0
    nc = os.path.join(OUT, f"cmp_{CASE}_{meth}.nc")
    post_grbl(job, nc)
    results[meth] = dict(compute_secs=round(secs, 1), nc=nc,
                         info={k: v for k, v in info.items() if k not in ("feed_profile",)})
    print(f"  {meth:8s} generated in {secs:.1f}s")

# ------------------------------------------------------------------ 評估
res = 0.1
xs = XY[0] + (np.arange(int(round((XY[2] - XY[0]) / res))) + 0.5) * res
ys = XY[1] + (np.arange(int(round((XY[3] - XY[1]) / res))) + 0.5) * res
t = time.time()
TGT, part = heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.002)
print(f"target heightmap {time.time() - t:.1f}s")
X, Y = np.meshgrid(xs, ys)
feature = part & (TGT > Z_FLOOR + 0.001)
H0 = np.where(feature, TGT + 0.3, TGT)                 # 半精加工毛坯：曲面留 0.3，其餘已完成
# 凸起區（曲面範圍外擴一個刀具半徑）：用來比較「真正花在凸起上的」刀路長度與時間
foot = feature.copy()
for _ in range(int(R_TOOL / res) + 1):
    f2 = foot.copy()
    f2[1:, :] |= foot[:-1, :]; f2[:-1, :] |= foot[1:, :]; f2[:, 1:] |= foot[:, :-1]; f2[:, :-1] |= foot[:, 1:]
    foot = f2
if CASE == "hemi":
    Rr = np.hypot(X - 40, Y - 40)
    normal_fn = lambda X_, Y_, H_, h_: np.where(Rr < 25, np.sqrt(Rr ** 2 + (H_ - 10) ** 2) - 25, H_ - h_)
else:
    normal_fn = None

# 球刀可達性：用設計高度場建 CLField → CL 格點 → 球刀包絡；包絡高於設計 > 0.01 的格點 = 球刀碰不到（需更小的刀）
from surface_spiral import CLField
from cl_paths import cl_grid, ball_envelope
t = time.time()
gyT, gxT = np.gradient(TGT, res, res)
fld = CLField(TGT, XY[0], XY[1], res, R_TOOL, outside_z=0.0, GX=gxT, GY=gyT)
cgx, cgy, CT = cl_grid(fld, xs[0], ys[0], xs[-1], ys[-1], 2 * res)        # 節點 = 每隔一格的格中心
ENV = ball_envelope(cgx, cgy, CT, R_TOOL)
unr_c = (ENV - TGT[::2, ::2][:ENV.shape[0], :ENV.shape[1]]) > 0.01        # 同一點比較
ii = np.clip(np.round((X - cgx[0]) / (2 * res)).astype(int), 0, len(cgx) - 1)
jj = np.clip(np.round((Y - cgy[0]) / (2 * res)).astype(int), 0, len(cgy) - 1)
UNR = feature & unr_c[jj, ii]
NEAR = UNR.copy()
for _ in range(10):                                     # 碰不到區外 1 mm 的過渡帶
    n2 = NEAR.copy(); n2[1:] |= NEAR[:-1]; n2[:-1] |= NEAR[1:]; n2[:, 1:] |= NEAR[:, :-1]; n2[:, :-1] |= NEAR[:, 1:]; NEAR = n2
print(f"reachability map {time.time() - t:.1f}s: unreachable {100 * UNR[feature].mean():.2f}% of the surface")

for meth, R in results.items():
    mv, _ = parse_nc(R["nc"])
    hm = HeightMap(XY[0], XY[1], XY[2], XY[3], 40.0, res)
    hm.H[:] = H0
    gouges, L, tmin, minZ, Lf, tf = 0, 0.0, 0.0, 1e9, 0.0, 0.0
    TOOLMAP = {2: Tool("ball", R_TOOL), 3: Tool("ball", 1.0)} if meth == "rest" else {2: Tool("ball", R_TOOL)}
    for m in mv:
        if m["tool"] not in TOOLMAP:
            continue
        d = math.dist(m["p0"], m["p1"])
        if m["g"] == 0:
            if hm.penetration(m["p0"], m["p1"], TOOLMAP[m["tool"]])[0] > 0.02:
                gouges += 1
            tmin += d / 3000.0
        else:
            L += d; tmin += d / (m["f"] or FEED); minZ = min(minZ, m["p1"][2])
            mx, my = (m["p0"][0] + m["p1"][0]) / 2, (m["p0"][1] + m["p1"][1]) / 2
            ii, jj = int((mx - XY[0]) / res), int((my - XY[1]) / res)
            if 0 <= ii < len(xs) and 0 <= jj < len(ys) and foot[jj, ii]:
                Lf += d; tf += d / (m["f"] or FEED)
        hm.carve(m["p0"], m["p1"], TOOLMAP[m["tool"]])
    F = RC.full_field_errors(hm.H, xs, ys, TGT, normal_error_fn=normal_fn)
    e = F["err_n"]; slope = F["slope"]
    ok = feature & ~F["wall"]
    if CASE == "hemi":
        ok &= hm.H > 12.7                             # 球刀可達區（12.68 以下是球根，球刀物理上碰不到）
    # 曲面周圍的底面（零件上、不在曲面範圍內）：只會被切低，不能過切
    floor = part & ~feature & ~F["wall"]
    ev = hm.H - TGT
    floor_min = float(ev[floor].min()) if floor.any() else 0.0
    floor_bad = int((ev[floor] < -0.010).sum())
    if floor_bad:
        jb, ib = np.unravel_index(np.argmin(np.where(floor, ev, np.inf)), ev.shape)
        floor_at = [round(float(xs[ib]), 2), round(float(ys[jb]), 2)]
    else:
        floor_at = None
    bins = [(0, 30), (30, 45), (45, 60), (60, 75), (75, 90)]
    by_slope = {}
    for lo, hi in bins:
        mm = ok & (slope >= lo) & (slope < hi)
        if mm.sum() > 20:
            by_slope[f"{lo}-{hi}"] = dict(cells=int(mm.sum()), max=round(float(e[mm].max()), 4),
                                          p99=round(float(np.percentile(e[mm], 99)), 4))
    rc = ok & ~UNR; far = rc & ~NEAR
    R["reachable"] = dict(unreachable_pct=round(100 * float(UNR[feature].mean()), 2),
                          residual_max=round(float(e[rc].max()), 4) if rc.any() else None,
                          p99=round(float(np.percentile(e[rc], 99)), 4) if rc.any() else None,
                          area_gt_0_01=round(100 * float((e[rc] > 0.01).mean()), 2) if rc.any() else None,
                          far_residual_max=round(float(e[far].max()), 4) if far.any() else None,
                          far_p99=round(float(np.percentile(e[far], 99)), 4) if far.any() else None)
    um = feature & UNR & ~F["wall"]
    if um.any():
        R["in_r3_unreachable"] = dict(cells=int(um.sum()), residual_max=round(float(e[um].max()), 4),
                                      p99=round(float(np.percentile(e[um], 99)), 4), gt_0_01=round(100 * float((e[um] > 0.01).mean()), 1))
        print(f"  {meth:8s} in zone unreachable by R3: residual max {R['in_r3_unreachable']['residual_max']}  "
              f"p99 {R['in_r3_unreachable']['p99']}  >0.01 {R['in_r3_unreachable']['gt_0_01']}%  ({um.sum()} cells)")
    if CASE == "hemi" and "waterline" in meth:
        cd = [math.sqrt((m["p1"][0] - 40) ** 2 + (m["p1"][1] - 40) ** 2 + (m["p1"][2] + 3 - 10) ** 2) - 28
              for m in mv if m["tool"] == 2 and m["g"] == 1 and 12.7 <= m["p1"][2] <= 30.0]
        R["ball_centre_dev"] = [round(min(cd), 5), round(max(cd), 5)] if cd else None
        print(f"  {meth:8s} ball-centre deviation from R28 sphere: {R['ball_centre_dev']}")
    R.update(g1_mm=round(L, 1), est_min=round(tmin, 2), g1_mm_on_feature=round(Lf, 1), est_min_on_feature=round(tf, 2), minZ=round(minZ, 4), rapid_gouges=gouges,
             overcut_min=round(float(e[ok].min()), 4), residual_max=round(float(e[ok].max()), 4),
             area_gt_0_01=round(100 * float((e[ok] > 0.01).mean()), 2), area_gt_0_03=round(100 * float((e[ok] > 0.03).mean()), 2),
             untouched_pct=round(100 * float((e[ok] > 0.25).mean()), 2), by_slope=by_slope,
             floor_overcut_min=round(floor_min, 4), floor_overcut_cells=floor_bad, floor_overcut_at=floor_at,
             verdict="PASS" if (float(e[ok].min()) >= -0.010 and floor_bad == 0 and gouges == 0) else "NG")
    RC.save_error_map(dict(F, err_n=np.where(feature, e, np.where(part, ev, 0.0))), os.path.join(OUT, f"cmp_{CASE}_{meth}.png"),
                      f"{CASE} / {meth}: normal error (mm)", vlim=0.05)
    print(f"  {meth:8s} est {R['est_min']:6.2f} min (on feature {R['est_min_on_feature']:6.2f})  G1 {R['g1_mm']:8.0f} mm  compute {R['compute_secs']:6.1f}s  "
          f"minZ {R['minZ']:.3f}  overcut {R['overcut_min']:+.4f}  residual max {R['residual_max']:+.4f}  "
          f">0.01 {R['area_gt_0_01']}%  >0.03 {R['area_gt_0_03']}%  untouched {R['untouched_pct']}%  gouges {gouges}")
    rr = R["reachable"]
    print(f"           reachable zone: residual max {rr['residual_max']}  p99 {rr['p99']}  >0.01 {rr['area_gt_0_01']}%   "
          f">1 mm from unreachable: max {rr['far_residual_max']}  p99 {rr['far_p99']}   (unreachable {rr['unreachable_pct']}%)")
    print(f"           floor (around the surface): min {floor_min:+.4f}  cells < -0.010: {floor_bad}"
          + (f" at {floor_at}" if floor_at else "") + f"   => {R['verdict']}")
    for k, v in by_slope.items():
        print(f"           slope {k:6s}: max {v['max']:+.4f}  p99 {v['p99']:+.4f}  ({v['cells']} cells)")
for meth, R in results.items():
    json.dump(R, open(os.path.join(OUT, f"cmp_{CASE}_{meth}.json"), "w"), indent=1)
allr = {m: json.load(open(os.path.join(OUT, f"cmp_{CASE}_{m}.json"))) for m in ALL
        if os.path.exists(os.path.join(OUT, f"cmp_{CASE}_{m}.json"))}
json.dump(allr, open(os.path.join(OUT, f"cmp_{CASE}.json"), "w"), indent=1)
print("== summary", CASE)
for m, R in allr.items():
    print(f"  {m:8s} compute {R['compute_secs']:7.1f}s  est {R['est_min']:6.2f} min (on feature {R['est_min_on_feature']:6.2f})  "
          f"minZ {R['minZ']:.3f}  overcut {R['overcut_min']:+.4f}  floor {R.get('floor_overcut_min', float('nan')):+.4f}  "
          f"residual max {R['residual_max']:+.4f}  >0.01 {R['area_gt_0_01']}%  {R.get('verdict', '?')}")
try:
    _pk = [int(l.split()[1]) // 1024 for l in open("/proc/self/status") if l.startswith("VmHWM")][0]
    print(f"peak memory (RSS high-water mark): {_pk} MB")
except Exception:
    pass
print("COMPARE DONE")

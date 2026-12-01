"""
fc_cl_paths.py — 在 FreeCAD CAM Job 裡建立「等殘料精修（scallop）」與「精確等高線」工序（需 FreeCAD 1.1）

無頭腳本（freecadcmd）：
    from fc_cl_paths import add_scallop_op, add_waterline_op
    op, info = add_scallop_op(job, tc2, model, ["Face3"], scallop=0.005, name="T2_Scallop")
    op, info = add_waterline_op(job, tc2, model, ["Face7"], dz=0.25, z_top=30, z_bottom="auto", name="T2_ExactWaterline")

共同流程：選取面 → 範圍（外框 bbox ± 刀具半徑）→ 整個模型的設計高度場（surface_spiral.CLField，
res "auto"：陡壁 > 70° 用 0.05 mm）→ CL 高度格點（g，預設 0.2 mm）→ cl_paths → Custom 工序（F 自動 ÷60）。
另回傳 unreachable_pct：選取面上球刀物理上碰不到的比例（凹面半徑 < 刀具半徑、根部直角），> 0 表示需要更小的刀。
"""
import math
import time

import numpy as np
import FreeCAD as App

from cl_paths import cl_grid, scallop_paths, waterline_paths, ball_envelope
from fc_surface_spiral import region_from_faces, build_field


def _feed_mm_min(q):
    return float(App.Units.Quantity(q).getValueAs("mm/min"))


def _prepare(job, tc, base, faces, res, deflection, g, steep_deg, kw):
    fshapes = [base.Shape.getElement(f) for f in faces]
    reg = region_from_faces(fshapes)
    r = float(App.Units.Quantity(tc.Tool.Diameter).getValueAs("mm")) / 2.0
    lead = kw.get("lead_radius") or max(r, 2.0)
    m = r + lead + 2.0
    bb = reg["bbox"]
    t0 = time.time()
    r0 = 0.1 if res == "auto" else float(res)
    field = build_field(base.Shape, bb.XMin - m, bb.YMin - m, bb.XMax + m, bb.YMax + m, r, r0, deflection)
    steep = None
    if res == "auto":
        xs = field.x0 + (np.arange(field.nx) + 0.5) * field.res
        ys = field.y0 + (np.arange(field.ny) + 0.5) * field.res
        X, Y = np.meshgrid(xs, ys)
        inb = (X >= bb.XMin) & (X <= bb.XMax) & (Y >= bb.YMin) & (Y <= bb.YMax) & (field.H > reg["z_floor"] + 0.05)
        gm = np.hypot(field.GXf.reshape(field.H.shape), field.GYf.reshape(field.H.shape))
        steep = float(np.degrees(np.arctan(np.percentile(gm[inb], 99.5)))) if inb.any() else 0.0
        if steep > steep_deg:
            field = build_field(base.Shape, bb.XMin - m, bb.YMin - m, bb.XMax + m, bb.YMax + m, r, 0.05, deflection)
    # CL 格點對齊設計高度場的格中心（間距取 res 的整數倍）→ 可達性判定時在「同一點」比較包絡與設計面
    gm_ = r + 1.0
    step = max(1, int(round(g / field.res)))
    g = step * field.res
    c0x, c0y = field.x0 + 0.5 * field.res, field.y0 + 0.5 * field.res
    kx = int(math.ceil((bb.XMin - gm_ - c0x) / field.res)); ky = int(math.ceil((bb.YMin - gm_ - c0y) / field.res))
    xs, ys, T = cl_grid(field, c0x + kx * field.res, c0y + ky * field.res, bb.XMax + gm_, bb.YMax + gm_, g)
    kw.setdefault("feed", _feed_mm_min(tc.HorizFeed))
    kw.setdefault("plunge", _feed_mm_min(tc.VertFeed))
    if "safe_z" not in kw:
        try:
            kw["safe_z"] = job.Stock.Shape.BoundBox.ZMax + 5.0
        except Exception:
            pass
    kw["feed_units"] = "mm/s"                      # FreeCAD Custom 內部單位（Gotcha 16）
    # 可達性：球刀走遍所有位置能切到的最低面 vs 設計面（在 CL 格點上、只看選取面範圍內高於底面處）
    E = ball_envelope(xs, ys, T, r)
    Xg, Yg = np.meshgrid(xs, ys)
    fi = np.clip(np.round((Xg - field.x0) / field.res - 0.5).astype(int), 0, field.nx - 1)   # 格點即格中心
    fj = np.clip(np.round((Yg - field.y0) / field.res - 0.5).astype(int), 0, field.ny - 1)
    Hd = field.H[fj, fi]
    on = (Xg >= bb.XMin) & (Xg <= bb.XMax) & (Yg >= bb.YMin) & (Yg <= bb.YMax) & (Hd > reg["z_floor"] + 0.01)
    unr = on & ((E - Hd) > 0.01)
    info0 = dict(field_res=field.res, steep_p995_deg=None if steep is None else round(steep, 1), cl_grid=g,
                 cl_points=int(T.size), prep_secs=round(time.time() - t0, 1),
                 unreachable_pct=round(100 * float(unr.sum()) / max(1, int(on.sum())), 2))
    return reg, field, xs, ys, T, info0


def _make_op(job, tc, name, lines, comment):
    import Path.Op.Custom as OpCustom
    from cam_helpers import using_tc
    with using_tc(tc):
        op = OpCustom.Create(name, parentJob=job)
    op.ToolController = tc
    op.Source = "Text"
    op.Gcode = lines
    try:
        op.Comment = comment
    except Exception:
        pass
    op.recompute()
    return op


def add_scallop_op(job, tc, base, faces, name="Scallop", scallop=0.005, z_floor="auto", res="auto",
                   deflection=0.002, g=0.2, steep_deg=70.0, **kw):
    """等殘料精修（scallop）。z_floor："auto" = 選取面最低 Z（刀尖降到此即停、最後一圈 = 底緣等高圈）"""
    t0 = time.time()
    reg, field, xs, ys, T, info0 = _prepare(job, tc, base, faces, res, deflection, g, steep_deg, kw)
    zf = reg["z_floor"] if z_floor == "auto" else float(z_floor)
    lines, info = scallop_paths(field, xs, ys, T, zf, scallop, **kw)
    info.update(info0, z_floor=zf, total_secs=round(time.time() - t0, 1))
    op = _make_op(job, tc, name, lines,
                  f"scallop faces {','.join(faces)} zf {zf} scallop {scallop} step {info['stepover_3d']} "
                  f"loops {info['loops']} peaks {info['peaks']} est {info['est_min']} min unreachable {info['unreachable_pct']}%")
    info["cmds"] = len(op.Path.Commands)
    return op, info


def add_waterline_op(job, tc, base, faces, name="ExactWaterline", dz=0.25, z_top=None, z_bottom="auto", res="auto",
                     deflection=0.002, g=0.2, steep_deg=70.0, **kw):
    """精確等高線。z_top 預設 = 選取面最高點 − dz；z_bottom "auto" = 選取面最低 Z + 0.001"""
    t0 = time.time()
    reg, field, xs, ys, T, info0 = _prepare(job, tc, base, faces, res, deflection, g, steep_deg, kw)
    zb = reg["z_floor"] + 1e-3 if z_bottom == "auto" else float(z_bottom)
    zt = (reg["z_top"] - dz) if z_top is None else float(z_top)
    lines, info = waterline_paths(field, xs, ys, T, zt, zb, dz, **kw)
    info.update(info0, z_top=zt, z_bottom=zb, total_secs=round(time.time() - t0, 1))
    op = _make_op(job, tc, name, lines, f"waterline exact faces {','.join(faces)} z {zt:.3f}->{zb:.3f} dz {dz} "
                                         f"levels {info['levels']} est {info['est_min']} min")
    info["cmds"] = len(op.Path.Commands)
    return op, info

"""
fc_surface_spiral.py — 在 FreeCAD CAM Job 裡建立「曲面螺旋（surface spiral）」精修工序（需 FreeCAD 1.1）

無頭腳本（freecadcmd）：
    from fc_surface_spiral import add_surface_spiral_op
    op, info = add_surface_spiral_op(job, tc2, base=model, faces=["Face7"], scallop=0.005, name="T2_SurfaceSpiral")

GUI：TOOLS/macros/SurfaceSpiral.FCMacro（在 Job 模型上選一個或多個曲面 → 執行巨集）。

自動決定：
  center   選取面的最高點（XY）—— 螺旋從這裡開始往外；最高處是平面（凸台平頂）時用平頂面的形心
  z_floor  選取面的最低 Z（凸台根部的底面）；刀尖降到這裡的那一圈就是最後的等高圈
  boundary 選取面外框在 XY 投影的聯集（可多選相鄰面，例如平頂 + 圓角）；射線離開聯集 + 刀具半徑也會停
  注意：選取面的最低處若接著垂直壁（例如圓角下面是凸台側壁），z_floor="auto" 會停在圓角下緣，
        球刀碰不到那麼低 → 給數值 z_floor（見 FreeCAD_CNC_Workflow.md「球刀精修貼著垂直壁」）
  高度場   用「整個模型」(base.Shape) 算，所以刀具不會撞進選取面以外的幾何
與 FreeCAD 內建 3D Surface Spiral 的差異見 surface_spiral.py 檔頭與 FreeCAD_CNC_Workflow.md。
"""
import math
import time

import numpy as np
import FreeCAD as App

from surface_spiral import CLField, surface_spiral
from target_heightmap import heightmap_from_shape


def region_from_faces(faces, deflection=0.05):
    """回傳 dict(bbox, center, z_top, z_floor, boundary)"""
    bb = faces[0].BoundBox
    for f in faces[1:]:
        bb.add(f.BoundBox)
    top, ztop = None, -1e18
    allp = []
    for f in faces:
        pts, _ = f.tessellate(deflection)
        allp += [(p.x, p.y, p.z) for p in pts]
        for p in pts:
            if p.z > ztop:
                ztop, top = p.z, (p.x, p.y)
    # 最高處是平面（凸台平頂、平台）時，「最高點」只是三角化的任意一個頂點（常在平面邊緣）→ 改用平頂面的形心；
    # 不是單一平面但有一圈同高的點（例如環形頂）→ 用那些點的平均
    flat = [f for f in faces if f.BoundBox.ZLength < 1e-6 and abs(f.BoundBox.ZMax - ztop) < 1e-6]
    if flat:
        c = flat[0].CenterOfMass
        top = (c.x, c.y)
    else:
        P = np.array(allp)
        hi = P[P[:, 2] > ztop - 1e-4]
        if len(hi) > 2:
            top = (float(hi[:, 0].mean()), float(hi[:, 1].mean()))
    polys = []
    for f in faces:
        pts = f.OuterWire.discretize(Deflection=deflection)
        polys.append([(p.x, p.y) for p in pts])
    return dict(bbox=bb, center=top, z_top=ztop, z_floor=bb.ZMin, boundary=polys)


_FIELD_CACHE = []          # [(key, (H, GX, GY, zlow))]，最多 2 份（每份約 50~100 MB）


def build_field(shape, xmin, ymin, xmax, ymax, tool_r, res=0.1, deflection=0.002):
    """整個模型在 [xmin, xmax]×[ymin, ymax] 的設計高度場（含每格斜率）→ CLField。
    同一模型、同範圍、同解析度的高度場會快取重用（同一個 Job 的多道工序、可達性判定不必重算）；
    刀具半徑不同只重建 CLField（很快）。"""
    key = (shape.hashCode(), round(xmin, 6), round(ymin, 6), round(xmax, 6), round(ymax, 6), res, deflection,
           round(shape.Volume, 6))
    hit = next((v for k, v in _FIELD_CACHE if k == key), None)
    if hit is None:
        xs = xmin + (np.arange(int(math.ceil((xmax - xmin) / res))) + 0.5) * res
        ys = ymin + (np.arange(int(math.ceil((ymax - ymin) / res))) + 0.5) * res
        zlow = shape.BoundBox.ZMin
        h, mask, gx, gy = heightmap_from_shape(shape, xs, ys, floor_z=zlow, deflection=deflection, with_grad=True)
        hit = (h, gx, gy, zlow)
        _FIELD_CACHE.insert(0, (key, hit))
        del _FIELD_CACHE[2:]
    h, gx, gy, zlow = hit
    return CLField(h, xmin, ymin, res, tool_r, outside_z=zlow, GX=gx, GY=gy)


def _feed_mm_min(q):
    return float(App.Units.Quantity(q).getValueAs("mm/min"))


def add_surface_spiral_op(job, tc, base, faces, name="SurfaceSpiral", center=None, z_floor="auto",
                          use_boundary=True, res="auto", deflection=0.002, field=None, steep_deg=70.0, **kw):
    """在 job 中建立 surface spiral Custom 工序。回傳 (op, info)。

    base, faces : 模型物件與面名稱 list（例如 model, ["Face7"]）
    center      : (x, y)；None = 選取面最高點（平頂 = 平頂面形心）
    z_floor     : "auto" = 選取面最低 Z；None = 只看外框；或給數值
    res         : 設計高度場解析度；"auto" = 先用 0.1 mm，選取面若有坡度 > steep_deg（預設 70°）的區域，改用 0.05 mm
                  （陡壁上單一三角面的平面片外插會高估刀尖 → 殘料；case02 半球實測 75~90° 帶 0.1 mm → 0.034、0.05 mm → 0.006）
    deflection  : 三角化弦高（過切精度約等於 deflection）
    kw          : 轉給 surface_spiral()，例如 scallop=0.005, final_rev=True, apex_slowdown=True, lead_radius=3
    """
    import Path.Op.Custom as OpCustom
    from cam_helpers import using_tc

    t0 = time.time()
    fshapes = [base.Shape.getElement(f) for f in faces]
    reg = region_from_faces(fshapes)
    r = float(App.Units.Quantity(tc.Tool.Diameter).getValueAs("mm")) / 2.0
    lead = kw.get("lead_radius") or max(r, 2.0)
    m = r + lead + 2.0
    bb = reg["bbox"]
    steep = None
    if field is None:
        r0 = 0.1 if res == "auto" else float(res)
        field = build_field(base.Shape, bb.XMin - m, bb.YMin - m, bb.XMax + m, bb.YMax + m, r, r0, deflection)
        if res == "auto":
            # 只看選取面範圍內（外框 bbox、高於底面）的坡度
            xs = field.x0 + (np.arange(field.nx) + 0.5) * field.res
            ys = field.y0 + (np.arange(field.ny) + 0.5) * field.res
            X, Y = np.meshgrid(xs, ys)
            inb = (X >= bb.XMin) & (X <= bb.XMax) & (Y >= bb.YMin) & (Y <= bb.YMax) & (field.H > reg["z_floor"] + 0.05)
            g = np.hypot(field.GXf.reshape(field.H.shape), field.GYf.reshape(field.H.shape))
            steep = float(np.degrees(np.arctan(np.percentile(g[inb], 99.5)))) if inb.any() else 0.0
            if steep > steep_deg:
                field = build_field(base.Shape, bb.XMin - m, bb.YMin - m, bb.XMax + m, bb.YMax + m, r, 0.05, deflection)
    t_field = time.time() - t0
    kw.setdefault("feed", _feed_mm_min(tc.HorizFeed))
    kw.setdefault("plunge", _feed_mm_min(tc.VertFeed))
    if "safe_z" not in kw:
        try:
            kw["safe_z"] = job.Stock.Shape.BoundBox.ZMax + 5.0
        except Exception:
            pass
    kw["feed_units"] = "mm/s"                       # FreeCAD Custom 內部單位（Gotcha 16）
    zf = reg["z_floor"] if z_floor == "auto" else z_floor
    lines, info = surface_spiral(field, center or reg["center"], z_floor=zf,
                                 boundary=reg["boundary"] if use_boundary else None, **kw)
    with using_tc(tc):
        op = OpCustom.Create(name, parentJob=job)
    op.ToolController = tc
    op.Source = "Text"
    op.Gcode = lines
    try:
        cc = center or reg["center"]
        op.Comment = (f"surface spiral faces {','.join(faces)} c({cc[0]:.2f},{cc[1]:.2f}) zf {zf} res {field.res} "
                      f"scallop {kw.get('scallop', 0.005)} step {info['stepover_3d']} loops {info['loops']} "
                      f"est {info['est_min']} min")
    except Exception:
        pass
    op.recompute()
    info.update(center=[round(c, 3) for c in (center or reg["center"])], z_floor=zf, z_top=round(reg["z_top"], 3),
                field_res=field.res, steep_p995_deg=None if steep is None else round(steep, 1),
                field_secs=round(t_field, 1), total_secs=round(time.time() - t0, 1), cmds=len(op.Path.Commands))
    return op, info

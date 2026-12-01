"""
fc_dome_spiral.py — 在 FreeCAD CAM Job 裡建立「整顆球面一條螺旋」精修工序（需 FreeCAD 1.1）

無頭腳本（freecadcmd）：
    from fc_dome_spiral import add_dome_spiral_op
    op, info = add_dome_spiral_op(job, tc2, base=model, face="Face7", scallop=0.005, name="T2_DomeSpiral")

GUI：TOOLS/macros/DomeSpiral.FCMacro（在 Job 的模型上選一個球面 → 執行巨集）。

做的事：
  1. sphere_from_face()：從 Part.Sphere 曲面讀出球心、半徑；z_floor 取該面的最低點（半球 = 球心高度）。
     只接受「凸、向上」的球面（3 軸由上往下可加工）；θ 起點取該面的最高點（含頂點 → 90°）。
  2. dome_spiral() 產生刀路，F 以 mm/s 寫入（FreeCAD 會把 Custom 文字的 F 當 mm/s，後處理 ×60）。
  3. 建立 Path.Op.Custom（Source = Text），指派 ToolController。
     Job 已有兩把以上刀具時，無頭模式的 Create() 會在 PathUtils.findToolController 丟
     UnboundLocalError（Gotcha：無頭多刀）；這裡在 Create 期間暫時讓它直接回傳指定的 tc。
  4. 參數存進工序的 Comment，方便日後追溯。

刀路參數說明見 dome_spiral.py。
"""
import math

import FreeCAD as App

from analytic_paths import Sphere
from dome_spiral import dome_spiral


def sphere_from_face(face, z_floor=None, tol=1e-6):
    """回傳 (Sphere, theta_top_deg)。face 必須是 Part.Sphere 曲面、凸向外、刀軸 +Z 可及。"""
    surf = face.Surface
    if surf.__class__.__name__ != "Sphere":
        raise ValueError(f"face is {surf.__class__.__name__}, not a sphere")
    c, R = surf.Center, surf.Radius
    bb = face.BoundBox
    # 凸面判斷：面上一點的外法向與「球心 → 該點」同向
    u0, u1, v0, v1 = face.ParameterRange
    uv = ((u0 + u1) / 2, (v0 + v1) / 2)
    p, n = face.valueAt(*uv), face.normalAt(*uv)
    if (p - c).dot(n) <= 0:
        raise ValueError("concave sphere face (bowl) is not supported by dome spiral")
    zf = bb.ZMin if z_floor is None else z_floor
    if zf < c.z - tol:
        raise ValueError(f"face goes below the sphere equator (z {zf:.3f} < {c.z:.3f}): undercut, not 3-axis machinable")
    ztop = bb.ZMax
    theta_top = 90.0 if ztop >= c.z + R - 1e-4 else math.degrees(math.asin(min(1.0, (ztop - c.z) / R)))
    return Sphere(c.x, c.y, c.z, R, zf), theta_top


def _tool_radius(tc):
    return float(App.Units.Quantity(tc.Tool.Diameter).getValueAs("mm")) / 2.0


def _feed_mm_min(q):
    return float(App.Units.Quantity(q).getValueAs("mm/min"))


def add_dome_spiral_op(job, tc, base=None, face=None, sphere=None, name="DomeSpiral", **kw):
    """在 job 中建立 dome spiral Custom 工序。

    job     : CAM Job
    tc      : 球刀 ToolController（刀具半徑、進給、下刀進給都從這裡讀）
    base, face : (模型物件, "FaceN") —— 給了就自動讀球面；或直接給 sphere=Sphere(...)
    kw      : 轉給 dome_spiral()，例如 scallop=0.005, apex_slowdown=True, lead_radius=3,
              theta_start_deg / theta_end_deg（只做部分球帶）、safe_z（預設 = Job 毛坯頂 + 5）
    回傳 (op, info)
    """
    import Path.Op.Custom as OpCustom
    import PathScripts.PathUtils as PathUtils

    theta_top = 90.0
    if sphere is None:
        if base is None or face is None:
            raise ValueError("give base+face or sphere")
        sphere, theta_top = sphere_from_face(base.Shape.getElement(face))
    kw.setdefault("theta_start_deg", theta_top)
    kw.setdefault("feed", _feed_mm_min(tc.HorizFeed))
    kw.setdefault("plunge", _feed_mm_min(tc.VertFeed))
    if "safe_z" not in kw:
        try:
            kw["safe_z"] = job.Stock.Shape.BoundBox.ZMax + 5.0
        except Exception:
            pass
    kw["feed_units"] = "mm/s"                       # FreeCAD Custom 內部單位
    r = _tool_radius(tc)
    try:
        shape_name = str(getattr(tc.Tool, "ShapeName", "") or getattr(tc.Tool, "ShapeID", ""))
        if shape_name and "ball" not in shape_name.lower():
            App.Console.PrintWarning(f"dome spiral: tool '{tc.Label}' shape '{shape_name}' is not a ball end mill\n")
    except Exception:
        pass
    lines, info = dome_spiral(sphere, r, **kw)

    orig = PathUtils.findToolController
    PathUtils.findToolController = lambda obj, proxy, name=None: tc
    try:
        op = OpCustom.Create(name, parentJob=job)
    finally:
        PathUtils.findToolController = orig
    op.ToolController = tc
    op.Source = "Text"
    op.Gcode = lines
    try:
        op.Comment = (f"dome spiral R{sphere.R:g} c({sphere.cx:g},{sphere.cy:g},{sphere.cz:g}) zf {sphere.z_floor:g} "
                      f"r{r:g} scallop {kw.get('scallop', 0.003)} step {info['stepover_3d']} "
                      f"revs {info['revs']} est {info['est_min']} min")
    except Exception:
        pass
    op.recompute()
    info["sphere"] = dict(cx=sphere.cx, cy=sphere.cy, cz=sphere.cz, R=sphere.R, z_floor=sphere.z_floor)
    info["cmds"] = len(op.Path.Commands)
    return op, info

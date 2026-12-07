"""
fc_render.py — 用 FreeCAD GUI 畫 v14 機台在某個姿勢 + 切削後的毛坯（xvfb 無頭）

    xvfb-run -a -s "-screen 0 1600x1200x24" /opt/freecad11/bin/freecad twin/fc_render.py          (Linux)
    "C:\\Program Files\\FreeCAD 1.1\\bin\\freecad.exe" twin\\fc_render.py                           (Windows：短暫開視窗，存檔後自動關閉)
    環境變數：FC_OUT（fc_twin 的輸出資料夾，讀 final.npz / report.json）、FC_AXES="X,Y,Z"（預設 = 第一個事件或 Z 上方）、FC_PNG
"""
import json
import os
import sys

import numpy as np
import FreeCAD as App
import FreeCADGui as Gui
import Mesh
from FreeCAD import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from fc_twin import FCSTD, cls, NUT_BOTTOM_Z, SPINDLE_XY      # noqa: E402

out = os.environ.get("FC_OUT", os.path.join(HERE, "out", "fc_case01_v7s"))
png = os.environ.get("FC_PNG", os.path.join(out, "fc_view.png"))
HIDE = tuple(os.environ.get("FC_HIDE", "Cover,Enclosure,Door,Panel").split(","))
ax = dict(zip("XYZ", map(float, os.environ.get("FC_AXES", "0,0,0").split(","))))
stickout = float(os.environ.get("FC_STICKOUT", "40"))

from PySide import QtCore                                         # noqa: E402


def shoot():
    try:
        doc = App.openDocument(FCSTD)
        Gui.ActiveDocument = Gui.getDocument(doc.Name)
        for o in doc.Objects:
            if o.TypeId != "Part::Feature":
                continue
            c = cls(o)
            d = V(ax["X"] if c in ("x", "z") else 0, ax["Y"] if c == "y" else 0, ax["Z"] if c == "z" else 0)
            o.Placement = App.Placement(d, App.Rotation()).multiply(o.Placement)
            o.Visibility = o.Label != "Tool_D5" and not o.Label.startswith(HIDE)
        import Part                                                         # noqa: E402
        cx, cy = SPINDLE_XY
        t = doc.addObject("Part::Feature", "Tool_active")
        t.Shape = Part.makeCylinder(3, stickout, V(cx + ax["X"], cy, NUT_BOTTOM_Z - stickout + ax["Z"]))
        f = np.load(os.path.join(out, "final.npz"))
        H, (x0, y0, res), (ox, oy, oz), z0 = f["H"], f["hm"], f["origin"], float(f["z0"])
        ny, nx = H.shape
        xs = x0 + (np.arange(nx) + 0.5) * res; ys = y0 + (np.arange(ny) + 0.5) * res
        tris = []
        P = lambda i, j: V(ox + xs[i], oy + ys[j] + ax["Y"], oz + H[j, i])
        for j in range(ny - 1):
            for i in range(nx - 1):
                a, b, c_, d_ = P(i, j), P(i + 1, j), P(i + 1, j + 1), P(i, j + 1)
                tris += [(a, b, c_), (a, c_, d_)]
        m = Mesh.Mesh(); [m.addFacet(*tr) for tr in tris]
        mo = doc.addObject("Mesh::Feature", "Stock"); mo.Mesh = m
        g = Gui.getDocument(doc.Name)
        g.getObject("Stock").ShapeColor = (0.85, 0.55, 0.25)
        g.getObject("Tool_active").ShapeColor = (0.2, 0.2, 0.9)
        v = g.activeView()
        v.viewIsometric()
        v.fitAll()
        if os.environ.get("FC_ZOOM"):                    # 拉近到刀尖附近
            from pivy import coin
            camn = v.getCameraNode()
            tip = V(cx + ax["X"], cy, NUT_BOTTOM_Z - stickout + ax["Z"])
            d = camn.orientation.getValue().multVec(coin.SbVec3f(0, 0, 1))
            r = float(os.environ["FC_ZOOM"])
            camn.position.setValue(tip.x + d[0] * 1000, tip.y + d[1] * 1000, tip.z + d[2] * 1000)
            camn.focalDistance.setValue(1000)
            if hasattr(camn, "height"):
                camn.height.setValue(r)
        v.saveImage(png, 1600, 1200, "White")
        print("SAVED", png)

    except Exception:
        import traceback
        traceback.print_exc()
    sys.stdout.flush()
    os._exit(0)


QtCore.QTimer.singleShot(3000, shoot)

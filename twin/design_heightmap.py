"""
design_heightmap.py — 設計形狀（.FCStd 物件或 .step）→ 高度場（freecadcmd 執行；由 workpiece.Workpiece.design_heights 呼叫）

    參數走環境變數 DESIGN_HM_ARGS（JSON）：src、object（FCStd 物件 Label）、x0、y0、res、nx、ny（同 heightmap_sim.HeightMap 格點）、out、key
    輸出 npz：h（形狀外 = NaN）、key（快取比對用）
"""
import json
import os
import sys

import numpy as np
import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from target_heightmap import heightmap_from_shape          # noqa: E402

A = json.loads(os.environ["DESIGN_HM_ARGS"])
src = A["src"]
if src.lower().endswith(".fcstd"):
    doc = App.openDocument(src)
    objs = doc.getObjectsByLabel(A["object"]) if A.get("object") else [o for o in doc.Objects if o.TypeId == "Part::Feature"]
    shape = objs[0].Shape
else:
    shape = Part.read(src)
xs = A["x0"] + (np.arange(A["nx"]) + 0.5) * A["res"]
ys = A["y0"] + (np.arange(A["ny"]) + 0.5) * A["res"]
h, mask = heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.01)
h = np.where(mask, h, np.nan)
np.savez_compressed(A["out"], h=h, key=np.array(A["key"]))
print("DESIGN_HM", A["out"], int(mask.sum()), "cells", float(np.nanmax(h)))

"""
fc_edges.py — 從 v14 FCStd 抽出零件真實的邊（BREP 邊，不是 STL 三角形邊），給 MuJoCo 互動檢視描邊用

    "C:\\Program Files\\FreeCAD 1.1\\bin\\freecadcmd.exe" twin\\fc_edges.py        (Windows)
    /opt/freecad11/bin/freecadcmd twin/fc_edges.py                                 (Linux)
    輸出：twin/out/edges/v14_edges.npz（每個 MuJoCo body 一組線段 (N, 2, 3)，mm，機台原點姿勢的世界座標）

- 零件分到 MuJoCo body 的規則與 CNC-DESIGN freecad/v14/26_export_mujoco_v14.py 相同（base / table / carriage / head / probe / cover）。
- 不畫：Keepout、小五金（螺絲、銷、墊圈…，同 26 的規則）、CAD 刀具（twin 自己畫刀）、機殼範圍外的東西（view_common.BODY_BOX_MM）。
- 平滑邊不畫：兩側面在邊上相切（圓角與平面的交界、圓柱接縫線），夾角 < SMOOTH_DEG。
- 曲線依弦高 DEFLECTION 離散成折線。
v14 網格含廠商模型，輸出只放在 out/（不進 git）。
"""
import math
import os
import re
import sys
import time

import numpy as np
import FreeCAD as App
import Part

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from fc_twin import FCSTD                                   # noqa: E402
BODY_BOX_MM = ((-420.0, -420.0, -200.0), (420.0, 480.0, 2000.0))   # 同 view_common.BODY_BOX_MM（freecadcmd 沒有 mujoco，不能 import）

OUT = os.path.join(HERE, "out", "edges", "v14_edges.npz")
SMOOTH_DEG = 12.0
DEFLECTION = 0.15
MIN_LEN = 0.6

PROBE_MOVE = ('Probe_body', 'Probe_holder', 'Probe_stem', 'Probe_slide_table', 'Probe_pinch_bolt', 'Probe_holder_bolt', 'Probe_stem_bolt')


def body_of(o):
    """同 CNC-DESIGN 26_export_mujoco_v14.body_of"""
    n = o.Label
    if n.startswith(PROBE_MOVE):
        return 'probe'
    if n == 'Mirror_cover':
        return 'cover'
    m = o.Motion if 'Motion' in o.PropertiesList and o.Motion else ''
    if not m:
        if n.startswith(('Y_rail', 'Work_table', 'Y_ballscrew', 'Y_support', 'Y_coupling', 'Y_motor')):
            m = 'y'
        elif n.startswith(('Z_block', 'Z_spacer', 'Z_slide', 'Z_ball_nut', 'Z_nut_housing', 'Spindle', 'ER11', 'Tool')):
            m = 'z'
        elif n.startswith(('X_block', 'X_carriage', 'X_ball_nut', 'X_nut_bracket', 'X_saddle', 'Z_')):
            m = 'x'
    return {'y': 'table', 'x': 'carriage', 'z': 'head'}.get(m, 'base')


def face_normal(f, p):
    try:
        u, v = f.Surface.parameter(p)
        n = f.normalAt(u, v)
        return np.array([n.x, n.y, n.z])
    except Exception:
        return None


def sharp(e, faces, p):
    """邊兩側的面在中點的法向量夾角夠大才算真的邊。只有一個面（接縫線）或相切 → 不畫"""
    if len(faces) < 2:
        return len(faces) == 1 and not faces[0].isSeam(e) if hasattr(faces[0], "isSeam") else len(faces) == 1
    n0, n1 = face_normal(faces[0], p), face_normal(faces[1], p)
    if n0 is None or n1 is None:
        return True
    c = abs(float(np.dot(n0, n1)) / (np.linalg.norm(n0) * np.linalg.norm(n1) + 1e-12))
    return math.degrees(math.acos(min(1.0, c))) > SMOOTH_DEG


def main():
    t0 = time.time()
    doc = App.openDocument(FCSTD)
    lo, hi = np.array(BODY_BOX_MM[0]), np.array(BODY_BOX_MM[1])
    segs = {}
    n_parts = n_edges = 0
    for o in doc.Objects:
        if o.TypeId != 'Part::Feature' or o.Shape.isNull() or not o.Shape.Solids:
            continue
        n = o.Label
        if n.startswith(('Keepout', 'Tool')):
            continue
        sh = o.Shape
        if sh.Volume < 40 or re.search(r'(bolt|screw|_pin$|_pin_|washer|PullNut|standoff)', n, re.I):
            continue
        bb = sh.BoundBox
        if bb.XMax < lo[0] or bb.XMin > hi[0] or bb.YMax < lo[1] or bb.YMin > hi[1] or bb.ZMax < lo[2] or bb.ZMin > hi[2]:
            continue
        if len(sh.Solids) > 1:                                  # 廠商模型：去掉小實體（螺絲、銷、標籤），同 26 的 tess()
            big = [x for x in sh.Solids if x.Volume > 150]
            if big:
                sh = Part.makeCompound(big)
        b = body_of(o)
        adj = {}                                                # 邊 → 相鄰面
        for f in sh.Faces:
            for e in f.Edges:
                adj.setdefault(e.hashCode(), []).append(f)
        out = segs.setdefault(b, [])
        seen = set()
        for e in sh.Edges:
            h = e.hashCode()
            if h in seen or e.Length < MIN_LEN:
                continue
            seen.add(h)
            try:
                mid = e.valueAt(e.FirstParameter + 0.5 * (e.LastParameter - e.FirstParameter))
            except Exception:
                continue
            fs = adj.get(h, [])
            if len(fs) == 2 and fs[0].isSame(fs[1]):            # 圓柱等的接縫線
                continue
            if not sharp(e, fs, mid):
                continue
            if isinstance(e.Curve, Part.Line):
                pts = [e.Vertexes[0].Point, e.Vertexes[-1].Point]
            else:
                pts = e.discretize(Deflection=DEFLECTION)
                if len(pts) > 64:
                    pts = e.discretize(64)
            P = np.array([[p.x, p.y, p.z] for p in pts])
            inside = ((P >= lo) & (P <= hi)).all(axis=1)
            if not inside.all():
                continue
            out.extend(np.stack([P[:-1], P[1:]], axis=1))
            n_edges += 1
        n_parts += 1
    arr = {k: np.array(v, np.float32).reshape(-1, 2, 3) for k, v in segs.items()}
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    np.savez_compressed(OUT, **arr)
    print("EDGES", n_parts, "parts", n_edges, "edges", {k: len(v) for k, v in arr.items()}, f"{time.time() - t0:.0f} s ->", OUT)


main()

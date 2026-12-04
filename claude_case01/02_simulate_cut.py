"""
Stage 2 - 02_simulate_cut.py（case01，呼叫 ../TOOLS 通用模組）
模擬上機的那份 .nc，雙模擬器交叉驗證：
  A. heightmap_sim（主判定，0.1 mm 高度場 + G0 撞刀檢查）
  B. pathsim_runner（規範要求的 PathSim 體素，輸出 CutMaterial 比對檔）
用法: freecadcmd.exe 02_simulate_cut.py <nc_path> <tag>
"""
import os, sys, json, time, functools
print = functools.partial(print, flush=True)

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
import numpy as np
from gcode_parser import parse_nc
from heightmap_sim import Tool, simulate
sys.path.insert(0, HERE)
import case_geom

OUT = os.path.join(HERE, "out")
args = [a for a in sys.argv[1:] if not a.endswith(".py")]
NC = args[0] if args else os.path.join(OUT, "case01_raw.nc")
TAG = args[1] if len(args) > 1 else "raw"
G = case_geom.from_tag(TAG)
STOCK = G.stock
TOOLS = {1: Tool("flat", 3.0), 2: Tool("ball", 3.0)}
FEEDS = {1: 1200.0, 2: 900.0}

T0 = time.time()
moves, ops = parse_nc(NC)
print(f"parsed {len(moves)} moves, ops={ops}")
report = {"nc": NC, "tag": TAG, "moves": len(moves), "ops": ops}

t = time.time()
sim = simulate(moves, TOOLS, STOCK, res=0.1, feeds=FEEDS, center_xy=(G.cx, G.cy))
print(f"heightmap sim {time.time()-t:.1f}s, rapid gouges: {len(sim.gouges)}")
print("est time (min):", sim.est_minutes)
np.save(os.path.join(OUT, f"heightmap_{TAG}.npy"), sim.hm.H)
report.update(op_stats=sim.op_stats, rapid_gouges=sim.gouges[:50], rapid_gouge_count=len(sim.gouges),
              est_minutes=sim.est_minutes, heightmap_secs=round(time.time() - t, 1))

import FreeCAD as App, Part
from pathsim_runner import run_pathsim, save_compare_doc, add_solid_from_mesh
t = time.time()
m_out, m_in = run_pathsim(moves, {k: (v.kind, v.r) for k, v in TOOLS.items()}, STOCK, res=0.12)
print(f"PathSim {time.time()-t:.1f}s, facets {m_in.CountFacets}")
m_in.write(os.path.join(OUT, f"cut_{TAG}_in.stl"))
report.update(pathsim_secs=round(time.time() - t, 1), mesh_in_volume=m_in.Volume, mesh_in_facets=m_in.CountFacets)

box = Part.makeBox(G.size, G.size, G.base)
hemi = Part.makeSphere(G.R, App.Vector(G.cx, G.cy, G.base), App.Vector(0, 0, 1), 0, 90)
doc = save_compare_doc(box.fuse(hemi).removeSplitter(), m_in, os.path.join(OUT, f"case01_{TAG}_compare.FCStd"))
report["secs_total"] = round(time.time() - T0, 1)
json.dump(report, open(os.path.join(OUT, f"stage2_{TAG}.json"), "w", encoding="utf-8"), indent=1, ensure_ascii=False)
print("stage2 done", report["secs_total"], "s")
print("building CutMaterial_Solid ...")     # 可能崩潰，故放最後
so = add_solid_from_mesh(doc, m_in)
doc.getObject("CutMaterial_Mesh").Visibility = False
doc.save()
print("CutMaterial_Solid volume", round(so.Shape.Volume, 1))

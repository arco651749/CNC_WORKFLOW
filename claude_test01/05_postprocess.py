"""Stage 5（test01）：呼叫 ../TOOLS/gcode_postprocess.py
用法: python 05_postprocess.py in.nc out.nc"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, HERE)
from gcode_postprocess import optimize
from heightmap_sim import Tool
import case_geom as G

rep = optimize(sys.argv[1], sys.argv[2], {1: Tool("flat", 3.0), 2: Tool("ball", 3.0)},
               G.STOCK, clearance=1.0, col_tol=0.002)
json.dump(rep, open(os.path.join(HERE, "out", "stage5_report.json"), "w"), indent=1)
print(json.dumps(rep, indent=1))

"""Stage 5（case01）：呼叫 ../TOOLS/gcode_postprocess.py
用法: python 05_postprocess.py in.nc out.nc [tag]（tag 用來讀尺寸，見 case_geom.py）"""
import os, sys, json
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from gcode_postprocess import optimize
from heightmap_sim import Tool
sys.path.insert(0, HERE)
import case_geom
G = case_geom.from_tag(sys.argv[3]) if len(sys.argv) > 3 else case_geom.Geom()

rep = optimize(sys.argv[1], sys.argv[2], {1: Tool("flat", 3.0), 2: Tool("ball", 3.0)},
               G.stock, clearance=1.0, col_tol=0.002)
json.dump(rep, open(os.path.join(HERE, "out", "stage5_report.json"), "w"), indent=1)
print(json.dumps(rep, indent=1))

"""診斷：球刀刀位的球心偏差，依 Z 分組（呼叫 ../TOOLS/analytic_paths.sphere_center_deviation）
用法: python diag_waterline.py out/case01_v1.nc [op_prefix]"""
import os, sys, collections
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from gcode_parser import parse_nc
from analytic_paths import Sphere, sphere_center_deviation

moves, _ = parse_nc(sys.argv[1])
prefix = sys.argv[2] if len(sys.argv) > 2 else "T2_06"
dev = sphere_center_deviation(moves, Sphere(40, 40, 10, 25, 10), 3.0, prefix)
zb = collections.defaultdict(list)
for z, az, d in dev:
    zb[int(z)].append((d, az))
for z in sorted(zb):
    v = [d for d, _ in zb[z]]; worst = max(zb[z])
    print(f"z {z:3d}: n={len(v):6d} dev min {min(v):+.3f} max {max(v):+.3f} mean {sum(v)/len(v):+.4f}  worst@az {worst[1]:.0f}")

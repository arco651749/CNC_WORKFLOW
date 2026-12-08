"""diag_compare.py — 診斷 twin 比對的最大殘料 / 過切格在哪裡（重跑 setup.nc，不改 twin）"""
import sys, os
HERE = os.path.dirname(os.path.abspath(__file__)); ROOT = os.path.join(HERE, "..")
sys.path.insert(0, os.path.join(ROOT, "twin")); sys.path.insert(0, os.path.join(ROOT, "TOOLS"))
import numpy as np
from workpiece import Workpiece
from setup_session import SetupSession
from scipy.ndimage import binary_erosion
wp = Workpiece.load("test01")
tw = wp.make_twin(truth=True)
ses = SetupSession(tw, os.path.join(HERE, "out", "diag"))
rep = ses.run(os.path.join(wp.out, "setup", "test01_setup.nc"))
print("ok", rep["ok"], rep["duration_min"])
hm = tw.hm
D = wp.design_heights(hm)
inside = binary_erosion(np.isfinite(D), iterations=max(1, int(round(1.5 / hm.res))))
E = np.where(inside, hm.H - D, np.nan)
print("res", hm.res, "origin", hm.x0, hm.y0)
xs = hm.x0 + (np.arange(hm.nx) + .5) * hm.res; ys = hm.y0 + (np.arange(hm.ny) + .5) * hm.res
X, Y = np.meshgrid(xs, ys)
for name, m in (("E>0.1", E > 0.1), ("E<-0.1", E < -0.1)):
    j, i = np.nonzero(m)
    print(name, m.sum())
    if m.sum():
        R = np.hypot(X[m] - 35, Y[m] - 25)
        print("  r range", R.min(), R.max(), "E range", E[m].min(), E[m].max(), "first", list(zip(X[m][:3], Y[m][:3], E[m][:3])))
np.save(os.path.join(HERE, "out", "diag_E.npy"), E)

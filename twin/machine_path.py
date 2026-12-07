"""
machine_path.py — 量測程式共用：v14 幾何換算（只用 CNC-DESIGN manifest，不需要 MuJoCo）、twin 的表面高度、沿 grblHAL 軌跡檢查碰撞

座標
  工作台座標（mm）：Y 軸 = 0 時的機台座標，台面 z 110。
  軸（axes）：X、Y、Z 軸位置；grblHAL 機械座標（MPos）= (X, −Y, Z)。G-code 一律用 G53（機械座標），不動使用者的 G54。
"""
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from twin_paths import DESIGN_ROOT              # noqa: E402
MAN = json.load(open(os.path.join(DESIGN_ROOT, "output", "v14", "mujoco", "manifest.json"), encoding="utf-8"))
RANGE = {k: tuple(v["range"]) for k, v in MAN["joints"].items() if k in ("X", "Y", "Z")}
SAFE_Z = RANGE["Z"][1]
CAM = MAN["camera"]
FIELD_X, FIELD_Y = CAM["fov"]                      # 16.8 × 14.0（影像右 = +X）
PROBE_STROKE = 60.0
BALL = MAN["probe_ball"]
TABLE_TOP = 110.0


def _to(site_home, p):
    return {"X": p[0] - site_home[0], "Y": site_home[1] - p[1], "Z": p[2] - site_home[2]}


def camera_over(x, y, z_surface):
    """相機焦平面對到工作台點 (x, y, z_surface) 的軸位置"""
    return _to([CAM["axis_xy"][0], CAM["axis_xy"][1], CAM["lens_front_z"] - CAM["wd"]], (x, y, z_surface))


def camera_point(ax):
    """軸位置 → 相機光軸與焦平面交點（工作台座標）"""
    return (ax["X"] + CAM["axis_xy"][0], CAM["axis_xy"][1] - ax["Y"], ax["Z"] + CAM["lens_front_z"] - CAM["wd"])


def probe_at(x, y, z):
    """探棒（放下）球心在工作台點 (x, y, z) 的軸位置"""
    b = BALL["centre"]
    return _to([b[0], b[1], b[2] - PROBE_STROKE], (x, y, z))


def ball_point(ax):
    """軸位置 → 探棒（放下）球心的工作台座標"""
    b = BALL["centre"]
    return (ax["X"] + b[0], b[1] - ax["Y"], ax["Z"] + b[2] - PROBE_STROKE)


def mach(ax):
    return (ax["X"], -ax["Y"], ax["Z"])


def axes_of(m):
    return {"X": float(m[0]), "Y": -float(m[1]), "Z": float(m[2])}


def g53(cmd, m=None, **kw):
    """G53 移動一行：g53("G0", X=.., Z=..) 或 g53("G1", (x, y, z), F=..)"""
    w = dict(zip("XYZ", m)) if m is not None else {}
    w.update({k: v for k, v in kw.items() if k in "XYZ"})
    s = f"G53 {cmd} " + " ".join(f"{k}{w[k]:.4f}" for k in "XYZ" if k in w)
    if "F" in kw:
        s += f" F{kw['F']:.0f}"
    return s


def in_travel(ax):
    return {k: round(v, 3) for k, v in ax.items() if k in RANGE and not (RANGE[k][0] - 1e-6 <= v <= RANGE[k][1] + 1e-6)}


# ---------------------------------------------------------------------- twin：表面高度（工作台座標）
def surface_z(tw, X, Y):
    """工作台點 (X, Y)（陣列）的最高表面 z：台面 110、毛坯（切削高度場，含歪斜）、夾具頂"""
    X = np.asarray(X, float); Y = np.asarray(Y, float)
    Z = np.full(X.shape, TABLE_TOP)
    ox, oy, oz = tw.work_origin
    c, s = math.cos(math.radians(tw.yaw)), math.sin(math.radians(tw.yaw))
    dx, dy = X - ox, Y - oy
    U, W = c * dx + s * dy, -s * dx + c * dy                 # 毛坯（設計）座標
    for f in tw.fixtures:                                    # 夾具：cnc_twin 只平移（不跟毛坯歪斜），再轉自己的 yaw
        fc, fs = math.cos(math.radians(f.get("yaw", 0.0))), math.sin(math.radians(f.get("yaw", 0.0)))
        du, dw = dx - f["centre"][0], dy - f["centre"][1]
        a, b = fc * du + fs * dw, -fs * du + fc * dw
        inside = (np.abs(a) <= f["size"][0] / 2) & (np.abs(b) <= f["size"][1] / 2)
        Z = np.where(inside, np.maximum(Z, oz + f["base_z"] + f["size"][2]), Z)
    if tw.stock:
        hm = tw.hm
        i = np.floor((U - hm.x0) / hm.res).astype(int); j = np.floor((W - hm.y0) / hm.res).astype(int)
        ok = (i >= 0) & (i < hm.nx) & (j >= 0) & (j < hm.ny)
        h = np.full(X.shape, -np.inf)
        h[ok] = oz + hm.H[j[ok], i[ok]]
        Z = np.maximum(Z, h)
    return Z


# ---------------------------------------------------------------------- twin：沿軌跡檢查碰撞
TOUCH_PARTS = ("Probe_ball", "Probe_stylus")


def check_path(tw, g, step=0.5, probe_port=1, touch_tol=0.5, stop=True):
    """沿 grblHAL 軌跡（g = run_gcode 結果，機械模式）每 step mm 檢查碰撞、行程。
    探棒放下（Aux probe_port ON）時 P 軸伸出；球／探針碰到表面 < touch_tol mm 算探測接觸（正常），更深算撞。
    回傳 dict(crashes, out_of_travel, checked)。"""
    sb = tw.sb
    t, M = g["t"], g["machine"]
    seg = [(d["t"], d["t"] + (d["pulse_ms"] / 1000 if d["pulse_ms"] is not None else 1e9)) for d in g["triggers"] if d["port"] == probe_port]
    crashes, oot, last, n = [], [], None, 0
    for k in range(len(t)):
        p = np.asarray(M[k], float)
        if last is not None and np.linalg.norm(p - last) < step and k != len(t) - 1:
            continue
        last = p
        ax = axes_of(p)
        bad = in_travel(ax)
        if bad:
            oot.append(dict(t=round(float(t[k]), 3), axes=bad))
            if stop:
                break
            continue
        down = any(a <= t[k] < b for a, b in seg)
        sb._set(dict(ax, P=PROBE_STROKE if down else 0.0))
        n += 1
        cr, fx, _ = tw._classify()
        cr = [c for c in cr + fx if not (c[0].startswith(TOUCH_PARTS) and down and c[2] > -touch_tol)]
        if cr:
            crashes.append(dict(t=round(float(t[k]), 3), machine=[round(float(v), 3) for v in p], probe_down=down, parts=cr[:3]))
            if stop:
                break
    sb._set({"P": 0.0})
    return dict(crashes=crashes, out_of_travel=oot, checked=n)


def interp_machine(g, tq):
    """軌跡在時間 tq 的機械座標與速度（mm/s）"""
    t, M = np.asarray(g["t"]), np.asarray(g["machine"], float)
    p = np.array([np.interp(tq, t, M[:, i]) for i in range(3)])
    h = 0.004
    v = (np.array([np.interp(tq + h, t, M[:, i]) for i in range(3)]) - np.array([np.interp(tq - h, t, M[:, i]) for i in range(3)])) / (2 * h)
    return p, v

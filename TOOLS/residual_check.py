"""
residual_check.py — 三層驗證閘門的通用部分（numpy，不需 FreeCAD）

  Tier 1  check_coverage(op_stats, rules)      工序實際 G1 座標是否到達目標邊界
  Tier 2  full_field_errors(...) + overcut     全場逐格法向誤差，< -tol 即過切
  Tier 3  regional_report(...)                 分區殘料（最大值 / 位置 / 體積）+ 半徑環剖面

目標幾何可以用：
  (a) 解析高度函數 target_fn(X, Y) -> h        —— 最精確（例如半球）
  (b) target_heightmap.py 從 FreeCAD 實體算出的高度場陣列 —— 任意 3 軸零件
法向誤差預設以 e_n = e_v / sqrt(1 + |∇h|²) 近似；解析曲面可傳 normal_error_fn 覆寫成精確值。

典型用法見 claude_case01/03_check_residual.py。
"""
import json
import math

import numpy as np


import builtins
import sys


def print(*args, **kw):   # noqa: A001
    """freecadcmd 在 Windows 的 stdout 是 cp950：遇到無法編碼的字元會丟例外且被靜默吞掉，
    導致腳本中途停止卻沒有任何錯誤訊息。這裡改成以 '?' 取代無法編碼的字元。"""
    kw.setdefault("flush", True)
    try:
        builtins.print(*args, **kw)
    except UnicodeEncodeError:
        enc = getattr(sys.stdout, "encoding", None) or "ascii"
        builtins.print(*[str(a).encode(enc, "replace").decode(enc) for a in args], **kw)


class Gate:
    """收集 PASS / NG 結果"""

    def __init__(self, verbose=True):
        self.checks, self.ok, self.verbose = [], True, verbose

    def __call__(self, name, cond, detail):
        cond = bool(cond)
        self.ok &= cond
        self.checks.append(dict(check=name, result="PASS" if cond else "NG", detail=detail))
        if self.verbose:
            print(f"[{'PASS' if cond else ' NG '}] {name}: {detail}")
        return cond

    @property
    def verdict(self):
        return "OK" if self.ok else "NG"


# ------------------------------------------------------------------ Tier 1
def check_coverage(op_stats, rules, gate):
    """rules: list of dict(name, op (名稱前綴), key, 以及 eq+tol，或 ge、le（可同時給 = 範圍）)
    例: dict(name="肩部到 Z10", op="T1_03", key="minZ", eq=10.0, tol=1e-3)
        dict(name="螺旋最低刀尖", op="T2_07", key="minZ", ge=8.0, le=8.6)"""
    for r in rules:
        st = next((v for k, v in op_stats.items() if k.startswith(r["op"])), None)
        if st is None:
            gate(r["name"], False, f"找不到工序 {r['op']}*")
            continue
        v = st.get(r["key"])
        conds = []
        if "eq" in r:
            conds.append((v is not None and abs(v - r["eq"]) <= r.get("tol", 1e-3), f"== {r['eq']} ± {r.get('tol', 1e-3)}"))
        if "ge" in r:
            conds.append((v is not None and v >= r["ge"], f">= {r['ge']}"))
        if "le" in r:
            conds.append((v is not None and v <= r["le"], f"<= {r['le']}"))
        if not conds:
            raise ValueError(f"check_coverage 規則 {r['name']!r} 沒有 eq / ge / le")
        ok = all(c for c, _ in conds); want = " 且 ".join(w for _, w in conds)
        gate(r["name"], ok, f"{r['op']}.{r['key']} = {v if v is None else round(v, 4)} (要求 {want})")


# ------------------------------------------------------------------ Tier 2 / 3
def full_field_errors(H, xs, ys, target, normal_error_fn=None, wall_slope_deg=85.0):
    """回傳 dict(X, Y, h, err_v, err_n, wall)
    target: callable(X, Y) 或與 H 同形狀的陣列
    wall:   目標曲面近乎垂直 / 高度跳變的格子（不評，否則量化誤差爆量）"""
    X, Y = np.meshgrid(xs, ys)
    h = target(X, Y) if callable(target) else np.asarray(target)
    res = float(xs[1] - xs[0])
    gy, gx = np.gradient(h, res)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    wall = slope > wall_slope_deg
    err_v = H - h
    err_n = normal_error_fn(X, Y, H, h) if normal_error_fn else err_v / np.sqrt(1 + gx ** 2 + gy ** 2)
    return dict(X=X, Y=Y, h=h, err_v=err_v, err_n=err_n, wall=wall, slope=slope, res=res)


def overcut_check(F, gate, tol=0.010, mask=None):
    valid = ~F["wall"] if mask is None else (~F["wall"] & mask)
    over = valid & (F["err_n"] < -tol)
    n = int(over.sum())
    if n:
        k = np.argmin(np.where(over, F["err_n"], np.inf))
        j, i = np.unravel_index(k, F["err_n"].shape)
        det = (f"{n} 格 ({n * F['res'] ** 2:.1f} mm2), 最深 {F['err_n'][j, i]:.4f} mm @ "
               f"({F['X'][j, i]:.2f}, {F['Y'][j, i]:.2f}, z={F['h'][j, i] + F['err_v'][j, i]:.3f})")
    else:
        det = f"0 格；最小法向誤差 {np.min(np.where(valid, F['err_n'], np.inf)):.4f} mm"
    gate(f"全場過切 (門檻 -{tol} mm, 格距 {F['res']} mm)", n == 0, det)
    return n


def slope_regions(F, part_mask, floor_z):
    """預設分區：外圍毛坯 / 平面 / 緩坡 (<45°) / 陡坡 (45~wall)"""
    s = F["slope"]
    valid = ~F["wall"]
    return {
        "outer_stock": ~part_mask & valid,
        "flat": part_mask & valid & (s < 3),
        "gentle": part_mask & valid & (s >= 3) & (s < 45),
        "steep": part_mask & valid & (s >= 45),
    }


def regional_report(F, regions, tolerances, gate, default_tol=0.03):
    out = {}
    res2 = F["res"] ** 2
    for name, msk in regions.items():
        if not msk.any():
            continue
        e = np.where(msk, F["err_n"], -np.inf)
        k = int(np.argmax(e)); j, i = np.unravel_index(k, e.shape)
        emax = float(e[j, i])
        vol = float(np.clip(np.where(msk, F["err_v"], 0), 0, None).sum() * res2)
        tol = tolerances.get(name, default_tol)
        z = F["h"][j, i] + F["err_v"][j, i]
        out[name] = dict(max_residual=round(emax, 4), at=[round(float(F["X"][j, i]), 2), round(float(F["Y"][j, i]), 2),
                                                           round(float(z), 3)], residual_volume_mm3=round(vol, 2),
                         cells=int(msk.sum()), tol=tol)
        gate(f"殘料 {name}", emax <= tol,
             f"最大 {emax:+.4f} mm @ ({F['X'][j, i]:.2f},{F['Y'][j, i]:.2f},z={z:.3f})，體積 {vol:.2f} mm3，門檻 {tol}")
    return out


def ring_profile(F, center, r_max, step=1.0, mask=None, verbose=True):
    R = np.hypot(F["X"] - center[0], F["Y"] - center[1])
    valid = ~F["wall"] if mask is None else (~F["wall"] & mask)
    rings = []
    for r0 in np.arange(0, r_max, step):
        m = valid & (R >= r0) & (R < r0 + step)
        if m.any():
            e = F["err_n"][m]
            rings.append(dict(r=f"{r0:g}-{r0 + step:g}", min=round(float(e.min()), 4),
                              max=round(float(e.max()), 4), mean=round(float(e.mean()), 4)))
    if verbose:
        print("半徑環剖面 (法向誤差 mm):")
        for rr in rings:
            print(f"   r {rr['r']:>7}: min {rr['min']:+.4f}  max {rr['max']:+.4f}  mean {rr['mean']:+.4f}")
    return rings


def save_error_map(F, path, title="full-field error map", vlim=0.1):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except Exception as e:
        print("matplotlib 不可用:", e)
        return False
    ext = [F["X"].min() - F["res"] / 2, F["X"].max() + F["res"] / 2,
           F["Y"].min() - F["res"] / 2, F["Y"].max() + F["res"] / 2]
    fig, ax = plt.subplots(figsize=(7, 6))
    im = ax.imshow(np.where(F["wall"], np.nan, F["err_n"]), origin="lower", extent=ext,
                   cmap="RdBu_r", vmin=-vlim, vmax=vlim)
    plt.colorbar(im, label="normal error (mm)  + residual / - overcut")
    ax.set_title(title)
    fig.savefig(path, dpi=110, bbox_inches="tight")
    plt.close(fig)
    return True


def write_result(path, gate, **extra):
    json.dump(dict(verdict=gate.verdict, checks=gate.checks, **extra),
              open(path, "w", encoding="utf-8"), indent=1, ensure_ascii=False)

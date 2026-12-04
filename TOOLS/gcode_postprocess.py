"""
gcode_postprocess.py — Stage 5 G-code 後處理最佳化（numpy，不需 FreeCAD）

  1. 提刀高度分級：工序內「G0 Z上 → G0 XY... → 下刀」三段式，依「當下」殘留材料高度場
     算出移刀路徑下方最高材料 + clearance，取代固定 SafeHeight（不動工序首尾 / 換刀）
  2. 刪除零長度 G1
  3. 圓弧擬合（G2/G3，XY 圓弧 + Z 線性 = 螺旋圓弧）：連續 G1 點都在容差 arc_tol 內才換成圓弧，
     G-code 行數大幅減少、控制器前瞻比較順（精確等高線每層同一個 Z，效果最好）
  4. 共線微段壓縮（3D 偏差 ≤ col_tol，同進給）
  5. 註解清理：註解內的括號改成方括號、不成對的括號補齊。grblHAL 遇到巢狀／不成對括號回 error:93，
     而且之後每一行都拒收（twin/grblhal_runner 實測：case01 v6 的 T2 整道 575 行被拒）

    python gcode_postprocess.py in.nc out.nc --stock -1 -1 0 81 81 36 --tool 1 flat 3 --tool 2 ball 3

⚠️ 輸出後必須重跑 Stage 2 + Stage 3（Post-Optimization Safety Gate），並比對最終高度場與最佳化前相同。
"""
import argparse
import json
import math
import re

from gcode_parser import parse_nc
from heightmap_sim import HeightMap, Tool

_g1 = re.compile(r"^G1((?:\s+[XYZF][-+]?\d*\.?\d+)+)\s*$")
_num = lambda s, a: re.search(a + r"\s*[-+]?\d", s) is not None


def _is_g0(s):
    return s.startswith("G0 ") or s == "G0"


def lower_retracts(lines, moves, tools, stock, clearance=1.0, res=0.2, min_gain=0.5):
    by_line = {}
    for mv in moves:
        by_line.setdefault(mv["line"], []).append(mv)
    hm = HeightMap(stock[0], stock[1], stock[3], stock[4], stock[5], res)
    out = list(lines)
    n_opt, saved = 0, 0.0
    in_op = False
    N = len(lines)
    for i in range(N):
        s = lines[i].strip()
        if "(begin operation" in s.lower():
            in_op = True
        ln = i + 1
        if in_op and _is_g0(s) and _num(s, "Z") and not _num(s, "X") and not _num(s, "Y") and ln in by_line:
            mv = by_line[ln][0]
            z_up, z_from = mv["p1"][2], mv["p0"][2]
            j, xy = i + 1, []
            while j < N and _is_g0(lines[j].strip()) and not _num(lines[j], "Z") and (_num(lines[j], "X") or _num(lines[j], "Y")):
                xy.append(j); j += 1
            if (xy and z_up > z_from and j < N and _num(lines[j], "Z") and not _num(lines[j], "X")
                    and not _num(lines[j], "Y") and (j + 1) in by_line and by_line[j + 1][0]["p1"][2] < z_up
                    and mv["tool"] in tools):
                tool = tools[mv["tool"]]
                path = [mv["p0"][:2]] + [by_line[k + 1][0]["p1"][:2] for k in xy]
                z_down = by_line[j + 1][0]["p1"][2]
                need = max(hm.max_under(path, tool.r) + clearance, z_from, z_down)
                if need < z_up - min_gain:
                    out[i] = re.sub(r"Z\s*[-+]?\d*\.?\d+", f"Z{need:.3f}", lines[i])
                    n_opt += 1; saved += 2 * (z_up - need)
        for mv in by_line.get(ln, []):
            if mv["tool"] in tools:
                hm.carve(mv["p0"], mv["p1"], tools[mv["tool"]])
    return out, dict(retracts_lowered=n_opt, z_travel_saved_mm=round(saved, 1))


def compress_g1(lines, col_tol=0.002, max_run=200):
    """刪零長度 G1 + 共線壓縮。只處理純 "G1 X.. Y.. Z.. [F..]" 行；F 改變處斷開"""
    out, pos = [], [0.0, 0.0, 50.0]
    run = []                     # [(xyz, F or None)]
    stats = dict(zero_len_removed=0, collinear_removed=0)

    def dev(p, a, b):
        d = [b[k] - a[k] for k in range(3)]; v = [p[k] - a[k] for k in range(3)]
        L2 = sum(c * c for c in d)
        t = 0.0 if L2 < 1e-18 else max(0.0, min(1.0, sum(v[k] * d[k] for k in range(3)) / L2))
        return math.dist(p, [a[k] + t * d[k] for k in range(3)])

    def flush(start):
        if not run:
            return
        keep, a = [], start
        k = 0
        while k < len(run):
            # 從 anchor a 往後延伸，直到中間點偏差超過容差
            best = k
            for m in range(k, min(len(run), k + max_run)):
                if run[m][1] is not None and m > k:
                    break
                if all(dev(run[q][0], a, run[m][0]) <= col_tol for q in range(k, m)):
                    best = m
                else:
                    break
            keep.append(best)
            a = run[best][0]
            k = best + 1
        stats["collinear_removed"] += len(run) - len(keep)
        for q in keep:
            p, f = run[q]
            out.append(f"G1 X{p[0]:.3f} Y{p[1]:.3f} Z{p[2]:.3f}" + (f" F{f:g}" if f is not None else ""))
        run.clear()

    run_start = list(pos)
    feed = None                    # 目前模態進給；grbl_post 每行都帶 F，只有「數值改變」才算進給變更
    for s in lines:
        m = _g1.match(s.strip())
        if m:
            g = {k: float(v) for k, v in re.findall(r"([XYZF])([-+]?\d*\.?\d+)", m.group(1))}
            p = [g.get("X", pos[0]), g.get("Y", pos[1]), g.get("Z", pos[2])]
            f_new = g.get("F")
            f_change = f_new is not None and f_new != feed
            if f_change:
                feed = f_new
            if math.dist(p, pos) < 1e-6:
                stats["zero_len_removed"] += 1
                if f_change:          # 保留進給變更
                    flush(run_start); out.append(f"G1 F{feed:g}"); run_start = list(pos)
                continue
            if f_change and run:
                flush(run_start); run_start = list(pos)
            if not run:
                run_start = list(pos)
            run.append((p, feed if f_change else None))
            pos = p
            continue
        flush(run_start)
        out.append(s)
        code = re.sub(r"\(.*?\)", "", s)
        mf = re.search(r"F\s*([-+]?\d*\.?\d+)", code)
        if mf and re.match(r"^G[0-3]\b", s.strip()):
            feed = float(mf.group(1))
        if re.match(r"^G[0-3]\b", s.strip()):
            for ax, idx in (("X", 0), ("Y", 1), ("Z", 2)):
                mm = re.search(ax + r"\s*([-+]?\d*\.?\d+)", s)
                if mm:
                    pos[idx] = float(mm.group(1))
        run_start = list(pos)
    flush(run_start)
    return out, stats


def _arc_fit(P, tol, max_sweep, r_min, r_max):
    """P: (n, 3) 連續點（含起點）。以首、中、末三點定 XY 圓，檢查所有點：XY 半徑偏差 ≤ tol、角度單調同向、
    總掃角 ≤ max_sweep、Z 對角度線性 ≤ tol。
    （原始點是曲線上的精確點、直線段才是近似，所以不檢查弦中點；圓弧比原本的折線更接近真實曲線。）
    成功回傳 (cx, cy, cw)，否則 None。"""
    import numpy as np
    a, m, b = P[0, :2], P[len(P) // 2, :2], P[-1, :2]
    d = 2 * (a[0] * (m[1] - b[1]) + m[0] * (b[1] - a[1]) + b[0] * (a[1] - m[1]))
    if abs(d) < 1e-12:
        return None
    ux = ((a @ a) * (m[1] - b[1]) + (m @ m) * (b[1] - a[1]) + (b @ b) * (a[1] - m[1])) / d
    uy = ((a @ a) * (b[0] - m[0]) + (m @ m) * (a[0] - b[0]) + (b @ b) * (m[0] - a[0])) / d
    R = math.hypot(a[0] - ux, a[1] - uy)
    if not (r_min <= R <= r_max):
        return None
    rr = np.hypot(P[:, 0] - ux, P[:, 1] - uy)
    if np.abs(rr - R).max() > tol:
        return None
    th = np.unwrap(np.arctan2(P[:, 1] - uy, P[:, 0] - ux))
    dth = np.diff(th)
    if not ((dth > 1e-9).all() or (dth < -1e-9).all()):
        return None
    sweep = th[-1] - th[0]
    if abs(sweep) > max_sweep:
        return None
    zp = P[0, 2] + (P[-1, 2] - P[0, 2]) * (th - th[0]) / sweep
    if np.abs(P[:, 2] - zp).max() > tol:
        return None
    return ux, uy, sweep < 0


def fit_arcs(lines, arc_tol=0.002, min_seg=4, max_sweep_deg=270.0, r_min=0.05, r_max=2000.0, decimals=4):
    """連續的純 G1 行（同進給）擬合成 G2/G3。回傳 (out_lines, stats)"""
    import numpy as np
    out, pos = [], [0.0, 0.0, 50.0]
    run = []
    feed = None
    stats = dict(arcs=0, g1_to_arcs=0)
    fmt = f"{{:.{decimals}f}}"
    max_sweep = math.radians(max_sweep_deg)

    def emit_line(p, f):
        out.append(f"G1 X{fmt.format(p[0])} Y{fmt.format(p[1])} Z{fmt.format(p[2])}" + (f" F{f:g}" if f is not None else ""))

    def flush(start):
        if not run:
            return
        P = np.array([start] + [q for q, _ in run])
        F = [f for _, f in run]
        n = len(run)
        i = 0
        while i < n:
            best = None
            j = i + min_seg
            if j <= n:
                hi = None
                step = min_seg
                while j <= n:                         # 指數成長找上限
                    fit = _arc_fit(P[i:j + 1], arc_tol, max_sweep, r_min, r_max)
                    if fit is None:
                        hi = j
                        break
                    best = (j, fit)
                    step *= 2
                    j = i + step
                if best is not None:
                    lo = best[0]
                    hi = min(hi if hi is not None else n + 1, n + 1)
                    while hi - lo > 1:                # 二分找最長
                        mid = (lo + hi) // 2
                        fit = _arc_fit(P[i:mid + 1], arc_tol, max_sweep, r_min, r_max)
                        if fit is None:
                            hi = mid
                        else:
                            lo, best = mid, (mid, fit)
            if best is None:
                emit_line(P[i + 1], F[i])
                i += 1
                continue
            j, (ux, uy, cw) = best
            s0, e = P[i], P[j]
            out.append(f"{'G2' if cw else 'G3'} X{fmt.format(e[0])} Y{fmt.format(e[1])} Z{fmt.format(e[2])} "
                       f"I{fmt.format(ux - s0[0])} J{fmt.format(uy - s0[1])}" + (f" F{F[i]:g}" if F[i] is not None else ""))
            stats["arcs"] += 1; stats["g1_to_arcs"] += j - i
            i = j
        run.clear()

    run_start = list(pos)
    for s in lines:
        m = _g1.match(s.strip())
        if m:
            g = {k: float(v) for k, v in re.findall(r"([XYZF])([-+]?\d*\.?\d+)", m.group(1))}
            p = [g.get("X", pos[0]), g.get("Y", pos[1]), g.get("Z", pos[2])]
            f_new = g.get("F")
            f_change = f_new is not None and f_new != feed
            if f_change:
                feed = f_new
                if run:
                    flush(run_start)
            if not run:
                run_start = list(pos)
            run.append((p, feed if f_change else None))
            pos = p
            continue
        flush(run_start)
        out.append(s)
        code = re.sub(r"\(.*?\)", "", s)
        mf = re.search(r"F\s*([-+]?\d*\.?\d+)", code)
        if mf and re.match(r"^G[0-3]\b", s.strip()):
            feed = float(mf.group(1))
        if re.match(r"^G[0-3]\b", s.strip()):
            for ax, idx in (("X", 0), ("Y", 1), ("Z", 2)):
                mm = re.search(ax + r"\s*([-+]?\d*\.?\d+)", code)
                if mm:
                    pos[idx] = float(mm.group(1))
        run_start = list(pos)
    flush(run_start)
    return out, stats


def sanitize_comments(lines):
    """每行的 (...) 註解：內部括號 → 方括號；不成對的 ( 或 ) 修成成對；整行註解只留頭尾一對括號。回傳 (lines, n_fixed)"""
    out, n = [], 0
    for s in lines:
        if "(" not in s and ")" not in s:
            out.append(s); continue
        st = s.strip()
        if st.startswith("("):
            # 整行註解：保留頭尾一對括號，中間的括號全部改方括號。
            # FreeCAD 後處理會吃掉內層 "("，留下「(… c40,40,10) zf 10 …)」：第一個 ) 就結束註解，後面變成 G-code（error:2）
            body = st[1:-1] if st.endswith(")") else st[1:]
            t = "(" + body.replace("(", "[").replace(")", "]") + ")"
            n += t != st
            out.append(t); continue
        res, depth, buf, changed = [], 0, [], False
        for ch in s:
            if ch == "(":
                if depth == 0:
                    res.append("(")
                else:
                    res.append("["); changed = True
                depth += 1
            elif ch == ")":
                if depth == 0:
                    changed = True                          # 多出來的右括號：丟掉
                    continue
                depth -= 1
                res.append(")" if depth == 0 else "]")
                if depth > 0:
                    changed = True
            else:
                res.append(ch)
        if depth > 0:                                       # 少了右括號：補上（巢狀的補 ]）
            res.extend(["]"] * (depth - 1) + [")"]); changed = True
        t = "".join(res)
        n += changed
        out.append(t)
    return out, n


def optimize(src, dst, tools, stock, clearance=1.0, col_tol=0.002, arcs=True, arc_tol=0.002):
    lines = open(src, encoding="utf-8").read().split("\n")
    moves, _ = parse_nc(src)
    out, r1 = lower_retracts(lines, moves, tools, stock, clearance)
    out, n_cm = sanitize_comments(out)
    r1["comments_fixed"] = n_cm
    r3 = {}
    if arcs:
        out, r3 = fit_arcs(out, arc_tol)
    out, r2 = compress_g1(out, col_tol)
    open(dst, "w", encoding="utf-8").write("\n".join(out))
    return dict(src=src, dst=dst, lines_before=len(lines), lines_after=len(out), **r1, **r3, **r2)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("src"); ap.add_argument("dst")
    ap.add_argument("--stock", nargs=6, type=float, required=True, metavar=("XMIN", "YMIN", "ZMIN", "XMAX", "YMAX", "ZMAX"))
    ap.add_argument("--tool", nargs=3, action="append", required=True, metavar=("NUM", "KIND", "RADIUS"))
    ap.add_argument("--clearance", type=float, default=1.0)
    ap.add_argument("--col-tol", type=float, default=0.002)
    ap.add_argument("--no-arcs", action="store_true", help="不做圓弧擬合")
    ap.add_argument("--arc-tol", type=float, default=0.002)
    a = ap.parse_args()
    tools = {int(n): Tool(k, float(r)) for n, k, r in a.tool}
    print(json.dumps(optimize(a.src, a.dst, tools, tuple(a.stock), a.clearance, a.col_tol,
                              arcs=not a.no_arcs, arc_tol=a.arc_tol), indent=1))

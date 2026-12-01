"""
gcode_postprocess.py — Stage 5 G-code 後處理最佳化（numpy，不需 FreeCAD）

  1. 提刀高度分級：工序內「G0 Z上 → G0 XY... → 下刀」三段式，依「當下」殘留材料高度場
     算出移刀路徑下方最高材料 + clearance，取代固定 SafeHeight（不動工序首尾 / 換刀）
  2. 刪除零長度 G1
  3. 共線微段壓縮（3D 偏差 ≤ col_tol，同進給）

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


def optimize(src, dst, tools, stock, clearance=1.0, col_tol=0.002):
    lines = open(src, encoding="utf-8").read().split("\n")
    moves, _ = parse_nc(src)
    out, r1 = lower_retracts(lines, moves, tools, stock, clearance)
    out, r2 = compress_g1(out, col_tol)
    open(dst, "w", encoding="utf-8").write("\n".join(out))
    return dict(src=src, dst=dst, lines_before=len(lines), lines_after=len(out), **r1, **r2)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("src"); ap.add_argument("dst")
    ap.add_argument("--stock", nargs=6, type=float, required=True, metavar=("XMIN", "YMIN", "ZMIN", "XMAX", "YMAX", "ZMAX"))
    ap.add_argument("--tool", nargs=3, action="append", required=True, metavar=("NUM", "KIND", "RADIUS"))
    ap.add_argument("--clearance", type=float, default=1.0)
    ap.add_argument("--col-tol", type=float, default=0.002)
    a = ap.parse_args()
    tools = {int(n): Tool(k, float(r)) for n, k, r in a.tool}
    print(json.dumps(optimize(a.src, a.dst, tools, tuple(a.stock), a.clearance, a.col_tol), indent=1))

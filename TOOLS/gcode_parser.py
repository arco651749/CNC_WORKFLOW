"""
gcode_parser.py — GRBL / 通用 RS-274 G-code 解析器（純 Python，不需 FreeCAD）

    from gcode_parser import parse_nc
    moves, ops = parse_nc("job.nc")

回傳
  moves: list[dict]  每筆一段直線位移
         op    : 所屬工序（取自 "(Begin operation: XXX)" 註解）
         tool  : 刀號（取自 "M6 Tn"，也認被註解掉的 "( M6 Tn )"）
         g     : 0 = 快速移動, 1 = 切削（G2/G3 已依 arc_tol 弦高線性插補成 G1）
         p0,p1 : 起點 / 終點 (x, y, z)，皆為刀尖座標
         line  : 原始行號（1 起算）
         arc   : True 表示由圓弧插補而來
         f     : 當下的模態進給 F（mm/min；檔案中尚未出現 F 時為 None）
  ops:   工序名稱依出現順序

支援: G0/G1/G2/G3 (XY 平面, I/J 增量圓心), G90/G91, 整圈圓弧, 螺旋圓弧 (Z 線性)。
不支援: G18/G19 平面、R 格式圓弧、固定循環 (G81..)、刀長補正 —— 遇到請先後處理展開。
弦高: 預設 0.0005 mm。0.005 mm 會在凸面上人為製造約 0.005 mm 的假過切。
"""
import math
import re

_word = re.compile(r"([A-Z])\s*([-+]?\d*\.?\d+)")
_op_re = re.compile(r"\(begin operation:\s*([^)]+)\)", re.I)
_m6_comment = re.compile(r"\(\s*M0?6\s*T(\d+)\s*\)", re.I)


def parse_nc(path, arc_tol=0.0005, start_pos=(0.0, 0.0, 50.0)):
    moves, ops = [], []
    pos = list(start_pos)
    g_mode, tool, op = 0, 0, "(start)"
    feed = None                           # 模態進給 (mm/min，G94)
    absolute = True
    with open(path, encoding="utf-8") as f:
        for ln, raw in enumerate(f, 1):
            line = raw.strip()
            if not line:
                continue
            m = _op_re.search(line)
            if m:
                op = m.group(1).strip()
                ops.append(op)
                continue
            mt = _m6_comment.search(line)
            if mt:
                tool = int(mt.group(1))
                continue
            code = re.sub(r"\(.*?\)", "", line).split(";")[0].upper()
            if not code.strip():
                continue
            vals, gs = {}, []
            for k, v in _word.findall(code):
                if k == "G":
                    gs.append(float(v))
                elif k != "M":
                    vals[k] = float(v)
            if "F" in vals:
                feed = vals["F"]
            if "T" in vals and re.search(r"M0?6\b", code):
                tool = int(vals["T"])
            for g in gs:
                if g in (0, 1, 2, 3):
                    g_mode = int(g)
                elif g == 90:
                    absolute = True
                elif g == 91:
                    absolute = False
            if not any(k in vals for k in "XYZ"):
                continue
            tgt = list(pos)
            for i, a in enumerate("XYZ"):
                if a in vals:
                    tgt[i] = vals[a] if absolute else pos[i] + vals[a]
            if g_mode in (0, 1):
                moves.append(dict(op=op, tool=tool, g=g_mode, p0=tuple(pos), p1=tuple(tgt), line=ln, f=feed))
            else:
                moves.extend(_arc(pos, tgt, vals, g_mode, arc_tol, op, tool, ln, feed))
            pos = tgt
    return moves, ops


def _arc(pos, tgt, vals, g_mode, arc_tol, op, tool, ln, feed=None):
    cx = pos[0] + vals.get("I", 0.0)
    cy = pos[1] + vals.get("J", 0.0)
    r = math.hypot(pos[0] - cx, pos[1] - cy)
    a0 = math.atan2(pos[1] - cy, pos[0] - cx)
    a1 = math.atan2(tgt[1] - cy, tgt[0] - cx)
    sweep = a1 - a0
    if g_mode == 2:                       # CW
        if sweep >= -1e-12:
            sweep -= 2 * math.pi
    elif sweep <= 1e-12:                  # CCW
        sweep += 2 * math.pi
    if r > 1e-9:
        dth = 2 * math.acos(max(-1.0, min(1.0, 1 - arc_tol / r)))
        n = max(2, int(math.ceil(abs(sweep) / max(dth, 1e-4))))
    else:
        n = 1
    out, prev = [], tuple(pos)
    for k in range(1, n + 1):
        t = k / n
        a = a0 + sweep * t
        p = tuple(tgt) if k == n else (cx + r * math.cos(a), cy + r * math.sin(a), pos[2] + (tgt[2] - pos[2]) * t)
        out.append(dict(op=op, tool=tool, g=1, p0=prev, p1=p, line=ln, arc=True, f=feed))
        prev = p
    return out

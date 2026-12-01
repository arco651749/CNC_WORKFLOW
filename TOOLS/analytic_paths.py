"""
analytic_paths.py — 解析刀路產生器（凸球面 / 球冠凸台，坐落於水平底面上）
輸出 G-code 字串清單，可直接塞進 FreeCAD `Path.Op.Custom` 的 `Gcode` 屬性（Source = "Text"），
仍在 Job 內走後處理與 02/03 驗證。座標一律為刀尖 (tool tip)。

    from analytic_paths import Sphere, sphere_spiral, sphere_root_flat_contours, scallop_stepover
    sp = Sphere(cx=40, cy=40, cz=10, R=25, z_floor=10)
    lines, info = sphere_spiral(sp, tool_r=3, theta_start_deg=50, scallop=0.003)
    root = sphere_root_flat_contours(sp, tool_r=3, z_top=13, dz=0.2)

適用情境（FreeCAD 1.1 實測）：OCL Waterline 在球面外偏 0.04~0.35 mm，公差 < 0.05 mm 時改用這裡的解析刀路。
"""
import math
from dataclasses import dataclass


@dataclass
class Sphere:
    cx: float
    cy: float
    cz: float
    R: float
    z_floor: float     # 球冠所在的水平底面高度（半球時 = cz）

    def r_at(self, z):
        return math.sqrt(max(0.0, self.R ** 2 - (z - self.cz) ** 2))


def _fmt(g, x=None, y=None, z=None, f=None, i=None, j=None):
    s = g
    for k, v in (("X", x), ("Y", y), ("Z", z), ("I", i), ("J", j), ("F", f)):
        if v is not None:
            s += f" {k}{v:.4f}"
    return s


def scallop_stepover(scallop, tool_r, surface_r=None):
    """殘料高度 h 反推曲面上步距 s。凸面: h ≈ s²/8·(1/r + 1/R)；平面 surface_r=None"""
    k = 1 / tool_r + (1 / surface_r if surface_r else 0.0)
    return math.sqrt(8 * scallop / k)


def _feed(f, units):
    """feed_units="mm/s"：塞進 FreeCAD Path.Op.Custom 時用（Custom 文字的 F 被當 mm/s，後處理 ×60）"""
    if units not in ("mm/min", "mm/s"):
        raise ValueError("feed_units must be 'mm/min' or 'mm/s'")
    return f / 60.0 if units == "mm/s" else f


def sphere_root_flat_contours(sp, tool_r, z_top, dz=0.2, safe=None, feed=1200, plunge=300, climb=True,
                              feed_units="mm/min"):
    """平底刀於球根逐層等高相切：刀心半徑 = r_s(z) + tool_r。
    球刀做不出凸台根部直角（最後一層接觸點在 z_floor 上方），用這道清角。
    層間先在本層高度徑向外移，再下刀，避免平底面掃進球面。
    feed / plunge 以 mm/min 給；放進 FreeCAD Custom 工序時務必 feed_units="mm/s"。"""
    feed, plunge = _feed(feed, feed_units), _feed(plunge, feed_units)
    safe = safe if safe is not None else sp.cz + sp.R + 6
    n = max(1, int(round((z_top - sp.z_floor) / dz)))
    zs = [z_top - k * (z_top - sp.z_floor) / n for k in range(n + 1)]
    rc = [sp.r_at(z) + tool_r for z in zs]
    g = "G2" if climb else "G3"
    out = [f"(sphere root flat contours z {z_top}->{sp.z_floor}, dz {dz})",
           _fmt("G0", z=safe), _fmt("G0", x=sp.cx + rc[0] + 1.0, y=sp.cy),
           _fmt("G0", z=zs[0] + 1.0), _fmt("G1", z=zs[0], f=plunge),
           _fmt("G1", x=sp.cx + rc[0], y=sp.cy, f=feed)]
    for k, (z, r) in enumerate(zip(zs, rc)):
        if k > 0:
            out.append(_fmt("G1", x=sp.cx + r, y=sp.cy, f=feed))
            out.append(_fmt("G1", z=z, f=plunge))
        out.append(_fmt(g, x=sp.cx + r, y=sp.cy, i=-r, j=0.0, f=feed))
    out += [_fmt("G1", x=sp.cx + rc[-1] + 1.0, y=sp.cy, f=feed), _fmt("G0", z=safe)]
    return out


def sphere_spiral(sp, tool_r, theta_start_deg=90.0, scallop=0.003, chord=0.002, safe=None,
                  feed=900, plunge=300, final_rev=True, climb=True, feed_units="mm/min"):
    """球刀球心沿半徑 R + r 的球面螺旋下降（仰角 θ 每圈遞減 Δθ = s/R，等 3D 步距、零提刀）。
    theta_start_deg = 90 從頂點開始（整顆一條刀路）；結束於刀尖碰到 z_floor 的 θ。
    整顆球面精修建議改用 dome_spiral.py（含頂點降速與切向進/退刀）。
    feed / plunge 以 mm/min 給；放進 FreeCAD Custom 工序時務必 feed_units="mm/s"。
    回傳 (lines, info)"""
    feed, plunge = _feed(feed, feed_units), _feed(plunge, feed_units)
    safe = safe if safe is not None else sp.cz + sp.R + 6
    Rc = sp.R + tool_r
    s = scallop_stepover(scallop, tool_r, sp.R)
    dth = s / sp.R
    th0 = math.radians(min(theta_start_deg, 89.999))
    th1 = math.asin(max(-1.0, min(1.0, (sp.z_floor - sp.cz + tool_r) / Rc)))
    sign = -1.0 if climb else 1.0

    def pt(th, ph):
        rc = Rc * math.cos(th)
        return (sp.cx + rc * math.cos(ph), sp.cy + rc * math.sin(ph), sp.cz + Rc * math.sin(th) - tool_r)

    x, y, z = pt(th0, 0.0)
    out = [f"(sphere spiral theta {math.degrees(th0):.2f}->{math.degrees(th1):.3f} deg, "
           f"3D stepover {s:.4f}, scallop {scallop})",
           _fmt("G0", z=safe), _fmt("G0", x=x, y=y), _fmt("G0", z=z + 2.0), _fmt("G1", z=z, f=plunge)]
    ph, th, first = 0.0, th0, True
    while th > th1:
        rc = max(Rc * math.cos(th), 1e-3)
        dph = min(2 * math.acos(max(-1.0, 1 - chord / rc)), math.radians(10))
        ph += sign * dph
        th = max(th1, th0 - dth * abs(ph) / (2 * math.pi))
        x, y, z = pt(th, ph)
        out.append(_fmt("G1", x=x, y=y, z=z, f=feed if first else None))
        first = False
    if final_rev:      # 底層補一整圈，消除螺旋終點楔形殘料
        rc = Rc * math.cos(th1)
        dph = 2 * math.acos(max(-1.0, 1 - chord / rc))
        n = int(math.ceil(2 * math.pi / dph))
        for k in range(1, n + 1):
            x, y, z = pt(th1, ph + sign * 2 * math.pi * k / n)
            out.append(_fmt("G1", x=x, y=y, z=z))
    out.append(_fmt("G0", z=safe))
    info = dict(stepover_3d=round(s, 4), dtheta_deg=round(math.degrees(dth), 4),
                revs=round((th0 - th1) / dth, 1), lines=len(out))
    return out, info


def sphere_center_deviation(moves, sp, tool_r, op_prefix):
    """診斷：球刀刀位的球心到球心距離 - (R + r)。> 0 = 少切, < 0 = 過切。
    回傳 [(z, azimuth_deg, dev)]，可依 Z / 方位分組找出系統性偏差（例如 OCL Waterline）"""
    out = []
    for m in moves:
        if m["op"].startswith(op_prefix) and m["g"] == 1:
            x, y, z = m["p1"]
            r = math.hypot(x - sp.cx, y - sp.cy)
            d = math.sqrt(r * r + (z + tool_r - sp.cz) ** 2) - (sp.R + tool_r)
            out.append((z, math.degrees(math.atan2(y - sp.cy, x - sp.cx)), d))
    return out

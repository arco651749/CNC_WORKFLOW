"""
dome_spiral.py — 凸球面（半球 / 球冠）整顆一條螺旋的球刀精修刀路（純 Python，不需 FreeCAD）

    from analytic_paths import Sphere
    from dome_spiral import dome_spiral
    lines, info = dome_spiral(Sphere(40, 40, 10, 25, 10), tool_r=3.0, scallop=0.005,
                              feed=900, plunge=300, feed_units="mm/min")

在 FreeCAD 裡使用：
  - 無頭腳本：fc_dome_spiral.add_dome_spiral_op(job, tc, face=...)，建立一道 Path.Op.Custom
  - GUI：TOOLS/macros/DomeSpiral.FCMacro（選取球面後執行）

刀路內容（依序）：
  1. 快移到安全高 → 刀路起點上方，G1 慢速下到「切向進刀弧」起點（離曲面 lead_radius，在空中）
  2. 切向進刀：在 (切線 t, 曲面法向 n) 平面上走 1/4 圓弧，與螺旋起點相切著陸，不垂直插入頂點
  3. 球面螺旋：球心沿半徑 R + r 的球面，仰角 θ 每圈遞減 Δθ = s/R（等 3D 步距、零提刀），
     由頂點往下（順著坡往下切），結束於刀尖碰到 z_floor 的 θ；底層再補一整圈消除螺旋終點楔形殘料
  4. 切向退刀：同樣的 1/4 圓弧離開曲面，再快移回安全高

頂點附近的進給排程（apex slowdown）：
  球刀刀軸與接觸點法向的夾角 β = 90° − θ，接觸點的有效切削半徑 r_eff = r·sin β。
  越接近頂點 r_eff → 0，有效切速 vc_eff = vc·sin β → 0（刀尖幾乎只是在磨擦）。
  主軸轉速固定時，以 F(β) = F · clamp(sin β / sin β_ref, min_feed_ratio, 1) 降低進給，
  讓刀尖每單位切速的負載不超過 β_ref 處的水準；F 以 feed_step 為級距量化，只在級距改變時輸出 F 字。
  （β_ref、min_feed_ratio 是經驗參數，依材料與刀具調整；apex_slowdown=False 則全程等進給。）

feed_units：
  "mm/min"  直接寫 .nc 時使用
  "mm/s"    塞進 FreeCAD Path.Op.Custom 時「必須」使用：FreeCAD 把 Custom 文字裡的 F 當 mm/s，
            後處理會 ×60（寫 F900 會變成 F54000）。fc_dome_spiral 會自動用這個。
"""
import math

from analytic_paths import Sphere, scallop_stepover   # noqa: F401  (Sphere 供呼叫端 import)

__all__ = ["Sphere", "dome_spiral", "apex_feed_ratio"]


def apex_feed_ratio(theta, beta_ref_deg=20.0, min_feed_ratio=0.5):
    """仰角 θ（rad）處的進給倍率：clamp(sin β / sin β_ref, min, 1)，β = 90° − θ"""
    sb = math.cos(theta)                                  # sin(90° − θ)
    return max(min_feed_ratio, min(1.0, sb / math.sin(math.radians(beta_ref_deg))))


def _unit(v):
    n = math.sqrt(sum(c * c for c in v))
    return tuple(c / n for c in v)


def _arc_points(p0, n, t, L, a_from, a_to, chord):
    """(t, n) 平面上半徑 L 的圓弧：P(α) = p0 + L·n·(1 − cos α) + L·t·sin α，α 由 a_from 走到 a_to"""
    da = 2 * math.acos(max(-1.0, 1 - chord / L)) if L > chord else math.radians(10)
    k = max(2, int(math.ceil(abs(a_to - a_from) / da)))
    pts = []
    for i in range(1, k + 1):
        a = a_from + (a_to - a_from) * i / k
        c, s = 1 - math.cos(a), math.sin(a)
        pts.append(tuple(p0[j] + L * n[j] * c + L * t[j] * s for j in range(3)))
    return pts


def dome_spiral(sp, tool_r, scallop=0.003, *, theta_start_deg=90.0, theta_end_deg=None,
                chord=0.002, feed=900.0, plunge=300.0,
                apex_slowdown=True, beta_ref_deg=20.0, min_feed_ratio=0.5, feed_step=0.05,
                lead_radius=None, lead_angle_deg=90.0, lead_out=True,
                safe_z=None, approach_clear=1.0, climb=True, final_rev=True,
                feed_units="mm/min", decimals=4):
    """回傳 (lines, info)。

    sp               analytic_paths.Sphere(cx, cy, cz, R, z_floor)；z_floor = 球面下緣所在的水平面
    tool_r           球刀半徑
    scallop          目標殘料高 (mm)，決定 3D 步距 s = √(8h / (1/r + 1/R))
    theta_start_deg  起始仰角（90 = 從頂點開始，整顆一條刀路；只做下半段時給較小值）
    theta_end_deg    結束仰角；None = 刀尖碰到 z_floor 的 θ
    chord            弦高 (mm)，決定每圈的分段數
    lead_radius      切向進/退刀弧半徑；None = max(tool_r, 2.0)。進刀弧起點離曲面這麼遠（要大於前工序留量）
    """
    if feed_units not in ("mm/min", "mm/s"):
        raise ValueError("feed_units must be 'mm/min' or 'mm/s'")
    fdiv = 60.0 if feed_units == "mm/s" else 1.0
    safe_z = safe_z if safe_z is not None else sp.cz + sp.R + 6
    L = lead_radius if lead_radius is not None else max(tool_r, 2.0)
    Rc = sp.R + tool_r
    C = (sp.cx, sp.cy, sp.cz)
    s = scallop_stepover(scallop, tool_r, sp.R)
    dth = s / sp.R
    th0 = math.radians(min(theta_start_deg, 89.999))
    th_floor = math.asin(max(-1.0, min(1.0, (sp.z_floor - sp.cz + tool_r) / Rc)))
    th1 = max(th_floor, math.radians(theta_end_deg)) if theta_end_deg is not None else th_floor
    if th1 >= th0:
        raise ValueError(f"theta_end {math.degrees(th1):.3f} >= theta_start {math.degrees(th0):.3f}")
    sign = -1.0 if climb else 1.0
    fmt = f"{{:.{decimals}f}}"

    def pt(th, ph):               # 刀尖座標（球心 − (0,0,r)）
        rc = Rc * math.cos(th)
        return (sp.cx + rc * math.cos(ph), sp.cy + rc * math.sin(ph), sp.cz + Rc * math.sin(th) - tool_r)

    def theta_at(u):              # u = 已轉過的角度 (rad, ≥ 0)
        return max(th1, th0 - dth * u / (2 * math.pi))

    def normal(p):                # 刀心偏置球面的外法向
        return _unit((p[0] - C[0], p[1] - C[1], p[2] + tool_r - C[2]))

    def ratio(th):
        if not apex_slowdown:
            return 1.0
        r = apex_feed_ratio(th, beta_ref_deg, min_feed_ratio)
        return max(min_feed_ratio, math.ceil(r / feed_step - 1e-9) * feed_step) if feed_step else r

    out = []
    cur_f = [None]
    length = [0.0]
    minutes = [0.0]
    last = [None]

    def g(code, p=None, f=None, z_only=None):
        words = [code]
        if z_only is not None:
            words.append("Z" + fmt.format(z_only))
        elif p is not None:
            words += ["X" + fmt.format(p[0]), "Y" + fmt.format(p[1]), "Z" + fmt.format(p[2])]
        if f is not None and code != "G0" and f != cur_f[0]:
            words.append("F" + fmt.format(f / fdiv))
            cur_f[0] = f
        out.append(" ".join(words))

    def cut(p, f):                # G1 並累計長度 / 工時（以 mm/min 計）
        L_ = math.dist(last[0], p)
        length[0] += L_
        minutes[0] += L_ / f
        g("G1", p, f)
        last[0] = p

    feed_profile = []

    # ---- 起點、切線、法向
    p_start = pt(th0, 0.0)
    # 切線取「螺旋實際第一段」的方向，讓進刀弧與第一段 G1 真正相切
    du0 = min(2 * math.acos(max(-1.0, 1 - chord / max(Rc * math.cos(th0), 1e-3))), math.radians(10))
    p_next = pt(theta_at(du0), sign * du0)
    n0 = normal(p_start)
    t0 = _unit(tuple(b - a for a, b in zip(p_start, p_next)))
    d = sum(a * b for a, b in zip(t0, n0))
    t0 = _unit(tuple(a - d * b for a, b in zip(t0, n0)))        # 投影到切平面

    # 註解內不可再有括號：grblHAL 遇到巢狀／不成對括號回 error:93，之後每一行都拒收（twin/grblhal_runner 實測）
    out.append(f"(dome spiral R{sp.R:g} @ [{sp.cx:g},{sp.cy:g},{sp.cz:g}] z_floor {sp.z_floor:g}, ball r{tool_r:g}, "
               f"theta {math.degrees(th0):.2f}->{math.degrees(th1):.3f} deg, 3D stepover {s:.4f}, scallop {scallop})")
    if apex_slowdown:
        out.append(f"(apex feed: F*clamp[sin[beta]/sin[{beta_ref_deg:g}], {min_feed_ratio:g}, 1], step {feed_step:g}; "
                   f"lead R{L:g}; F units {feed_units})")

    # ---- 進刀：切向 1/4 圓弧（α: lead_angle → 0）
    # 弧在起點「後方」（−t 側），α 由 lead_angle 走到 0，抵達起點時速度方向 = +t（相切）
    a_lead = math.radians(lead_angle_deg)
    c, s_ = 1 - math.cos(a_lead), math.sin(a_lead)
    p_lead0 = tuple(p_start[j] + L * n0[j] * c - L * t0[j] * s_ for j in range(3))
    lead_in = _arc_points(p_start, n0, tuple(-x for x in t0), L, a_lead, 0.0, chord)
    g("G0", z_only=safe_z)
    g("G0", (p_lead0[0], p_lead0[1], safe_z))
    g("G0", z_only=p_lead0[2] + approach_clear)
    last[0] = (p_lead0[0], p_lead0[1], p_lead0[2] + approach_clear)
    cut(p_lead0, plunge)
    f_lead = feed * ratio(th0)
    for p in lead_in:
        cut(p, f_lead)

    # ---- 螺旋
    u, th = 0.0, th0
    while th > th1:
        rc = max(Rc * math.cos(th), 1e-3)
        du = min(2 * math.acos(max(-1.0, 1 - chord / rc)), math.radians(10))
        u += du
        th = theta_at(u)
        f = feed * ratio(th)
        if not feed_profile or feed_profile[-1][1] != round(f, 1):
            feed_profile.append((round(math.degrees(th), 2), round(f, 1)))
        cut(pt(th, sign * u), f)
    ph_end = sign * u
    if final_rev:
        rc = Rc * math.cos(th1)
        du = 2 * math.acos(max(-1.0, 1 - chord / rc))
        k = int(math.ceil(2 * math.pi / du))
        f = feed * ratio(th1)
        for i in range(1, k + 1):
            cut(pt(th1, ph_end + sign * 2 * math.pi * i / k), f)
        ph_end += sign * 2 * math.pi

    # ---- 退刀：切向 1/4 圓弧（α: 0 → lead_angle），切線取水平分量，刀尖不低於 z_floor
    if lead_out:
        p_end = last[0]
        n1 = normal(p_end)
        t1 = (-math.sin(ph_end) * sign, math.cos(ph_end) * sign, 0.0)
        for p in _arc_points(p_end, n1, t1, L, 0.0, a_lead, chord):
            cut(p, f)
    g("G0", z_only=safe_z)

    info = dict(stepover_3d=round(s, 4), dtheta_deg=round(math.degrees(dth), 4),
                theta_start=round(math.degrees(th0), 3), theta_end=round(math.degrees(th1), 3),
                revs=round((th0 - th1) / dth, 1), lines=len(out), g1_length=round(length[0], 1),
                est_min=round(minutes[0], 2), est_min_const_feed=round(length[0] / feed, 2),
                lead_radius=L, feed_profile=feed_profile, feed_units=feed_units)
    return out, info


if __name__ == "__main__":       # CLI：python dome_spiral.py cx cy cz R z_floor tool_r [scallop] > out.nc
    import sys
    a = [float(x) for x in sys.argv[1:]]
    if len(a) < 6:
        sys.exit("usage: python dome_spiral.py cx cy cz R z_floor tool_r [scallop] > dome.nc")
    lines, info = dome_spiral(Sphere(*a[:5]), a[5], a[6] if len(a) > 6 else 0.003)
    print("(Begin operation: DomeSpiral)")
    print("\n".join(lines))
    print(info, file=sys.stderr)

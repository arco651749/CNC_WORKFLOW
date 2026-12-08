"""
surface_spiral.py — 任意曲面（含自由曲面）的 3D 等步距螺旋球刀精修（numpy，不需 FreeCAD）

和 FreeCAD 內建 3D Surface「Spiral」相同的骨架（螺旋 + 投影），但把 dome_spiral 的優點搬過來：
  1. 3D 等步距：螺旋不是 XY 等距，而是沿刀心曲面（CL surface）的「弧長」等距，陡坡自動排密
  2. 走到底：沿每條射線找刀尖碰到 z_floor 的位置（或碰到邊界）為止，不會在邊界提早停
  3. 最後等高繞一圈：每個方向的終點都在 z_floor，所以最後一圈就是底緣等高圈
  4. 切向進刀 / 退刀：1/4 圓弧著陸與離開（弧上每點都再投影一次，保證不入料）
  5. 頂點降速：β = atan|∇CL|（刀軸與接觸點法向夾角），F·clamp(sin β / sin β_ref, min, 1)

演算法
  CLField   設計曲面的高度場 H（例如 target_heightmap 從實體算出，0.1 mm），
            球刀刀尖高度 tip(x, y) = max_{|q−p| ≤ r} [ H(q) − (r − √(r² − |q−p|²)) ]，
            即 drop-cutter 的高度場版本，對所有查詢點向量化。
  規劃      從中心 c 射出 n_rays 條射線，沿每條射線取 tip 剖面，算出 CL 弧長 L(ρ) 與終點 L_end(φ)。
            圈數 n = ceil(max L_end / s)；螺旋參數 ψ ∈ [0, 2πn]，u = ψ / 2πn，
            每個方向的位置取 L = u·L_end(φ)（所以所有方向同時抵達底緣；短的方向步距較密，3D 步距 ≤ s）。
            每個刀位最後再用 tip() 精確投影一次。
  步距      s = √(8 h r)（平面公式）。凸面上比實際需要的密（保守），凹面會略大於目標殘料 → Stage 3 確認。

精度：取決於 H 的解析度與三角化弦高（deflection）。tip() 取格點最大值，半球實測見 selftest / claude_case02。
限制：中心要選在「從中心往外看都是同一個凸起」的位置（射線從中心出發）；多個分離的凸起請分開做。
"""
import math

import numpy as np

from dome_spiral import _arc_points, _unit, apex_feed_ratio

__all__ = ["CLField", "surface_spiral"]


class CLField:
    """球刀刀尖高度場。H[j, i] 對應 (x0 + (i+.5)res, y0 + (j+.5)res)；H 外面視為 outside_z（沒有材料）。

    GX, GY（可選）：每格所屬三角面的斜率。給了就用「格內平面片」計算接觸點（球刀落在該格平面上、
    接觸點限制在格內），陡壁處比只取格點高度準確很多（只取格點時，近垂直壁會低估刀尖 → 過切）。"""

    def __init__(self, H, x0, y0, res, tool_r, outside_z=-1e6, GX=None, GY=None):
        self.H = np.ascontiguousarray(H, float)
        self.Hf = self.H.ravel()
        self.GXf = None if GX is None else np.ascontiguousarray(GX, float).ravel()
        self.GYf = None if GY is None else np.ascontiguousarray(GY, float).ravel()
        # 平面片外插的上限：該格 3×3 鄰域的最高點（避免近垂直面片外插出尖峰，讓剖面弧長暴增、螺旋跳圈）
        Hp = np.pad(self.H, 1, mode="edge")
        Hm = self.H.copy()
        for a in range(3):
            for b in range(3):
                np.maximum(Hm, Hp[a:a + self.H.shape[0], b:b + self.H.shape[1]], out=Hm)
        self.Hmf = Hm.ravel()
        self.ny, self.nx = self.H.shape
        self.x0, self.y0, self.res, self.r = float(x0), float(y0), float(res), float(tool_r)
        self.outside_z = outside_z
        K = int(math.ceil(tool_r / res)) + 1
        offs = []
        for dj in range(-K, K + 2):
            for di in range(-K, K + 2):
                ex = max(0, abs(di - 0.5) - 0.5) * res      # 查詢點在格內任意位置時，到該格中心的最短距離
                ey = max(0, abs(dj - 0.5) - 0.5) * res
                if ex * ex + ey * ey <= tool_r * tool_r:
                    offs.append((di, dj))
        self.offs = offs
        self.queries = 0
        # 剪枝：offset 依「格子到查詢點的最短距離」由近到遠分組；Hr = 每格周圍 (r + 1 格) 方形範圍內的最高點。
        # 某一組最短距離 d 的格子，候選值不可能超過 Hr − bowl(d)；目前最佳值已達此上限的查詢點就不再往外算。
        dmin = []
        for di, dj in offs:
            ex = max(0, abs(di - 0.5) - 0.5) * res; ey = max(0, abs(dj - 0.5) - 0.5) * res
            dmin.append(math.hypot(ex, ey))
        order = np.argsort(dmin, kind="stable")
        self.offs = [offs[k] for k in order]
        dmin = np.array(dmin)[order]
        self.groups = []                                   # (起, 迄, 該組最短距離)
        step = max(res, 0.25)
        a = 0
        while a < len(self.offs):
            b = a
            while b < len(self.offs) and dmin[b] < dmin[a] + step:
                b += 1
            self.groups.append((a, b, float(dmin[a])))
            a = b
        Hr = self.H.copy()
        for axis in (0, 1):
            src = Hr.copy()
            for sft in range(1, K + 2):
                np.maximum(Hr, np.roll(src, sft, axis=axis), out=Hr)
                np.maximum(Hr, np.roll(src, -sft, axis=axis), out=Hr)
        self.Hrf32 = Hr.ravel().astype(np.float32)
        self.Hf32 = self.Hf.astype(np.float32)
        if self.GXf is not None:
            self.GXf32 = self.GXf.astype(np.float32); self.GYf32 = self.GYf.astype(np.float32)
            self.Hmf32 = self.Hmf.astype(np.float32)

    def tip(self, x, y, chunk=65536):
        x = np.asarray(x, float); y = np.asarray(y, float)
        shp = np.broadcast(x, y).shape
        x = np.broadcast_to(x, shp).ravel(); y = np.broadcast_to(y, shp).ravel()
        out = np.empty(x.size)
        for a in range(0, x.size, chunk):
            out[a:a + chunk] = self._tip(x[a:a + chunk], y[a:a + chunk])
        self.queries += x.size
        return out.reshape(shp)

    def _tip(self, x, y):
        f32 = np.float32
        r, res = f32(self.r), self.res
        r2 = r * r
        nx, ny = self.nx, self.ny
        fi = (x - self.x0) / res - 0.5
        fj = (y - self.y0) / res - 0.5
        i0 = np.floor(fi).astype(np.int64); j0 = np.floor(fj).astype(np.int64)
        frx = ((fi - i0) * res).astype(f32); fry = ((fj - j0) * res).astype(f32)
        n = x.size
        best = np.full(n, -np.inf, f32)
        kc = np.clip(j0, 0, ny - 1) * nx + np.clip(i0, 0, nx - 1)
        hr = self.Hrf32[kc]                                  # 查詢點周圍最高點（上限用）
        plane = self.GXf is not None
        half = f32(res / 2)
        H, Hm = self.Hf32, (self.Hmf32 if plane else None)
        idx = np.arange(n)                                   # 仍在計算中的查詢點
        I0, J0, FX, FY, HR = i0, j0, frx, fry, hr
        for ga, gb, gd in self.groups:
            if gd > 0:
                bound = HR - (r - np.sqrt(max(float(r2) - gd * gd, 0.0)))
                alive = best[idx] < bound
                if not alive.any():
                    break
                if alive.mean() < 0.7:                        # 壓縮掉已完成的查詢點
                    idx = idx[alive]; I0 = I0[alive]; J0 = J0[alive]; FX = FX[alive]; FY = FY[alive]; HR = HR[alive]
            bsub = best[idx]
            for di, dj in self.offs[ga:gb]:
                ii = I0 + di; jj = J0 + dj
                bad = (ii < 0) | (ii >= nx) | (jj < 0) | (jj >= ny)
                k = np.where(bad, 0, jj * nx + ii)
                dx = f32(di * res) - FX; dy = f32(dj * res) - FY
                d2 = dx * dx + dy * dy
                h = H[k] - (r - np.sqrt(np.maximum(r2 - d2, f32(0))))
                h[(d2 > r2) | bad] = -np.inf
                if plane:
                    gx = self.GXf32[k]; gy = self.GYf32[k]
                    kk = r / np.sqrt(f32(1) + gx * gx + gy * gy)
                    ox = np.minimum(np.maximum(gx * kk - dx, -half), half)
                    oy = np.minimum(np.maximum(gy * kk - dy, -half), half)
                    qx = dx + ox; qy = dy + oy
                    q2 = qx * qx + qy * qy
                    zp = np.minimum(H[k] + gx * ox + gy * oy, Hm[k])
                    hp = zp - (r - np.sqrt(np.maximum(r2 - q2, f32(0))))
                    hp[(q2 > r2) | bad] = -np.inf
                    np.maximum(h, hp, out=h)
                np.maximum(bsub, h, out=bsub)
            best[idx] = bsub
        best = best.astype(float)
        best[~np.isfinite(best)] = self.outside_z
        return best

    def normal(self, x, y, eps=None):
        """刀心曲面法向（= 接觸點的曲面法向）"""
        e = eps or max(self.res, 0.05)
        zx = (self.tip(x + e, y) - self.tip(x - e, y)) / (2 * e)
        zy = (self.tip(x, y + e) - self.tip(x, y - e)) / (2 * e)
        return _unit((-float(zx), -float(zy), 1.0))


def _inside_any(polys, x, y):
    """點 (x, y) 是否落在任一多邊形內（even-odd）"""
    for P in polys:
        xa, ya = P[:, 0], P[:, 1]
        xb, yb = np.roll(xa, -1), np.roll(ya, -1)
        with np.errstate(divide="ignore", invalid="ignore"):
            cross = ((ya > y) != (yb > y)) & (x < (xb - xa) * (y - ya) / (yb - ya) + xa)
        if np.count_nonzero(cross) % 2 == 1:
            return True
    return False


def _ray_boundary(polys, cx, cy, phis, gap=0.05):
    """polys: [[(x, y), ...], ...] 封閉多邊形（例如各選取面外框在 XY 的投影）。
    回傳每條射線「離開所有多邊形的聯集」的距離：多選相鄰面時（例如凸台平頂 + 圓角），射線穿過面與面的共用邊不算出界
    （以前取最近的外框 → 停在內側那個面的邊上，外側的面只切到一部分，而且不報錯）。
    小於 gap（mm）的縫隙（相鄰面離散化的誤差）不算出界。"""
    if not polys:
        return np.full(len(phis), np.inf)
    Ps = [np.asarray(p, float) for p in polys]
    dx, dy = np.cos(phis)[:, None], np.sin(phis)[:, None]
    cand = []
    for P in Ps:
        A, B = P, np.roll(P, -1, axis=0)
        ex, ey = (B[:, 0] - A[:, 0])[None, :], (B[:, 1] - A[:, 1])[None, :]
        ax, ay = (A[:, 0] - cx)[None, :], (A[:, 1] - cy)[None, :]
        den = dx * ey - dy * ex
        with np.errstate(divide="ignore", invalid="ignore"):
            t = (ax * ey - ay * ex) / den           # 射線參數
            u = (ax * dy - ay * dx) / den           # 邊參數
        hit = (np.abs(den) > 1e-12) & (t > 1e-9) & (u >= 0) & (u <= 1)
        cand.append(np.where(hit, t, np.inf))
    T = np.concatenate(cand, axis=1)
    out = np.full(len(phis), np.inf)
    for i, phi in enumerate(phis):
        c, s = math.cos(phi), math.sin(phi)
        for t in np.sort(T[i][np.isfinite(T[i])]):
            if not _inside_any(Ps, cx + c * (t + gap), cy + s * (t + gap)):
                out[i] = t
                break
    return out


def surface_spiral(field, center, scallop=0.005, *, z_floor=None, boundary=None, boundary_extend=None,
                   rho_max=None, n_rays=180, drho=0.2, seg_max=0.4, chord=0.003,
                   feed=900.0, plunge=300.0, apex_slowdown=True, beta_ref_deg=20.0, min_feed_ratio=0.5,
                   feed_step=0.05, lead_radius=None, lead_angle_deg=90.0, lead_out=True,
                   safe_z=None, approach_clear=1.0, climb=True, final_rev=True,
                   feed_units="mm/min", decimals=4, floor_tol=1e-3):
    """回傳 (lines, info)。

    field      CLField（設計曲面高度場 + 球刀半徑）
    center     (cx, cy) 螺旋中心，通常是凸起的最高點
    scallop    目標殘料高 (mm)
    z_floor    刀尖降到這個高度就停（凸台根部的底面）；None = 只看 boundary
    boundary   曲面在 XY 的外框多邊形 list；射線到外框 + boundary_extend（預設 = 刀具半徑）就停
    rho_max    射線最長距離（預設 = 高度場範圍）
    """
    if feed_units not in ("mm/min", "mm/s"):
        raise ValueError("feed_units must be 'mm/min' or 'mm/s'")
    r = field.r
    fdiv = 60.0 if feed_units == "mm/s" else 1.0
    L_lead = lead_radius if lead_radius is not None else max(r, 2.0)
    cx, cy = map(float, center)
    s = math.sqrt(8 * scallop * r)
    sign = -1.0 if climb else 1.0
    if rho_max is None:
        xe = (field.x0, field.x0 + field.nx * field.res); ye = (field.y0, field.y0 + field.ny * field.res)
        rho_max = max(math.hypot(x - cx, y - cy) for x in xe for y in ye)
    bext = r if boundary_extend is None else boundary_extend
    if z_floor is None and not boundary:
        raise ValueError("give z_floor and/or boundary")

    # ---- 1. 射線剖面：tip(ρ)，直到刀尖碰到 z_floor 或出界
    phis = 2 * math.pi * np.arange(n_rays) / n_rays
    rho_b = np.minimum(_ray_boundary(boundary, cx, cy, phis) + bext, rho_max)
    nr = int(math.ceil(rho_max / drho)) + 1
    rhos = np.arange(nr) * drho
    Z = np.full((n_rays, nr), np.nan)
    end = np.full(n_rays, np.nan)
    active = np.ones(n_rays, bool)
    block = 128
    for a in range(0, nr, block):
        idx = np.nonzero(active)[0]
        if not idx.size:
            break
        rr = rhos[a:a + block]
        X = cx + rr[None, :] * np.cos(phis[idx])[:, None]
        Y = cy + rr[None, :] * np.sin(phis[idx])[:, None]
        z = field.tip(X, Y)
        Z[idx, a:a + block] = z
        for m, k in enumerate(idx):
            stop = rr >= rho_b[k]
            if z_floor is not None:
                stop |= z[m] <= z_floor + floor_tol
            if stop.any():
                end[k] = rr[np.argmax(stop)]
                active[k] = False
    end[np.isnan(end)] = np.minimum(rho_b[np.isnan(end)], rhos[-1])
    # 精修終點（碰底面的那一點）：每輪在 [lo, hi] 一次取 21 點（比逐次二分少很多次呼叫），兩輪 → drho/400
    if z_floor is not None:
        lo = np.maximum(end - drho, 0.0); hi = end.copy()
        tt = np.linspace(0.0, 1.0, 21)
        for _ in range(2):
            R_ = lo[:, None] + (hi - lo)[:, None] * tt[None, :]
            zm = field.tip(cx + R_ * np.cos(phis)[:, None], cy + R_ * np.sin(phis)[:, None])
            below = (zm <= z_floor + floor_tol) | (R_ >= rho_b[:, None])
            below[:, -1] = True
            first = np.argmax(below, axis=1)
            rows = np.arange(n_rays)
            hi = R_[rows, first]; lo = R_[rows, np.maximum(first - 1, 0)]
        end = np.minimum(hi, rho_b)
    # 每條射線的 CL 弧長 L(ρ)
    prof_rho, prof_L, L_end, prof_slope = [], [], np.zeros(n_rays), []
    z_end = field.tip(cx + end * np.cos(phis), cy + end * np.sin(phis))     # 一次算完所有射線終點
    miss = np.isnan(Z) & (rhos[None, :] < end[:, None])                      # 剖面中漏算的點，一次補齊
    if miss.any():
        kk, mm = np.nonzero(miss)
        Z[kk, mm] = field.tip(cx + rhos[mm] * np.cos(phis[kk]), cy + rhos[mm] * np.sin(phis[kk]))
    for k in range(n_rays):
        m = int(np.searchsorted(rhos, end[k]))
        rr = np.append(rhos[:m], end[k])
        zz = np.append(Z[k, :m], z_end[k])
        Lc = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(rr), np.diff(zz)))])
        prof_rho.append(rr); prof_L.append(Lc); L_end[k] = Lc[-1]
        prof_slope.append(np.abs(np.gradient(zz, rr)) if rr.size > 1 else np.zeros(1))
    n_loops = max(1, int(math.ceil(L_end.max() / s)))

    # ---- 2. 螺旋參數 → (x, y)，每圈依該圈最大半徑決定角度步長
    def rho_at(u, phi):
        """u ∈ [0,1]（同一 u 可為陣列），phi 陣列 → ρ（相鄰兩射線內插）"""
        f = (np.mod(phi, 2 * math.pi) / (2 * math.pi)) * n_rays
        ka = np.floor(f).astype(int) % n_rays; kb = (ka + 1) % n_rays; w = f - np.floor(f)
        out = np.zeros(phi.size); slope = np.zeros(phi.size)
        for k in np.unique(np.concatenate([ka, kb])):
            for sel_k, wt in ((ka == k, 1 - w), (kb == k, w)):
                if not sel_k.any():
                    continue
                uu = u[sel_k] if np.ndim(u) else np.full(sel_k.sum(), u)
                rk = np.interp(uu * L_end[k], prof_L[k], prof_rho[k])
                out[sel_k] += rk * wt[sel_k]
                slope[sel_k] += np.interp(rk, prof_rho[k], prof_slope[k]) * wt[sel_k]
        return out, slope

    psi_all = []
    Psi = 2 * math.pi * n_loops
    for k in range(n_loops + (1 if final_rev else 0)):
        u1 = min(1.0, (k + 1) / n_loops)
        rmax = max(float(np.interp(u1 * L_end[q], prof_L[q], prof_rho[q])) for q in range(0, n_rays, max(1, n_rays // 36)))
        rmax = max(rmax, 1e-3)
        dpsi = min(math.radians(10), seg_max / rmax, 2 * math.acos(max(-1.0, 1 - chord / rmax)))
        m = int(math.ceil(2 * math.pi / dpsi))
        psi_all.append(2 * math.pi * k + 2 * math.pi * np.arange(1 if k else 0, m + 1) / m)
    psi = np.concatenate(psi_all)
    u = np.minimum(psi / Psi, 1.0)
    phi = sign * psi
    rho, slope = rho_at(u, phi)
    if z_floor is not None and final_rev:
        # 最後一圈：每點直接解「刀尖 = z_floor」的半徑（射線間線性內插在底緣附近會讓刀尖浮起幾 μm~十幾 μm）
        fm = psi >= Psi - 1e-9
        lo = np.maximum(rho[fm] - 4 * drho, 0.0); hi = rho[fm] + 4 * drho
        tt = np.linspace(0.0, 1.0, 21)
        cph, sph = np.cos(phi[fm])[:, None], np.sin(phi[fm])[:, None]
        for _ in range(3):
            R_ = lo[:, None] + (hi - lo)[:, None] * tt[None, :]
            zm = field.tip(cx + R_ * cph, cy + R_ * sph)
            below = zm <= z_floor + floor_tol
            below[:, -1] = True
            first = np.argmax(below, axis=1)
            rows = np.arange(R_.shape[0])
            hi = R_[rows, first]; lo = R_[rows, np.maximum(first - 1, 0)]
        rho[fm] = hi
    X = cx + rho * np.cos(phi); Y = cy + rho * np.sin(phi)
    # 安全網：相鄰兩點 XY 距離 > seg_max 時插點（射線間內插跳很遠時，例如跨過鞍部，直線段會切穿中間的地形）
    dxy = np.hypot(np.diff(X), np.diff(Y))
    nins = np.maximum(0, np.ceil(dxy / seg_max).astype(int) - 1)
    if nins.any():
        reps = np.append(nins + 1, 1)
        idx = np.repeat(np.arange(len(X)), reps)
        frac = np.concatenate([np.arange(k) / k for k in reps[:-1]] + [np.zeros(1)])
        nxt = np.minimum(idx + 1, len(X) - 1)
        X = X[idx] + (X[nxt] - X[idx]) * frac; Y = Y[idx] + (Y[nxt] - Y[idx]) * frac
        slope = slope[idx] + (slope[nxt] - slope[idx]) * frac
        psi = psi[idx] + (psi[nxt] - psi[idx]) * frac
    Zt = field.tip(X, Y)
    # 刀尖低於 z_floor 的點拉回 z_floor：選取面下緣接著垂直壁時（例如凸台圓角下面是側壁），刀尖對 ρ 在相切處不連續，
    # 最後一圈 / 內插點可能落到壁外，tip 直接掉到底面（test01 實測一點掉到 Z6）。拉高刀尖只會少切、不會過切
    n_floor = 0
    if z_floor is not None:
        low = Zt < z_floor - 0.05
        n_floor = int(low.sum())
        Zt = np.where(low, z_floor, Zt)

    # ---- 3. 進給排程（坡度 → β）
    def ratio_of(sl):
        if not apex_slowdown:
            return np.ones_like(sl)
        th = np.arctan(sl)                       # β
        rt = np.clip(np.sin(th) / math.sin(math.radians(beta_ref_deg)), min_feed_ratio, 1.0)
        if feed_step:
            rt = np.maximum(min_feed_ratio, np.ceil(rt / feed_step - 1e-9) * feed_step)
        return rt
    F = feed * ratio_of(slope)

    # ---- 4. 輸出
    fmt = f"{{:.{decimals}f}}"
    out, cur_f, acc = [], [None], dict(L=0.0, t=0.0, last=None)

    def g(code, p=None, f=None, z_only=None):
        words = [code]
        if z_only is not None:
            words.append("Z" + fmt.format(z_only))
        elif p is not None:
            words += ["X" + fmt.format(p[0]), "Y" + fmt.format(p[1]), "Z" + fmt.format(p[2])]
        if f is not None and code != "G0" and f != cur_f[0]:
            words.append("F" + fmt.format(f / fdiv)); cur_f[0] = f
        out.append(" ".join(words))

    def cut(p, f):
        d = math.dist(acc["last"], p); acc["L"] += d; acc["t"] += d / f
        g("G1", p, f); acc["last"] = p

    def safe_arc(pts):          # 弧上每點不低於曲面（再投影一次）
        P = np.array(pts)
        zt = field.tip(P[:, 0], P[:, 1])
        P[:, 2] = np.maximum(P[:, 2], zt)
        return [tuple(p) for p in P]

    p0 = (float(X[0]), float(Y[0]), float(Zt[0]))
    k1 = next((i for i in range(1, len(X)) if math.dist(p0, (X[i], Y[i], Zt[i])) > 1e-4), 1)
    t0 = _unit((X[k1] - p0[0], Y[k1] - p0[1], Zt[k1] - p0[2]))
    n0 = field.normal(p0[0], p0[1])
    d = sum(a * b for a, b in zip(t0, n0)); t0 = _unit(tuple(a - d * b for a, b in zip(t0, n0)))
    a_lead = math.radians(lead_angle_deg)
    cA, sA = 1 - math.cos(a_lead), math.sin(a_lead)
    p_lead0 = tuple(p0[j] + L_lead * n0[j] * cA - L_lead * t0[j] * sA for j in range(3))
    p_lead0 = safe_arc([p_lead0])[0]
    lead_in = safe_arc(_arc_points(p0, n0, tuple(-x for x in t0), L_lead, a_lead, 0.0, chord))
    safe_z = safe_z if safe_z is not None else float(np.nanmax(Zt)) + 6.0
    out.append(f"(surface spiral c[{cx:.3f},{cy:.3f}] ball r{r:g} scallop {scallop} -> 3D stepover {s:.4f}, "
               f"{n_loops} loops, z_floor {z_floor}, rays {n_rays})")
    if apex_slowdown:
        out.append(f"(apex feed: F*clamp[sin[beta]/sin[{beta_ref_deg:g}], {min_feed_ratio:g}, 1]; lead R{L_lead:g}; "
                   f"F units {feed_units}; final rev {final_rev})")
    g("G0", z_only=safe_z)
    g("G0", (p_lead0[0], p_lead0[1], safe_z))
    g("G0", z_only=p_lead0[2] + approach_clear)
    acc["last"] = (p_lead0[0], p_lead0[1], p_lead0[2] + approach_clear)
    cut(p_lead0, plunge)
    for p in lead_in:
        cut(p, float(F[0]))
    for i in range(1, len(X)):
        cut((float(X[i]), float(Y[i]), float(Zt[i])), float(F[i]))
    if lead_out:
        pe = acc["last"]
        tdir = _unit((X[-1] - X[-2], Y[-1] - Y[-2], 0.0))
        ph_e = math.atan2(pe[1] - cy, pe[0] - cx)
        ne = _unit((math.cos(ph_e) * math.cos(math.radians(15)), math.sin(ph_e) * math.cos(math.radians(15)),
                    math.sin(math.radians(15))))
        for p in safe_arc(_arc_points(pe, ne, tdir, L_lead, 0.0, a_lead, chord)):
            cut(p, float(F[-1]))
    g("G0", z_only=safe_z)

    info = dict(stepover_3d=round(s, 4), loops=n_loops, points=int(len(X)), lines=len(out), floor_clamped=n_floor,
                L_end_min=round(float(L_end.min()), 2), L_end_max=round(float(L_end.max()), 2),
                rho_end_min=round(float(end.min()), 3), rho_end_max=round(float(end.max()), 3),
                z_min=round(float(Zt.min()), 4), z_max=round(float(Zt.max()), 4),
                g1_length=round(acc["L"], 1), est_min=round(acc["t"], 2), tip_queries=field.queries,
                final_rev_z=([round(float(Zt[psi >= Psi - 1e-9].min()), 4), round(float(Zt[psi >= Psi - 1e-9].max()), 4)]
                             if final_rev else None),
                feed_units=feed_units)
    return out, info

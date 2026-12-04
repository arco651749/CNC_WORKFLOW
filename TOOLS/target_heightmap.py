"""
target_heightmap.py — 從 FreeCAD 實體算出「設計目標高度場」h(x, y)，給 residual_check 用於任意 3 軸零件
（沒有解析公式的自由曲面也能做全場過切 / 殘料檢查）。需在 freecadcmd 內執行。

    from target_heightmap import heightmap_from_shape
    h = heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.002)

做法：把實體三角化，逐三角形以重心座標光柵化到網格，取每格最高 z（z-buffer）。
實體外的格子 = floor_z（毛坯底）。
精度：三角化會讓凸面目標被低估（selftest 實測 deflection=0.002 → 最大低估 0.0033 mm），
     結果偏向「多報殘料、少報過切」，所以過切門檻 0.01 mm 時 deflection 請 ≤ 0.002；
     有解析公式時優先用解析 target_fn。
"""
import numpy as np


def _raster(P, T, xs, ys, h, gx_m, gy_m, with_grad, K=8, batch=40000):
    """小三角形（XY 外框 <= K 格）以 numpy 批次處理；其餘逐一處理。h 以 max 合併。"""
    res = float(xs[1] - xs[0])
    x0, y0 = xs[0] - res / 2, ys[0] - res / 2
    nx, ny = len(xs), len(ys)
    A, B, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
    det = (B[:, 1] - C[:, 1]) * (A[:, 0] - C[:, 0]) + (C[:, 0] - B[:, 0]) * (A[:, 1] - C[:, 1])
    keep = np.abs(det) >= 1e-12                      # 垂直面投影為線段，略過
    xmn = np.minimum(np.minimum(A[:, 0], B[:, 0]), C[:, 0]); xmx = np.maximum(np.maximum(A[:, 0], B[:, 0]), C[:, 0])
    ymn = np.minimum(np.minimum(A[:, 1], B[:, 1]), C[:, 1]); ymx = np.maximum(np.maximum(A[:, 1], B[:, 1]), C[:, 1])
    i0 = np.maximum(0, ((xmn - x0) / res).astype(np.int64)); i1 = np.minimum(nx, ((xmx - x0) / res).astype(np.int64) + 1)
    j0 = np.maximum(0, ((ymn - y0) / res).astype(np.int64)); j1 = np.minimum(ny, ((ymx - y0) / res).astype(np.int64) + 1)
    keep &= (i0 < i1) & (j0 < j1)
    small = keep & (i1 - i0 <= K) & (j1 - j0 <= K)
    nrm = np.cross(B - A, C - A)
    hf = h.ravel()
    if with_grad:
        gxf, gyf = gx_m.ravel(), gy_m.ravel()
    di, dj = np.meshgrid(np.arange(K), np.arange(K))
    di, dj = di.ravel(), dj.ravel()
    for part in range(2):                             # 第 0 輪求 h（max），第 1 輪指定斜率給勝出的三角形
        if part == 1 and not with_grad:
            break
        idx_all = np.nonzero(small)[0]
        for a in range(0, idx_all.size, batch):
            t = idx_all[a:a + batch]
            ii = i0[t][:, None] + di[None, :]; jj = j0[t][:, None] + dj[None, :]
            ok = (ii < i1[t][:, None]) & (jj < j1[t][:, None])
            X = x0 + (ii + 0.5) * res; Y = y0 + (jj + 0.5) * res
            At, Bt, Ct, dt = A[t], B[t], C[t], det[t][:, None]
            l1 = ((Bt[:, 1:2] - Ct[:, 1:2]) * (X - Ct[:, 0:1]) + (Ct[:, 0:1] - Bt[:, 0:1]) * (Y - Ct[:, 1:2])) / dt
            l2 = ((Ct[:, 1:2] - At[:, 1:2]) * (X - Ct[:, 0:1]) + (At[:, 0:1] - Ct[:, 0:1]) * (Y - Ct[:, 1:2])) / dt
            l3 = 1 - l1 - l2
            ok &= (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)
            z = l1 * At[:, 2:3] + l2 * Bt[:, 2:3] + l3 * Ct[:, 2:3]
            cell = (np.minimum(jj, ny - 1) * nx + np.minimum(ii, nx - 1))[ok]
            zz = z[ok]
            if part == 0:
                np.maximum.at(hf, cell, zz)
            else:
                win = zz >= hf[cell] - 1e-12
                tri = np.broadcast_to(np.arange(t.size)[:, None], ok.shape)[ok][win]
                n = nrm[t][tri]
                gxf[cell[win]] = -n[:, 0] / n[:, 2]
                gyf[cell[win]] = -n[:, 1] / n[:, 2]
        if part == 0:                                 # 大三角形：逐一處理（通常只有少數平面大面）
            for k in np.nonzero(keep & ~small)[0]:
                Ak, Bk, Ck = A[k], B[k], C[k]
                Xs = xs[i0[k]:i1[k]][None, :]; Ys = ys[j0[k]:j1[k]][:, None]
                l1 = ((Bk[1] - Ck[1]) * (Xs - Ck[0]) + (Ck[0] - Bk[0]) * (Ys - Ck[1])) / det[k]
                l2 = ((Ck[1] - Ak[1]) * (Xs - Ck[0]) + (Ak[0] - Ck[0]) * (Ys - Ck[1])) / det[k]
                l3 = 1 - l1 - l2
                inside = (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)
                if not inside.any():
                    continue
                z = l1 * Ak[2] + l2 * Bk[2] + l3 * Ck[2]
                sub = h[j0[k]:j1[k], i0[k]:i1[k]]
                if with_grad:
                    win = inside & (z > sub)
                    if win.any():
                        gx_m[j0[k]:j1[k], i0[k]:i1[k]][win] = -nrm[k, 0] / nrm[k, 2]
                        gy_m[j0[k]:j1[k], i0[k]:i1[k]][win] = -nrm[k, 1] / nrm[k, 2]
                np.maximum(sub, np.where(inside, z, -np.inf), out=sub)


def _uv_of_points(face, surf, V):
    """tessellate() 點的 (u, v)：用 face.getUVNodes()（三角化節點的參數）求值成 3D 點，再依座標對應回 tessellate 的點
    （tessellate 會合併接縫上的重複點，所以順序與數量不同；surf.parameter() 逐點投影太慢：B-spline 約 5 ms/點）"""
    uvn = np.array(face.getUVNodes(), float)
    Pn = np.array([[*surf.value(float(u), float(v))] for u, v in uvn])
    tol = 1e-5
    keyn = {}
    for i, k in enumerate(map(tuple, np.round(Pn / tol).astype(np.int64))):
        keyn.setdefault(k, i)
    UV = np.empty((len(V), 2))
    miss = []
    for i, k in enumerate(map(tuple, np.round(V / tol).astype(np.int64))):
        j = keyn.get(k)
        if j is None:
            miss.append(i)
        else:
            UV[i] = uvn[j]
    for i in miss:                                        # 捨入邊界上的少數點：直接找最近節點
        UV[i] = uvn[int(np.argmin(np.sum((Pn - V[i]) ** 2, axis=1)))]
    return UV


def mesh_from_shape(shape, deflection=0.002, coarse=0.02, xy_bounds=None, return_stats=False):
    """低記憶體的細網格：OCC 先粗三角化（coarse，快、省記憶體、正確處理修剪邊界與孔），
    再把每個非平面的粗三角形在 (u, v) 參數空間細分 k×k，新點直接在曲面上精確求值。
    弦高約 coarse / k²（k = ceil(√(coarse / deflection))）。
    為什麼不用 shape.tessellate(deflection)：OCC BRepMesh 在 0.002 時暫存記憶體爆量
    （case03 多峰 68 萬面：9.9 GB、144 s；case02 約 3 GB）。8 GB 電腦會直接當掉。
    xy_bounds = (xmin, ymin, xmax, ymax)：只處理和這範圍相交的面。回傳 (P (N×3), T (M×3))。"""
    import math as _m
    k = max(1, int(_m.ceil(_m.sqrt(coarse / deflection))))
    # 細分樣板：參考三角形 (0,0)-(1,0)-(0,1) 上的 (k+1)(k+2)/2 個點與 k² 個小三角形
    bary, idx = [], {}
    for i in range(k + 1):
        for j in range(k + 1 - i):
            idx[(i, j)] = len(bary); bary.append((i / k, j / k))
    sub = []
    for i in range(k):
        for j in range(k - i):
            sub.append((idx[(i, j)], idx[(i + 1, j)], idx[(i, j + 1)]))
            if i + j < k - 1:
                sub.append((idx[(i + 1, j)], idx[(i + 1, j + 1)], idx[(i, j + 1)]))
    bary = np.array(bary); sub = np.array(sub)
    allP, allT, n0, stats = [], [], 0, dict(faces=0, curved=0, coarse_tris=0, k=k)
    for f in shape.Faces:
        bb = f.BoundBox
        if xy_bounds is not None and (bb.XMax < xy_bounds[0] or bb.XMin > xy_bounds[2]
                                      or bb.YMax < xy_bounds[1] or bb.YMin > xy_bounds[3]):
            continue
        pts, tris = f.tessellate(coarse)
        if not tris:
            continue
        stats["faces"] += 1; stats["coarse_tris"] += len(tris)
        V = np.array([[p.x, p.y, p.z] for p in pts]); Tc = np.array(tris, dtype=int)
        surf = f.Surface
        if surf.__class__.__name__ == "Plane" or k == 1:
            allP.append(V); allT.append(Tc + n0); n0 += len(V)
            continue
        stats["curved"] += 1
        UV = _uv_of_points(f, surf, V)
        # 週期曲面：同一三角形內的 u / v 取同一圈（跨接縫時加減一個週期）
        try:
            per_u = surf.UPeriod() if surf.isUPeriodic() else None
        except Exception:
            per_u = None
        try:
            per_v = surf.VPeriod() if surf.isVPeriodic() else None
        except Exception:
            per_v = None
        UVt = UV[Tc]                                          # (M, 3, 2)
        for d, per in ((0, per_u), (1, per_v)):
            if per:
                ref = UVt[:, :1, d]
                UVt[:, :, d] = ref + ((UVt[:, :, d] - ref + per / 2) % per) - per / 2
        # 極點（例如球的頂點）：在參數空間是一整段 v = 極值、u 任意的線段，不是一個點。
        # 接到極點的粗三角形在 3D 是完整的扇形 → 細分點的 u 只用「非極點頂點」的權重內插，v 照常線性內插，
        # 否則三角形在參數空間往極點收窄，扇形之間會留下空洞（實測：半球頂點半徑 1.3 mm 的洞）。
        # 判定：在同一個 v 把 u 移動一點，曲面上的點幾乎不動（兩次都用曲面精確求值比較）
        pole_tc = np.zeros(Tc.shape, bool)
        uniq = {}
        du = 1e-3 * (per_u or 1.0)
        for c in range(3):
            for m, (u, v) in enumerate(UVt[:, c, :]):
                key = (round(float(u), 9), round(float(v), 9))
                if key not in uniq:
                    p0 = surf.value(float(u), float(v)); p1 = surf.value(float(u) + du, float(v))
                    uniq[key] = (p1 - p0).Length < 1e-9 * max(1.0, bb.DiagonalLength)
                pole_tc[m, c] = uniq[key]
        a, b = bary[:, 0], bary[:, 1]
        W = np.column_stack([1 - a - b, a, b])                                 # (nb, 3) 頂點權重
        uvs = np.einsum("nc,mcd->mnd", W, UVt)                                  # (M, nb, 2) 線性內插
        hp = pole_tc.any(axis=1)
        if hp.any():
            Wm = W[None, :, :] * (~pole_tc[hp])[:, None, :]                      # 去掉極點頂點的權重
            den = Wm.sum(axis=2)
            num = np.einsum("mnc,mc->mn", Wm, UVt[hp][:, :, 0])
            ulin = uvs[hp][:, :, 0]
            uvs[hp, :, 0] = np.where(den > 1e-12, num / np.where(den > 1e-12, den, 1.0), ulin)
        flat = uvs.reshape(-1, 2)
        Pn = np.array([[*surf.value(float(u), float(v))] for u, v in flat])
        M, nb = uvs.shape[0], uvs.shape[1]
        Tn = (sub[None, :, :] + (np.arange(M) * nb)[:, None, None]).reshape(-1, 3)
        allP.append(Pn); allT.append(Tn + n0); n0 += len(Pn)
    P = np.vstack(allP) if allP else np.zeros((0, 3)); T = np.vstack(allT) if allT else np.zeros((0, 3), int)
    stats["tris"] = len(T)
    return (P, T, stats) if return_stats else (P, T)


def heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.002, with_grad=False, fast=True):
    """with_grad=True 時另回傳每格所屬三角面的斜率 (gx, gy)：surface_spiral.CLField 用它做平面片接觸計算
    fast=True（預設）：mesh_from_shape（粗網格 + 參數空間細分），記憶體約 1/30；False：OCC 直接細三角化"""
    if fast:
        res = float(xs[1] - xs[0])
        P, T = mesh_from_shape(shape, deflection, xy_bounds=(xs[0] - res, ys[0] - res, xs[-1] + res, ys[-1] + res))
    else:
        pts, tris = shape.tessellate(deflection)
        P = np.array([[p.x, p.y, p.z] for p in pts])
        T = np.array(tris, dtype=int)
    h, part_mask, gx_m, gy_m = heightmap_from_mesh(P, T, xs, ys, floor_z, with_grad)
    if with_grad:
        return h, part_mask, gx_m, gy_m
    return h, part_mask


def heightmap_from_mesh(P, T, xs, ys, floor_z=0.0, with_grad=False):
    """三角網格 (P: N×3, T: M×3) → 高度場（純 numpy，不需 FreeCAD）"""
    ny, nx = len(ys), len(xs)
    h = np.full((ny, nx), -np.inf)
    gx_m = np.zeros((ny, nx)) if with_grad else None
    gy_m = np.zeros((ny, nx)) if with_grad else None
    _raster(np.asarray(P, float), np.asarray(T, int), np.asarray(xs, float), np.asarray(ys, float), h, gx_m, gy_m, with_grad)
    part_mask = np.isfinite(h)
    h[~part_mask] = floor_z
    return h, part_mask, gx_m, gy_m

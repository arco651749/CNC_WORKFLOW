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


def heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.002, with_grad=False):
    """with_grad=True 時另回傳每格所屬三角面的斜率 (gx, gy)：surface_spiral.CLField 用它做平面片接觸計算"""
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

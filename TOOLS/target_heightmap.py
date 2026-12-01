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


def heightmap_from_shape(shape, xs, ys, floor_z=0.0, deflection=0.002):
    pts, tris = shape.tessellate(deflection)
    P = np.array([[p.x, p.y, p.z] for p in pts])
    T = np.array(tris, dtype=int)
    res = float(xs[1] - xs[0])
    x0, y0 = xs[0] - res / 2, ys[0] - res / 2
    nx, ny = len(xs), len(ys)
    h = np.full((ny, nx), -np.inf)
    for a, b, c in T:
        A, B, C = P[a], P[b], P[c]
        det = (B[1] - C[1]) * (A[0] - C[0]) + (C[0] - B[0]) * (A[1] - C[1])
        if abs(det) < 1e-12:            # 垂直面投影為線段，略過
            continue
        i0 = max(0, int((min(A[0], B[0], C[0]) - x0) / res)); i1 = min(nx, int((max(A[0], B[0], C[0]) - x0) / res) + 1)
        j0 = max(0, int((min(A[1], B[1], C[1]) - y0) / res)); j1 = min(ny, int((max(A[1], B[1], C[1]) - y0) / res) + 1)
        if i0 >= i1 or j0 >= j1:
            continue
        X = xs[i0:i1][None, :]; Y = ys[j0:j1][:, None]
        l1 = ((B[1] - C[1]) * (X - C[0]) + (C[0] - B[0]) * (Y - C[1])) / det
        l2 = ((C[1] - A[1]) * (X - C[0]) + (A[0] - C[0]) * (Y - C[1])) / det
        l3 = 1 - l1 - l2
        inside = (l1 >= -1e-9) & (l2 >= -1e-9) & (l3 >= -1e-9)
        if not inside.any():
            continue
        z = l1 * A[2] + l2 * B[2] + l3 * C[2]
        sub = h[j0:j1, i0:i1]
        np.maximum(sub, np.where(inside, z, -np.inf), out=sub)
    part_mask = np.isfinite(h)
    h[~part_mask] = floor_z
    return h, part_mask

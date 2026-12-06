"""
camera_optics.py — 俯視相機的景深模糊（MuJoCo 本身沒有景深：先算清晰圖，再依每個像素離焦平面的距離做模糊）

    from camera_optics import shoot, defocus_blur
    img, info = shoot(tw, ax, px=0.0125)              # 軸位置 ax 時相機看到的影像（含景深模糊）
    img = defocus_blur(sharp, z, focus_z, px)         # sharp：清晰圖；z：每像素表面高度（mm）

模型（遠心鏡頭 MML04-HR120D：離焦只變模糊，倍率不變、不偏移）
  物方幾何模糊圓直徑  b = 2 · NA · |dz|
  NA 由解析度 17.7 µm 反推（Rayleigh：0.61 λ / NA，λ = 0.55 µm）→ NA ≈ 0.019（實際 NA 請以型錄為準）
  鏡頭本身解析度：再疊一個 FWHM = 17.7 µm 的高斯
  深度：俯視遠心 → 每像素看到的表面高度 = twin 的 surface_z（台面、夾具、毛坯高度場）

做法：依表面高度分層，由低到高（遠到近）合成；被前景擋住的背景用最近的同層像素補，前景邊緣的覆蓋率一起模糊。
紋理：MuJoCo 模型是純色，看不出模糊 → 後製加上固定在工作台座標的紋理（台面研磨紋、毛坯／夾具細噪點）。
限制：近似（不是光線追蹤）；高低差很大的邊緣與真實光學略有差異，要更準可改多視角累積。
"""
import math

import numpy as np

LAMBDA_UM = 0.55
RES_UM = 17.7
NA = 0.61 * LAMBDA_UM / RES_UM          # ≈ 0.019


def _disk(r):
    if r < 0.5:
        return np.ones((1, 1))
    n = int(math.ceil(r))
    yy, xx = np.mgrid[-n:n + 1, -n:n + 1]
    # 邊緣反鋸齒：像素中心距離 r ± 0.5 之間線性
    k = np.clip(r + 0.5 - np.hypot(xx, yy), 0, 1)
    return k / k.sum()


def _blur(a, r):
    """圓盤模糊（反射邊界）。a (H, W) 或 (H, W, C)"""
    from scipy.signal import fftconvolve
    if r < 0.5:
        return a
    k = _disk(r); n = k.shape[0] // 2
    pad = ((n, n), (n, n)) + ((0, 0),) * (a.ndim - 2)
    ap = np.pad(a, pad, mode="reflect")
    if a.ndim == 2:
        return fftconvolve(ap, k, mode="valid")
    return np.stack([fftconvolve(ap[..., c], k, mode="valid") for c in range(a.shape[2])], -1)


def defocus_blur(img, z, focus_z, px, na=NA, res_um=RES_UM, max_step_px=0.75):
    """img (H, W, 3) uint8；z (H, W) 每像素表面高度（mm）；focus_z 焦平面；px = mm/像素。回傳 uint8
    分層：依表面高度分層（相鄰層模糊半徑差 ≤ max_step_px），由低到高（遠到近）合成：
    每層先把空洞用最近的同層像素補滿再模糊（背景被前景擋住的部分），前景層的覆蓋率也一起模糊。"""
    from scipy import ndimage
    f = (img.astype(np.float32) / 255.0) ** 2.2                     # 線性光度下模糊
    dzb = max_step_px * px / na                                     # 每層高度範圍
    q = np.round((z - focus_z) / dzb).astype(int)
    out = None
    for lv in np.unique(q):                                          # 低（遠）→ 高（近）
        m = q == lv
        r = na * abs(lv * dzb) / px
        if m.all():
            src = f
        else:
            idx = ndimage.distance_transform_edt(~m, return_distances=False, return_indices=True)
            src = f[idx[0], idx[1]]
        c = _blur(src, r)
        if out is None:
            out = c
        else:
            al = np.clip(_blur(m.astype(np.float32), r), 0, 1)[..., None]
            out = out * (1 - al) + c * al
    sig = res_um / 1000 / 2.355 / px                                # 鏡頭解析度（高斯）
    if sig > 0.3:
        out = ndimage.gaussian_filter(out, (sig, sig, 0), mode="reflect")
    return (np.clip(out, 0, 1) ** (1 / 2.2) * 255 + 0.5).astype(np.uint8)


def _hash(ix, iy, seed):
    h = (ix.astype(np.int64) * 73856093) ^ (iy.astype(np.int64) * 19349663) ^ seed
    h = (h ^ (h >> 13)) * 1274126177
    return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0 - 0.5


def _value_noise(X, Y, cx, cy, seed):
    """世界座標的平滑雜訊（格子 cx × cy mm，雙線性）"""
    gx, gy = X / cx, Y / cy
    ix, iy = np.floor(gx), np.floor(gy); fx, fy = gx - ix, gy - iy
    fx, fy = fx * fx * (3 - 2 * fx), fy * fy * (3 - 2 * fy)
    n00, n10 = _hash(ix, iy, seed), _hash(ix + 1, iy, seed)
    n01, n11 = _hash(ix, iy + 1, seed), _hash(ix + 1, iy + 1, seed)
    return (n00 * (1 - fx) + n10 * fx) * (1 - fy) + (n01 * (1 - fx) + n11 * fx) * fy


def surface_texture(X, Y, Z, table_top=110.0):
    """表面紋理（固定在工作台座標，不同照片位置一致）：台面 = 沿 X 的研磨紋；其他（毛坯、夾具）= 細噪點。回傳亮度倍率"""
    grind = 0.6 * _value_noise(X, Y, 3.0, 0.015, 11) + 0.4 * _value_noise(X, Y, 0.8, 0.04, 12)
    fine = 0.6 * _value_noise(X, Y, 0.03, 0.03, 21) + 0.4 * _value_noise(X, Y, 0.12, 0.12, 22)
    t = np.where(np.abs(Z - table_top) < 1e-3, 0.35 * grind, 0.25 * fine)
    return 1.0 + t


def pixel_table_xy(cx, cy, h, w, px):
    """影像像素中心 → 工作台座標（影像右 = +X，上 = +Y；(cx, cy) = 影像中心）"""
    xs = cx - w * px / 2 + (np.arange(w) + 0.5) * px
    ys = cy + h * px / 2 - (np.arange(h) + 0.5) * px
    return np.meshgrid(xs, ys)


def shoot(tw, ax, px=0.0125, dof=True, texture=True, renderer=None):
    """軸位置 ax（X, Y, Z）時俯視相機的影像。回傳 (img, info)；info 含清晰圖 sharp、離焦圖 dz、焦平面 z"""
    import mujoco
    from machine_path import FIELD_X, FIELD_Y, camera_point, surface_z
    sb = tw.sb
    h, w = int(round(FIELD_Y / px)), int(round(FIELD_X / px))
    r = renderer or mujoco.Renderer(sb.m, h, w)
    opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[1] = opt.geomgroup[2] = 1; opt.sitegroup[:] = 0
    sb._set(dict(ax, P=0.0))
    mujoco.mj_forward(sb.m, sb.d)
    r.update_scene(sb.d, "cam", scene_option=opt)
    r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
    sharp = r.render().copy()
    if renderer is None:
        r.close()
    cx, cy, fz = camera_point(ax)
    X, Y = pixel_table_xy(cx, cy, h, w, px)
    Z = surface_z(tw, X, Y)
    if texture:                                                     # MuJoCo 模型是純色：後製加上固定在工作台的紋理
        sharp = np.clip(sharp.astype(np.float32) * surface_texture(X, Y, Z)[..., None], 0, 255).astype(np.uint8)
    img = defocus_blur(sharp, Z, fz, px) if dof else sharp
    return img, dict(sharp=sharp, z=Z, dz=Z - fz, focus_z=fz, centre=(cx, cy), px=px)

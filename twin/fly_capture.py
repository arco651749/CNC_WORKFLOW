"""
fly_capture.py — 相機飛拍：蛇行掃描不停車，在拍照點用 grblHAL 同步輸出（M62/M63）觸發相機

    python3 twin/fly_capture.py --region -51,-51,51,51 --focus 137 -o pano.nc          # 產生真機用 G-code
    python3 twin/fly_capture.py --region ... --focus 137 --speed 60 --overlap 0.1

    from fly_capture import fly_program, run_fly
    pano = run_fly(tw, (x0, y0, x1, y1), z_focus=137, out_dir="out")   # twin：grblHAL 模擬器跑、在每個實際觸發位置拍照（含動態模糊）

掃描（全部 G53 機械座標）
  沿 X 一排一排（視野長邊 16.8 沿 X），每排前後各留 lead mm 加速／減速，拍照點之間速度不變。
  拍照點：G53 G1 X(拍照點) → M62 P0（下一段開始時輸出 ON）→ G53 G1 X(+pulse) → M63 P0。共線短段不減速。
  速度上限 60 mm/s（實測再快人眼可見模糊）。觸發延遲 × 速度 = 固定偏移，拼接時用 trigger_delay_ms 修正。

真機要確認
  相機硬體觸發接 Aux 0；頻閃同軸光（曝光 exposure_ms）；觸發延遲（相機 + 光源）實測後填 trigger_delay_ms。
"""
import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from machine_path import (CAM, FIELD_X, FIELD_Y, SAFE_Z, camera_over, camera_point, mach, axes_of, g53,  # noqa: E402
                          in_travel, check_path, interp_machine)

MAX_SPEED = 60.0          # mm/s
CAM_PORT = 0
PIXEL_UM = 2.74 / 0.4     # daA2448 + 0.4x：物方像素 6.85 µm


def shot_grid(x0, y0, x1, y1, overlap=0.1):
    """拍照中心（工作台座標）：每排一個 list，蛇行順序"""
    sx, sy = FIELD_X * (1 - overlap), FIELD_Y * (1 - overlap)
    nx = max(1, int(math.ceil((x1 - x0 - FIELD_X) / sx)) + 1); ny = max(1, int(math.ceil((y1 - y0 - FIELD_Y) / sy)) + 1)
    xs = [x0 + FIELD_X / 2 + min(i * sx, max(0.0, x1 - x0 - FIELD_X)) for i in range(nx)]
    rows = []
    for j in range(ny):
        cy = y0 + FIELD_Y / 2 + min(j * sy, max(0.0, y1 - y0 - FIELD_Y))
        rows.append([(x, cy) for x in (xs if j % 2 == 0 else xs[::-1])])
    return rows


def fly_program(region, z_focus, speed=MAX_SPEED, overlap=0.1, pulse=0.05, lead=None, accel=500.0, port=CAM_PORT):
    """region = (x0, y0, x1, y1) 工作台座標；z_focus = 要對焦的表面 z。回傳 (G-code 行, info)"""
    if speed > MAX_SPEED:
        raise ValueError(f"speed {speed} > {MAX_SPEED} mm/s (visible motion blur)")
    lead = lead if lead is not None else speed ** 2 / (2 * accel) + 1.0
    rows = shot_grid(*region, overlap=overlap)
    F = speed * 60
    ax0 = camera_over(rows[0][0][0], rows[0][0][1], z_focus)
    z_ax = min(ax0["Z"], SAFE_Z)
    defocus = round(ax0["Z"] - z_ax, 3)                              # > 0：焦平面到不了（只能離焦拍）
    L = [f"(fly capture: {sum(len(r) for r in rows)} shots in {len(rows)} rows, {speed:.0f} mm/s, overlap {overlap})",
         "G21 G90 G94", g53("G0", Z=SAFE_Z)]
    shots = []
    for j, row in enumerate(rows):
        axs = [dict(camera_over(x, y, z_focus), Z=z_ax) for x, y in row]
        d = 1.0 if len(axs) < 2 or axs[1]["X"] > axs[0]["X"] else -1.0
        start, end = axs[0]["X"] - d * lead, axs[-1]["X"] + d * lead
        for a in (dict(axs[0], X=start), dict(axs[-1], X=end)):
            bad = in_travel(a)
            if bad:
                raise ValueError(f"row {j} out of travel: {bad} (shrink the region or lead)")
        my = mach(axs[0])[1]
        L += [f"(row {j})", g53("G0", X=start, Y=my)]
        if j == 0:
            L.append(g53("G0", Z=z_ax))
        for (x, y), a in zip(row, axs):
            L += [g53("G1", X=a["X"], F=F), f"M62 P{port}", g53("G1", X=a["X"] + d * pulse), f"M63 P{port}"]
            shots.append(dict(row=j, table=(round(x, 4), round(y, 4)), X=a["X"], dir=d))
        L.append(g53("G1", X=end))
    L.append(g53("G0", Z=SAFE_Z))
    return L, dict(shots=shots, rows=len(rows), speed=speed, lead=round(lead, 2), z_axis=z_ax, defocus_mm=defocus)


def run_fly(tw, region, z_focus, out_dir, speed=MAX_SPEED, overlap=0.1, mm_per_px=0.05, exposure_ms=0.1,
            trigger_delay_ms=0.0, start_axes=None, name="panorama_fly", report_dt=0.005):
    """twin 上飛拍：grblHAL 跑掃描程式 → 每個觸發在「實際」曝光位置算圖（曝光期間取樣平均 = 動態模糊）→
    依觸發位置（+ 已知延遲修正）拼接 → 找毛坯矩形與夾具。回傳 dict（與 SetupSession.panorama 相容）"""
    import mujoco
    from PIL import Image
    from grblhal_runner import run_gcode
    from setup_session import _find_parts
    sb = tw.sb
    L, info = fly_program(region, z_focus, speed=speed, overlap=overlap)
    sa = dict(start_axes or {k: sb.axes[k] for k in ("X", "Y", "Z")})
    T0 = time.time()
    g = run_gcode(L, report_dt=report_dt, start_machine=mach(sa))
    path = check_path(tw, g)
    trig = [d for d in g["triggers"] if d["port"] == CAM_PORT]
    x0, y0, x1, y1 = region
    h, w = int(round(FIELD_Y / mm_per_px)), int(round(FIELD_X / mm_per_px))
    W = int(round((x1 - x0) / mm_per_px)); H = int(round((y1 - y0) / mm_per_px))
    mosaic = np.zeros((H, W, 3), np.uint8)
    r = mujoco.Renderer(sb.m, h, w)
    opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[1] = opt.geomgroup[2] = 1; opt.sitegroup[:] = 0
    shots, blur = [], []
    for d in trig:
        te = d["t"] + trigger_delay_ms / 1000                       # 曝光開始（真實）
        p0, v = interp_machine(g, te)
        n_sub = max(1, int(math.ceil(np.linalg.norm(v) * exposure_ms / 1000 / (mm_per_px / 2))))
        acc = np.zeros((h, w, 3), float)
        for s in range(n_sub):
            ps, _ = interp_machine(g, te + exposure_ms / 1000 * (s + 0.5) / n_sub)
            sb._set(dict(axes_of(ps), P=0.0))
            mujoco.mj_forward(sb.m, sb.d)                            # 相機位置（_set 只算運動學）
            r.update_scene(sb.d, "cam", scene_option=opt)
            r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
            acc += r.render()
        img = (acc / n_sub).astype(np.uint8)
        # 拼接位置：觸發位置 + 已知延遲與半個曝光的位移（主機只知道觸發位置和名目速度）
        pd, vd = np.asarray(d["pos"], float), v
        pc = pd + vd * (trigger_delay_ms + exposure_ms / 2) / 1000
        cx, cy, fz = camera_point(axes_of(pc))
        c0 = int(round((cx - FIELD_X / 2 - x0) / mm_per_px)); r0 = int(round((y1 - (cy + FIELD_Y / 2)) / mm_per_px))
        a0, b0 = max(0, -r0), max(0, -c0)
        hh, ww = min(h, H - r0), min(w, W - c0)
        if hh > a0 and ww > b0:
            mosaic[r0 + a0:r0 + hh, c0 + b0:c0 + ww] = img[a0:hh, b0:ww]
        sp = float(np.linalg.norm(v))
        blur.append(sp * exposure_ms)                                # µm（mm/s × ms = µm）
        shots.append(dict(t=d["t"], table=(round(cx, 3), round(cy, 3)), speed=round(sp, 2), blur_um=round(sp * exposure_ms, 2)))
    r.close()
    end = axes_of(g["machine"][-1]) if len(g["machine"]) else sa
    sb._set(dict(end, P=0.0))
    path_img = os.path.join(out_dir, name + ".png")
    Image.fromarray(mosaic).save(path_img)
    stock, fixtures = _find_parts(mosaic, x0, y1, mm_per_px)
    focus_plane = info["z_axis"] + CAM["lens_front_z"] - CAM["wd"]
    defocus = round(z_focus - focus_plane, 3)
    return dict(image=path_img, images=len(trig), expected_images=len(info["shots"]), mm_per_px=mm_per_px, region=list(region),
                stock=stock, fixtures=fixtures, focus_plane_z=round(focus_plane, 3), defocus_mm=defocus,
                in_focus=abs(defocus) <= CAM["dof"] / 2, speed=speed, exposure_ms=exposure_ms,
                blur_um_max=round(max(blur), 2) if blur else 0.0, blur_px_native=round(max(blur) / PIXEL_UM, 2) if blur else 0.0,
                duration_s=round(g["duration_s"], 2), path=path, shots=shots, program=L,
                controller=dict(errors=g["errors"][:10], alarms=g["alarms"][:5]), wall_s=round(time.time() - T0, 1),
                ok=bool(len(trig) == len(info["shots"]) and not path["crashes"] and not path["out_of_travel"] and not g["errors"]))


def _main():
    ap = argparse.ArgumentParser(description="產生相機飛拍 G-code（G53 機械座標）")
    ap.add_argument("--region", required=True, help="x0,y0,x1,y1（工作台座標，台面 z 110）")
    ap.add_argument("--focus", type=float, required=True, help="要對焦的表面 z（工作台座標）")
    ap.add_argument("--speed", type=float, default=MAX_SPEED, help=f"mm/s（上限 {MAX_SPEED}）")
    ap.add_argument("--overlap", type=float, default=0.1)
    ap.add_argument("-o", "--out", default="fly_capture.nc")
    a = ap.parse_args()
    L, info = fly_program(tuple(map(float, a.region.split(","))), a.focus, speed=a.speed, overlap=a.overlap)
    open(a.out, "w", encoding="utf-8").write("\n".join(L) + "\n")
    print(f"{len(info['shots'])} shots, {info['rows']} rows, lead {info['lead']} mm, defocus {info['defocus_mm']} mm -> {a.out}")


if __name__ == "__main__":
    _main()

"""
setup_session.py — 上機前量測與加工中檢查（v14：相機 + 稜鏡校刀、探棒），在 MuJoCo 虛擬機台上執行

    from cnc_twin import CNCTwin
    from setup_session import SetupSession
    ses = SetupSession(tw, out_dir)                    # tw 已設好「真相」：刀具真實伸出長、毛坯真實位置/歪斜、夾具
    t1 = ses.tool_setting(1, stickout_guess=40)       # 1. 校刀：稜鏡 + 相機看刀子側面 → 伸出長、直徑、偏心
    z  = ses.probe_z(x, y, z_above)                   # 2. 探棒量工件高度（G38.2）
    pano = ses.panorama(x0, y0, x1, y1, z_focus)      # 3. 相機拍全景 → 毛坯矩形（位置、尺寸、歪斜）、夾具
    ses.adjust_gcode(nc, out, origin_table, stickouts, yaw)   # 4. 修 G-code：G10 L2 P1、每次換刀後 G43.1、歪斜旋轉
    rep = ses.run(out)                                # 5. grblHAL 加工（twin.run_gcode(setup="program")）
    chk = ses.tool_check(1)                           # 6. 刀具檢查：再拍一次，和校刀值比較（斷刀、崩刃、掉刀）

所有移動都經 CNC-DESIGN sandbox 逐 0.5 mm 檢查碰撞（量測時撞到也會停下回報）。每一步記在 ses.log。

座標
  工作台座標（mm）：Y = 0 時的機台座標，台面 z 110。機械座標（grblHAL MPos）= 軸 X、−Y、Z（見 cnc_twin）。
  稜鏡相機影像：往 +X 看刀子，影像上 = +Z、影像右 = 工作台 −Y，視野 16.8（沿刀）× 14 mm。
  俯視相機（全景）：影像右 = +X、影像上 = 工作台 +Y，視野 16.8 × 14 mm，焦深 5.3 mm。

模擬的簡化
  - 校刀的刀子輪廓用 MuJoCo 分割影像（哪些像素是刀）代替真機的背光/對焦邊緣偵測；主軸不轉，所以只量得到靜態偏心。
  - 全景影像依機台座標直接拼接（真機要用特徵對位修正）；毛坯/夾具用顏色分類（灰 = 鋁、藍 = 夾具、褐 = 台面）。
  - 影像不模擬離焦模糊。v14 相機焦平面最高只到台面上 30 mm（Z +50），比這高的工件頂面只能離焦拍（回報 defocus_mm）；
    遠心鏡頭離焦時倍率不變，邊緣位置仍準，但會模糊，真機的找邊精度會變差。
"""
import math
import os
import re

import numpy as np
import mujoco
from scipy import ndimage
from scipy.spatial import ConvexHull

from cnc_twin import MAN, NUT_BOTTOM_Z, SPINDLE_XY, RANGE

SAFE_Z = RANGE["Z"][1]
CAM = MAN["camera"]
FIELD_H, FIELD_W = CAM["fov"][0], CAM["fov"][1]       # 16.8 × 14（俯視：X × Y；稜鏡：沿刀 Z × Y）


class SetupSession:
    def __init__(self, tw, out_dir):
        if not tw._built:
            tw._build()
        self.tw, self.sb = tw, tw.sb
        self.out = out_dir
        os.makedirs(out_dir, exist_ok=True)
        self.log = []
        self.sb._set({"X": 0.0, "Y": 0.0, "Z": SAFE_Z, "P": 0.0, "C": 0.0})
        self.tool_set = {}                              # 校刀結果（tool_check 的基準）
        self._r = {}

    # ------------------------------------------------------------------ 基本動作
    def _plan(self, steps, what):
        rep = self.sb.run(steps, out_dir=self.out)
        self.log.append(dict(what=what, ok=rep["ok"], steps=rep["steps"], time_s=rep["estimated_time_s"]))
        if not rep["ok"]:
            bad = next((s for s in rep["steps"] if s["status"] not in ("ok", "triggered")), rep["steps"][-1])
            raise RuntimeError(f"{what}: {bad['status']} {bad.get('parts', bad.get('limits', bad.get('reason', '')))} at step {bad['step']}")
        return rep

    def goto(self, ax, what="move", feed=None):
        """安全移動：先升到 Z 最上，再走 XY，最後下 Z"""
        st = [{"op": "move", "Z": SAFE_Z}, {"op": "move", "X": ax["X"], "Y": ax["Y"]}, {"op": "move", "Z": ax["Z"]}]
        if feed:
            st[-1]["feed"] = feed
        return self._plan(st, what)

    def axes(self):
        return {k: self.sb.axes[k] for k in ("X", "Y", "Z")}

    def _renderer(self, h, w):
        key = (h, w)
        if key not in self._r:
            self._r[key] = mujoco.Renderer(self.sb.m, h, w)
        return self._r[key]

    # ------------------------------------------------------------------ 1. 校刀（稜鏡 + 相機）
    def prism_pose(self, stickout_guess):
        """刀尖（伸出長 = stickout_guess）對到稜鏡折射點高度、相機中心線上的軸位置"""
        fx, fy, fz = self.tw.prism_fold
        return {"X": fx - CAM["axis_xy"][0], "Y": SPINDLE_XY[1] - fy, "Z": fz - (NUT_BOTTOM_Z - stickout_guess)}

    def _prism_image(self, n, name, px=0.0125):
        """稜鏡相機一張影像 + 刀子輪廓遮罩。回傳 (rgb, mask, mm_per_px)"""
        h = int(round(FIELD_H / px)); w = int(round(FIELD_W / px))
        r = self._renderer(h, w)
        opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[1] = opt.geomgroup[2] = 1; opt.sitegroup[:] = 0
        mujoco.mj_forward(self.sb.m, self.sb.d)
        r.update_scene(self.sb.d, "prism_cam", scene_option=opt)
        rgb = r.render().copy()
        r.enable_segmentation_rendering()
        r.update_scene(self.sb.d, "prism_cam", scene_option=opt)
        seg = r.render().copy()
        r.disable_segmentation_rendering()
        ids = {self.tw._gid[f"T{n}_flute"], self.tw._gid[f"T{n}_shank"]}
        mask = (seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM)) & np.isin(seg[..., 0], list(ids))
        from PIL import Image
        Image.fromarray(rgb).save(os.path.join(self.out, name + ".png"))
        return rgb, mask, FIELD_H / h

    def _measure_profile(self, n, mask, mmpp, Z):
        """遮罩 → 刀尖高度、伸出長、直徑、偏心"""
        fx, fy, fz = self.tw.prism_fold
        h, w = mask.shape
        rows = np.nonzero(mask.any(axis=1))[0]
        if len(rows) == 0:
            return dict(visible=False)
        i_tip = rows.max()
        if i_tip >= h - 1:
            return dict(visible=True, tip_in_field=False, below=True)
        tip_z = fz + FIELD_H / 2 - (i_tip + 1) * mmpp                # 最下面一列刀子像素的下緣
        t = self.tw.tools[n]
        lo, hi = (t["d"] / 2 + 0.3, min(t["flute"], 4.0)) if t["kind"] == "ball" else (0.3, min(t["flute"], 4.0))
        band = [i for i in rows if lo <= (i_tip - i) * mmpp <= hi]
        widths, centres = [], []
        for i in band:
            c = np.nonzero(mask[i])[0]
            widths.append((c.max() - c.min() + 1) * mmpp)
            centres.append(((c.max() + c.min() + 1) / 2) * mmpp - FIELD_W / 2)   # 影像右 = −Y
        stickout = NUT_BOTTOM_Z + Z - tip_z
        return dict(visible=True, tip_in_field=True, tip_z_table=round(tip_z, 4), stickout=round(stickout, 4),
                    diameter=round(float(np.median(widths)), 4) if widths else None,
                    centre_offset_y=round(-float(np.median(centres)), 4) if centres else None,
                    tlo=round(stickout, 4))

    def tool_setting(self, n, stickout_guess, name=None, max_tries=5, approach=5.0):
        """光學校刀：開稜鏡蓋 → 刀尖移到稜鏡前 → 拍側面 → 伸出長、直徑、偏心 → 關蓋。看不到刀尖就上下搜尋。
        approach：第一次讓刀尖比猜的高這麼多（刀尖在視野上半部）。校刀位置刀尖離稜鏡座底板只有約 2 mm，
        刀比猜的長也不會撞；看不到刀才往下找（那表示刀比猜的短，往下是安全的）。
        回傳 dict(stickout, tlo（= G43.1 Z 值）, diameter, centre_offset_y, image, axes)"""
        self.tw._activate(n)
        guess = float(stickout_guess) + approach
        name = name or f"toolset_T{n}"
        self._plan([{"op": "move", "Z": SAFE_Z}], "tool setting: up")
        self._plan([{"op": "cover", "state": "open"}], "tool setting: open prism cover")
        res = None
        for k in range(max_tries):
            ax = self.prism_pose(guess)
            self.goto(ax, f"tool setting T{n}: to prism (guess {guess:.1f})", feed=600)
            rgb, mask, mmpp = self._prism_image(n, f"{name}_{k}")
            res = self._measure_profile(n, mask, mmpp, ax["Z"])
            if res.get("tip_in_field"):
                break
            # 刀尖在視野下面 → 刀比猜的長 → 往上；完全看不到刀 → 刀比猜的短（刀尖在視野上方）→ 往下
            guess += FIELD_H * 0.6 if res.get("below") else -FIELD_H * 0.6
        self._plan([{"op": "move", "Z": SAFE_Z}, {"op": "cover", "state": "closed"}], "tool setting: up, close cover")
        if not res or not res.get("tip_in_field"):
            raise RuntimeError(f"tool setting T{n}: tool tip not found (last guess {guess:.1f})")
        res.update(tool=n, image=os.path.join(self.out, f"{name}_{k}.png"), tries=k + 1, axes=ax)
        self.tool_set[n] = res
        return res

    # ------------------------------------------------------------------ 6. 刀具檢查
    def tool_check(self, n, tol_len=0.05, tol_d=0.05):
        """加工後再拍一次，和校刀值比較。回傳 dict(status=ok|length_changed|diameter_changed, ...)"""
        ref = self.tool_set[n]
        now = self.tool_setting(n, ref["stickout"], name=f"toolcheck_T{n}", approach=3.0)
        self.tool_set[n] = ref                                       # 基準不變
        dl = now["stickout"] - ref["stickout"]
        dd = (now["diameter"] or 0) - (ref["diameter"] or 0)
        st = "ok"
        if abs(dl) > tol_len:
            st = "broken_or_chipped" if dl < 0 else "pulled_out"     # 變短：斷刀/崩刃；變長：刀子在夾頭裡滑出來
        elif abs(dd) > tol_d:
            st = "diameter_changed"
        return dict(tool=n, status=st, d_length=round(dl, 4), d_diameter=round(dd, 4), ref=ref["stickout"], now=now["stickout"],
                    image=now["image"])

    # ------------------------------------------------------------------ 2. 探棒
    def probe_z(self, x, y, z_above, z_below=None, feed=200):
        """在工作台點 (x, y) 從 z_above 往下探（G38.2），回傳表面 z（工作台座標）"""
        z_below = z_above - 30 if z_below is None else z_below
        a = self.sb.probe_at(x, y, z_above)
        st = [{"op": "move", "Z": SAFE_Z}, {"op": "probe", "state": "down"},
              {"op": "move", "X": a["X"], "Y": a["Y"]}, {"op": "move", "Z": a["Z"]},
              {"op": "probe_move", "Z": self.sb.probe_at(x, y, z_below)["Z"], "feed": feed}]
        rep = self._plan(st, f"probe z at ({x:.1f}, {y:.1f})")
        hit = rep["steps"][-1]
        self._plan([{"op": "move", "Z": SAFE_Z}, {"op": "probe", "state": "up"}], "probe: up, retract")
        return round(hit["ball_centre"][2] - MAN["probe_ball"]["radius"], 4)

    def probe_points(self, points, z_top_guess, **kw):
        """連續探測（probe_grid.py）：一支 G-code 探完所有點，grblHAL 模擬器 + 碰撞檢查。回傳 run_probe 的 dict"""
        from probe_grid import run_probe
        r = run_probe(self.tw, points, z_top_guess, **kw)
        self.log.append(dict(what=f"probe {len(points)} points (continuous)", ok=r["ok"], time_s=r["duration_s"]))
        if not r["ok"]:
            raise RuntimeError(f"probe_points failed: {r['path']['crashes'][:1] or r['path']['out_of_travel'][:1] or r['controller']}")
        return r

    def panorama_fly(self, x0, y0, x1, y1, z_focus, name="panorama", **kw):
        """飛拍全景（fly_capture.py）：不停車，M62/M63 觸發，預設 60 mm/s。回傳與 panorama 相容的 dict"""
        from fly_capture import run_fly
        r = run_fly(self.tw, (x0, y0, x1, y1), z_focus, self.out, name=name, **kw)
        self.log.append(dict(what=f"panorama fly ({r['images']} shots, {r['speed']:.0f} mm/s)", ok=r["ok"], time_s=r["duration_s"]))
        if not r["ok"]:
            raise RuntimeError(f"panorama_fly failed: {r['path']['crashes'][:1] or r['path']['out_of_travel'][:1] or r['controller']}")
        return r

    # ------------------------------------------------------------------ 3. 全景（停車拍，舊）
    def panorama(self, x0, y0, x1, y1, z_focus, mm_per_px=0.05, overlap=0.1, name="panorama"):
        """俯視相機蛇行掃描 [x0, x1] × [y0, y1]（工作台座標），依機台座標拼接，找毛坯矩形與夾具。"""
        sx, sy = FIELD_H * (1 - overlap), FIELD_W * (1 - overlap)
        nx = max(1, int(math.ceil((x1 - x0 - FIELD_H) / sx)) + 1); ny = max(1, int(math.ceil((y1 - y0 - FIELD_W) / sy)) + 1)
        h, w = int(round(FIELD_W / mm_per_px)), int(round(FIELD_H / mm_per_px))
        W = int(round((x1 - x0) / mm_per_px)); H = int(round((y1 - y0) / mm_per_px))
        mosaic = np.zeros((H, W, 3), np.uint8)
        r = self._renderer(h, w)
        opt = mujoco.MjvOption(); opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[1] = opt.geomgroup[2] = 1; opt.sitegroup[:] = 0
        self._plan([{"op": "move", "Z": SAFE_Z}], "panorama: up")
        n_img = 0
        for j in range(ny):
            cy = y0 + FIELD_W / 2 + min(j * sy, max(0.0, y1 - y0 - FIELD_W))
            cols = range(nx) if j % 2 == 0 else range(nx - 1, -1, -1)
            for i in cols:
                cx = x0 + FIELD_H / 2 + min(i * sx, max(0.0, x1 - x0 - FIELD_H))
                ax = self.sb.camera_over(cx, cy, z_focus)
                if ax["Z"] > SAFE_Z:                                  # 焦平面最高只到台面上 30（Z +50）：高的工件只能離焦拍
                    ax["Z"] = SAFE_Z
                self._plan([{"op": "move", "X": ax["X"], "Y": ax["Y"], "Z": ax["Z"]}], f"panorama ({cx:.1f}, {cy:.1f})")
                focus_plane = self.sb.where()["camera_focus"][2]       # 拍照當下的焦平面
                mujoco.mj_forward(self.sb.m, self.sb.d)
                r.update_scene(self.sb.d, "cam", scene_option=opt)
                r.scene.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = False
                img = r.render()
                c0 = int(round((cx - FIELD_H / 2 - x0) / mm_per_px)); r0 = int(round((y1 - (cy + FIELD_W / 2)) / mm_per_px))
                hh, ww = min(h, H - r0), min(w, W - c0)
                if hh > 0 and ww > 0:
                    mosaic[r0:r0 + hh, c0:c0 + ww] = img[:hh, :ww]
                n_img += 1
        self._plan([{"op": "move", "Z": SAFE_Z}], "panorama: up")
        from PIL import Image
        path = os.path.join(self.out, name + ".png")
        Image.fromarray(mosaic).save(path)
        stock, fixtures = _find_parts(mosaic, x0, y1, mm_per_px)
        defocus = round(z_focus - focus_plane, 3)
        return dict(image=path, images=n_img, mm_per_px=mm_per_px, region=[x0, y0, x1, y1], stock=stock, fixtures=fixtures,
                    focus_plane_z=round(focus_plane, 3), defocus_mm=defocus, in_focus=abs(defocus) <= CAM["dof"] / 2)

    # ------------------------------------------------------------------ 4. 修正 G-code
    @staticmethod
    def origin_from_rect(rect, stock_min_design):
        """毛坯矩形（全景）+ 設計座標裡毛坯的最小角 → 設計原點的工作台 xy 與歪斜角"""
        c = np.array(rect["centre"]); yaw = math.radians(rect["yaw"])
        u = np.array([math.cos(yaw), math.sin(yaw)]); v = np.array([-math.sin(yaw), math.cos(yaw)])
        corner = c - rect["size"][0] / 2 * u - rect["size"][1] / 2 * v
        o = corner - stock_min_design[0] * u - stock_min_design[1] * v
        return (round(float(o[0]), 4), round(float(o[1]), 4)), rect["yaw"]

    def adjust_gcode(self, nc_in, nc_out, origin_table, stickouts, yaw=0.0, note=""):
        """量測值寫進 G-code：開頭 G10 L2 P1（G54）、每次換刀後 G43.1 Z（伸出長）、歪斜 > 0.005° 時旋轉 XY（含 I/J）"""
        lines = open(nc_in, encoding="utf-8").read().split("\n")
        g = self.tw.g54_for(origin_table)
        head = ["(setup_session: measured setup" + (" - " + note if note else "") + ")",
                f"(origin table x{origin_table[0]:.4f} y{origin_table[1]:.4f} z{origin_table[2]:.4f} yaw {yaw:.4f} deg)",
                "(stickout " + " ".join(f"T{n} {s:.4f}" for n, s in sorted(stickouts.items())) + ")",
                f"G10 L2 P1 X{g[0]:.4f} Y{g[1]:.4f} Z{g[2]:.4f}", "G54"]
        if abs(yaw) > 0.005:
            lines = rotate_xy(lines, yaw)
        out, tool = [], None
        for s in lines:
            code = re.sub(r"\(.*?\)", "", s).upper()
            m = re.search(r"T\s*(\d+)", code)
            if m:
                tool = int(m.group(1))
            out.append(s)
            if re.search(r"(?<![0-9.])M0?6(?![0-9])", code):
                if tool not in stickouts:
                    raise ValueError(f"no stickout for T{tool}")
                out.append(f"G43.1 Z{stickouts[tool]:.4f}")
        open(nc_out, "w", encoding="utf-8").write("\n".join(head + out))
        return nc_out

    # ------------------------------------------------------------------ 5. 加工
    def run(self, nc, **kw):
        """用目前軸位置當起點，控制器狀態完全由 G-code 決定（setup="program"）"""
        self._plan([{"op": "move", "Z": SAFE_Z}], "before run: up")
        return self.tw.run_gcode(nc, setup="program", start_axes=self.axes(), **kw)


# ---------------------------------------------------------------------- 影像處理
def _find_parts(img, x0, y1, mmpp):
    """全景影像 → 毛坯矩形（最大的灰色區域，最小外接矩形）與夾具（藍色區域）"""
    f = img.astype(float) / 255
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    mx, mn = f.max(axis=2), f.min(axis=2)
    sat = (mx - mn) / np.maximum(mx, 1e-6)
    grey = (sat < 0.12) & (mx > 0.35)
    blue = (b > r + 0.15) & (b > g + 0.08)
    out_stock = None
    lab, nlab = ndimage.label(ndimage.binary_opening(grey, iterations=2))
    if nlab:
        sizes = ndimage.sum(np.ones_like(lab), lab, range(1, nlab + 1))
        k = int(np.argmax(sizes)) + 1
        out_stock = _min_rect(lab == k, x0, y1, mmpp)
    fixtures = []
    lab, nlab = ndimage.label(ndimage.binary_opening(blue, iterations=2))
    for k in range(1, nlab + 1):
        m = lab == k
        if m.sum() * mmpp * mmpp < 4.0:
            continue
        rr = _min_rect(m, x0, y1, mmpp)
        if rr:
            rr["touches_edge"] = bool(m[0].any() or m[-1].any() or m[:, 0].any() or m[:, -1].any())
            fixtures.append(rr)
    return out_stock, fixtures


def _min_rect(mask, x0, y1, mmpp):
    """遮罩 → 最小面積外接矩形（工作台座標）：centre, size(長邊沿 ~X), yaw(度, −45..45), corners"""
    ii, jj = np.nonzero(mask)
    if len(ii) < 10:
        return None
    # 像素四角都算進去（邊界到像素外緣）
    xs = x0 + (jj + 0.5) * mmpp; ys = y1 - (ii + 0.5) * mmpp
    pts = np.stack([xs, ys], 1)
    edge = mask ^ ndimage.binary_erosion(mask)
    e = np.nonzero(edge[ii, jj])[0]
    P = pts[e] if len(e) > 10 else pts
    P = np.concatenate([P + [dx, dy] for dx in (-mmpp / 2, mmpp / 2) for dy in (-mmpp / 2, mmpp / 2)])
    hull = P[ConvexHull(P).vertices]
    best = None
    for k in range(len(hull)):
        d = hull[(k + 1) % len(hull)] - hull[k]
        a = math.atan2(d[1], d[0])
        c, s = math.cos(a), math.sin(a)
        R = np.array([[c, s], [-s, c]])
        q = hull @ R.T
        lo, hi = q.min(0), q.max(0)
        area = float(np.prod(hi - lo))
        if best is None or area < best[0]:
            best = (area, a, lo, hi, R)
    _, a, lo, hi, R = best
    ctr = R.T @ ((lo + hi) / 2); size = hi - lo
    yaw = math.degrees(a)
    while yaw > 45: yaw -= 90; size = size[::-1]
    while yaw <= -45: yaw += 90; size = size[::-1]
    yr = math.radians(yaw)
    u = np.array([math.cos(yr), math.sin(yr)]); v = np.array([-math.sin(yr), math.cos(yr)])
    corners = [ctr + sx * size[0] / 2 * u + sy * size[1] / 2 * v for sx, sy in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    return dict(centre=[round(float(ctr[0]), 4), round(float(ctr[1]), 4)], size=[round(float(size[0]), 4), round(float(size[1]), 4)],
                yaw=round(yaw, 4), corners=[[round(float(c[0]), 3), round(float(c[1]), 3)] for c in corners],
                area_mm2=round(float(mask.sum()) * mmpp * mmpp, 1))


# ---------------------------------------------------------------------- G-code 旋轉
_W = re.compile(r"([A-Z])\s*([-+]?\d*\.?\d+)", re.I)


def rotate_xy(lines, yaw_deg):
    """G90 程式的 XY（與 G2/G3 的 I/J）繞設計原點旋轉 yaw_deg。每個移動都寫出完整的 X、Y（旋轉後兩軸都會變）。"""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    x = y = 0.0
    out = []
    for line in lines:
        st = line.strip()
        if not st or st.startswith("(") or st.startswith(";"):
            out.append(line); continue
        code = re.sub(r"\(.*?\)", "", st.split(";")[0])
        up = code.upper()
        if re.search(r"G91(?![.0-9])", up):
            raise ValueError("rotate_xy: G91 (incremental) not supported")
        if re.search(r"G(10|28|30|53|92)(?![0-9])", up):
            out.append(line); continue
        words = _W.findall(code)
        keys = {k.upper() for k, _ in words}
        if not (keys & {"X", "Y", "I", "J"}):
            out.append(line); continue
        nx, ny = x, y
        I = J = None
        rest = []
        for k, v in words:
            K = k.upper()
            if K == "X": nx = float(v)
            elif K == "Y": ny = float(v)
            elif K == "I": I = float(v)
            elif K == "J": J = float(v)
            else: rest.append(f"{K}{v}")
        x, y = nx, ny
        rx, ry = c * x - s * y, s * x + c * y
        parts = [w for w in rest if w[0] in "GMN"] + [f"X{rx:.4f}", f"Y{ry:.4f}"] + [w for w in rest if w[0] not in "GMN"]
        if I is not None or J is not None:
            I = I or 0.0; J = J or 0.0
            parts += [f"I{c * I - s * J:.4f}", f"J{s * I + c * J:.4f}"]
        out.append(" ".join(parts))
    return out

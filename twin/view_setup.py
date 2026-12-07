"""
view_setup.py — 用 MuJoCo 互動視窗播放「上機量測流程」：稜鏡校刀 → 探棒連續探測 → 相機飛拍全景

    python twin/view_setup.py [--speed 1] [--record] [--grid 5] [--probe | --fly]

- 情境與 demo_setup_case01.py 相同（毛坯偏移 (+2.37, −1.84)、歪 0.6°、墊 2 mm；T1 伸出 41.27、T2 33.60）。
- 第一次執行會先「錄製」：實際跑 SetupSession（grblHAL 模擬器 + 碰撞檢查 + 相機影像），把每個機台姿勢
  （X/Y/Z、探棒 P、稜鏡蓋 C、目前刀具）與拍到的影像存到 twin/out/view_setup/record.pkl。之後直接播放；--record 重錄。
- 播放：主軸頭、探棒、稜鏡蓋照錄到的姿勢移動；拍照時右上角顯示相機畫面，左上角顯示目前步驟與量到的數值。
- 探棒：整面 N×N 網格（--grid，預設 5×5），一支 G-code 探完，量頂面平均、傾斜、平面度。
- --probe 只播探棒段（放慢，標出每次接觸點與高度）；--fly 只播飛拍段（每拍一張留下視野框）。
- 操作：滑鼠拖曳旋轉、右鍵平移、滾輪縮放；空白鍵 暫停/繼續；+/- 調速；R 重播；C 切換「跟隨」視角。
"""
import argparse
import math
import os
import pickle
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, os.path.join(HERE, "..", "claude_case01"))
os.environ["MUJOCO_GL"] = "glfw"

import numpy as np                                  # noqa: E402
import mujoco                                       # noqa: E402
from PIL import Image                               # noqa: E402
from cnc_twin import CNCTwin                        # noqa: E402
from setup_session import SetupSession              # noqa: E402
import case_geom                                    # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--tag", default="v7s")
ap.add_argument("--speed", type=float, default=1.0, help="播放倍速（1 = 依機台速度）")
ap.add_argument("--record", action="store_true", help="重新錄製")
ap.add_argument("--record-only", action="store_true", help="只錄製，不開視窗")
ap.add_argument("--warp", type=float, default=0.0,
                help="毛坯頂面翹曲（mm）：中間鼓起這麼多 + X 方向一半的斜度；>0 時另存 record_warp.pkl")
ap.add_argument("--grid", type=int, default=5, help="錄製時探棒整面網格 N×N（預設 5×5）")
ap.add_argument("--probe", action="store_true", help="只播「探棒連續探測」這一段，放慢並標出每次接觸點與高度")
ap.add_argument("--fly", action="store_true", help="只播「相機飛拍全景」這一段，每拍一張在毛坯上留下相機視野框")
a = ap.parse_args()
OUT = os.path.join(HERE, "out", "view_setup")
REC = os.path.join(OUT, "record_warp.pkl" if a.warp > 0 else "record.pkl")
G = case_geom.from_tag(a.tag)

STOCK_MIN = tuple(G.stock[:3])
STOCK_SIZE = tuple(G.stock[k + 3] - G.stock[k] for k in range(3))
NOMINAL_ORIGIN, NOMINAL_STICKOUT = (-40.0, -40.0, 110.0), 40.0
TRUE_ORIGIN, TRUE_YAW = (-37.63, -41.84, 112.0), 0.6
TRUE_TOOLS = {1: dict(kind="flat", d=6, flute=22, stickout=41.27), 2: dict(kind="ball", d=6, flute=22, stickout=33.60)}
INSET = (320, 270)
PROBE_CLEAR = 2.0         # 網格探測：G0 下到量到的頂面上方幾 mm（頂面高低差須小於這個值，否則 G0 會撞）
RAPID = 100.0            # G0 最高速 mm/s（grblHAL $110–$112 = 6000 mm/min）        # 相機畫面插圖 寬 × 高


def warp_heights():
    """翹曲的頂面（設計座標高度場）：中央鼓起 a.warp（四角 0），再加 X 方向 ±a.warp/2 的斜度"""
    from heightmap_sim import HeightMap
    hm = HeightMap(STOCK_MIN[0], STOCK_MIN[1], STOCK_MIN[0] + STOCK_SIZE[0], STOCK_MIN[1] + STOCK_SIZE[1],
                   STOCK_MIN[2] + STOCK_SIZE[2], 0.5)
    ny, nx = hm.H.shape
    u = STOCK_MIN[0] + (np.arange(nx) + 0.5) * 0.5; w = STOCK_MIN[1] + (np.arange(ny) + 0.5) * 0.5
    U, W = np.meshgrid(u, w)
    uc, wc = STOCK_MIN[0] + STOCK_SIZE[0] / 2, STOCK_MIN[1] + STOCK_SIZE[1] / 2
    r2 = ((U - uc) ** 2 + (W - wc) ** 2) / ((STOCK_SIZE[0] / 2) ** 2 + (STOCK_SIZE[1] / 2) ** 2)
    return hm.H + a.warp * (1 - r2) + 0.5 * a.warp * (U - uc) / (STOCK_SIZE[0] / 2)


def make_twin():
    tw = CNCTwin()
    tw.set_tools({k: dict(v) for k, v in TRUE_TOOLS.items()})
    tw.set_stock(size=STOCK_SIZE, work_min=STOCK_MIN, work_origin_table=TRUE_ORIGIN, yaw=TRUE_YAW,
                 heights=warp_heights() if a.warp > 0 else None)
    for nm, cx, cy in (("clamp_w", -16, 40), ("clamp_e", 96, 40), ("clamp_s", 40, -16), ("clamp_n", 40, 96)):
        sx, sy = (12, 30) if nm in ("clamp_w", "clamp_e") else (30, 12)
        tw.add_fixture(nm, size=(sx, sy, 12), centre_work=(cx, cy))
    return tw


# ====================================================================== 錄製
def record():
    os.makedirs(OUT, exist_ok=True)
    tw = make_twin()
    tw._build()
    sb = tw.sb
    rec = dict(poses=[], shots=[], steps=[], results=[])
    # 每個姿勢記 (X, Y, Z, P, C, 刀, 步驟, 機台時間 s)。
    #   grblHAL 跑的 G-code（探棒、飛拍）：直接用控制器回報的時間，每 0.02 s 取一個姿勢 → G0 快、G1/G38.2 慢都照實際。
    #   其他（稜鏡校刀用的沙盒移動）：XYZ 依 G0 最高速 100 mm/s 計時，探棒 P、稜鏡蓋 C 每秒 40。
    cur = dict(step="開始", t=0.0, suppress=False, g=None, pending=[])
    orig_set = sb._set

    def add_pose(ax, t):
        rec["poses"].append((ax.get("X", 0.0), ax.get("Y", 0.0), ax.get("Z", 0.0), ax.get("P", 0.0), ax.get("C", 0.0),
                             tw._active or 0, cur["step"], t))

    def rec_set(ax):
        orig_set(ax)
        if cur["suppress"]:
            return
        a_ = dict(sb.axes)
        if rec["poses"]:
            q = rec["poses"][-1]
            cur["t"] += (math.dist(q[:3], (a_.get("X", 0.0), a_.get("Y", 0.0), a_.get("Z", 0.0))) / RAPID
                         + (abs(q[3] - a_.get("P", 0.0)) + abs(q[4] - a_.get("C", 0.0))) / 40.0)
        add_pose(a_, cur["t"])
    sb._set = rec_set

    orig_render = mujoco.Renderer.render

    def rec_render(self, *args, **kw):
        img = orig_render(self, *args, **kw)
        if not getattr(self, "_segmentation_rendering", False) and img.ndim == 3 and img.shape[2] == 3:
            im = np.asarray(Image.fromarray(np.ascontiguousarray(img)).resize(INSET))
            if cur["suppress"]:
                cur["pending"].append(im)                       # 飛拍：之後依觸發時間放進時間軸
            else:
                rec["shots"].append((max(0, len(rec["poses"]) - 1), im, cur["step"]))
                cur["t"] += 0.1                                 # 稜鏡校刀：拍照停一下
        return img
    mujoco.Renderer.render = rec_render

    import grblhal_runner, probe_grid, fly_capture       # noqa: E401
    from machine_path import PROBE_STROKE, axes_of
    orig_run_gcode = grblhal_runner.run_gcode

    def rec_run_gcode(*args, **kw):
        cur["g"] = orig_run_gcode(*args, **kw)
        return cur["g"]
    grblhal_runner.run_gcode = rec_run_gcode

    def timed(fn, cam_port=None, probe_port=None):
        """包住 run_probe / run_fly：執行期間不記 _set，結束後用 grblHAL 的時間軸重新取樣"""
        def wrap(*args, **kw):
            cur["suppress"], cur["pending"] = True, []
            try:
                r = fn(*args, **kw)
            finally:
                cur["suppress"] = False
            g = cur["g"]
            t, M = np.asarray(g["t"], float), np.asarray(g["machine"], float)
            tq = np.arange(t[0], t[-1], 0.02).tolist() + [t[-1]]
            seg = [(d["t"], d["t"] + (d["pulse_ms"] / 1000 if d["pulse_ms"] is not None else 1e9))
                   for d in g["triggers"] if probe_port is not None and d["port"] == probe_port]
            n0, t0 = len(rec["poses"]), cur["t"]
            for tk in tq:
                ax = axes_of([np.interp(tk, t, M[:, i]) for i in range(3)])
                p = 0.0
                for a0, b0 in seg:                              # 探棒放下 / 收回各用 0.6 s（G4 等待）動畫
                    if a0 <= tk:
                        p = PROBE_STROKE * min(1.0, (tk - a0) / 0.6) if tk < b0 else PROBE_STROKE * max(0.0, 1 - (tk - b0) / 0.6)
                add_pose(dict(ax, P=p, C=sb.axes.get("C", 0.0)), t0 + tk - t[0])
            cur["t"] = t0 + t[-1] - t[0]
            if probe_port is not None:                          # 探棒接觸：grblHAL [PRB:...] 位置 → 軌跡上的時間 → 姿勢
                from machine_path import ball_point, BALL
                run_no = cur.setdefault("probe_runs", 0); cur["probe_runs"] += 1
                k_from = 0
                for h, hit in enumerate(g["probes"]):
                    dd = np.linalg.norm(M[k_from:] - np.asarray(hit["pos"], float), axis=1)
                    near = np.nonzero(dd < 0.02)[0]
                    kk = k_from + int(near[0] if len(near) else np.argmin(dd))
                    k_from = kk + 1
                    i_pose = min(n0 + int(np.searchsorted(tq, t[kk])), len(rec["poses"]) - 1)
                    zs = ball_point(axes_of(hit["pos"]))[2] - BALL["radius"]
                    name = "C" if run_no == 0 else f"P{h // 2 + 1}"     # 第一次探測 = 中央種子點
                    rec.setdefault("contacts", []).append((i_pose, round(zs, 4), h % 2, name))
            if cam_port is not None and cur["pending"]:        # 每個觸發 → 對應影像（曝光取樣多張時取第一張）
                trig = [d["t"] for d in g["triggers"] if d["port"] == cam_port]
                per = max(1, len(cur["pending"]) // max(1, len(trig)))
                for k, tt in enumerate(trig):
                    if k * per < len(cur["pending"]):
                        i = n0 + int(np.searchsorted(tq, tt))
                        rec["shots"].append((min(i, len(rec["poses"]) - 1), cur["pending"][k * per], cur["step"]))
            orig_set(dict(sb.axes))
            return r
        return wrap
    probe_grid.run_probe = timed(probe_grid.run_probe, probe_port=probe_grid.PROBE_PORT)
    fly_capture.run_fly = timed(fly_capture.run_fly, cam_port=fly_capture.CAM_PORT)

    def step(name):
        cur["step"] = name
        rec["steps"].append((len(rec["poses"]), name))
        print("錄製:", name)

    ses = SetupSession(tw, OUT)
    ts = {}
    for n in sorted(TRUE_TOOLS):
        step(f"1. Tool setting T{n} (camera through prism)")
        ts[n] = ses.tool_setting(n, NOMINAL_STICKOUT)
        rec["results"].append((len(rec["poses"]), f"T{n} stickout {ts[n]['stickout']:.3f} mm (true {TRUE_TOOLS[n]['stickout']})"))
    ox, oy, oz = NOMINAL_ORIGIN
    # 整面網格 N×N（蛇行），離名目毛坯邊 6 mm（擺放誤差 ~3 mm + 歪斜 0.6° 仍在毛坯上）
    gx = np.linspace(ox + STOCK_MIN[0] + 6, ox + STOCK_MIN[0] + STOCK_SIZE[0] - 6, a.grid)
    gy = np.linspace(oy + STOCK_MIN[1] + 6, oy + STOCK_MIN[1] + STOCK_SIZE[1] - 6, a.grid)
    pts = [(float(x), float(y)) for j, y in enumerate(gy) for x in (gx if j % 2 == 0 else gx[::-1])]
    step(f"2. Probe grid {a.grid}x{a.grid} = {len(pts)} points (G38.2, one program)")
    # 先在中央探一點（只知道名目高度：從預估 +6 mm 上方慢慢找），得到真實頂面；
    # 網格就用 G0 快速下到「量到的頂面 + 2 mm」再 G38.2，慢探前只退 0.5 mm → 每點少爬約 8 mm 的 F300
    cx0, cy0 = ox + STOCK_MIN[0] + STOCK_SIZE[0] / 2, oy + STOCK_MIN[1] + STOCK_SIZE[1] / 2
    z_seed = ses.probe_points([(cx0, cy0)], z_top_guess=oz + STOCK_SIZE[2] + 6)["points"][0]["z"]
    pr = ses.probe_points(pts, z_top_guess=z_seed, clear=PROBE_CLEAR, back=0.5)
    xyz = np.array([(p["table"][0], p["table"][1], p["z"]) for p in pr["points"]], float)
    A = np.c_[np.ones(len(xyz)), xyz[:, 0], xyz[:, 1]]
    c0, cx_, cy_ = np.linalg.lstsq(A, xyz[:, 2], rcond=None)[0]                 # 平面 z = c0 + cx·x + cy·y
    top = float(np.mean(xyz[:, 2]))
    flat = float(np.ptp(xyz[:, 2] - A @ [c0, cx_, cy_]))
    from machine_path import surface_z
    truth = surface_z(tw, xyz[:, 0], xyz[:, 1])                                # twin 的真實表面（同一點）
    err = xyz[:, 2] - truth
    rec["probe"] = dict(points=xyz.tolist(), plane=[c0, cx_, cy_], duration_s=pr["duration_s"], truth=truth.tolist())
    rec["results"].append((len(rec["poses"]),
                           f"Top mean {top:.3f} (flat true {TRUE_ORIGIN[2] + STOCK_MIN[2] + STOCK_SIZE[2]:.3f})  "
                           f"range {np.ptp(xyz[:, 2]):.3f}\nTilt X {math.degrees(math.atan(cx_)):.3f} deg  "
                           f"Y {math.degrees(math.atan(cy_)):.3f} deg  flatness {flat:.3f} mm  probing {pr['duration_s']:.0f} s\n"
                           f"vs true surface: max error {np.abs(err).max():.4f} mm (true range {np.ptp(truth):.3f})"))
    print("各點 量測 / 真實：", " ".join(f"{m_:.3f}/{t_:.3f}" for m_, t_ in zip(xyz[:, 2], truth)))
    print(f"與真實表面最大誤差 {np.abs(err).max():.4f}")
    print(f"探測 {len(pts)} 點：平均 {top:.3f}、高低差 {np.ptp(xyz[:, 2]):.4f}、平面度 {flat:.4f}、{pr['duration_s']:.1f} s")
    x0, y0 = ox + STOCK_MIN[0] - 10, oy + STOCK_MIN[1] - 10
    step("3. Fly-capture panorama (60 mm/s non-stop, M62/M63 trigger)")
    pano = ses.panorama_fly(x0, y0, x0 + STOCK_SIZE[0] + 20, y0 + STOCK_SIZE[1] + 20, z_focus=top)
    (oxm, oym), yaw_m = ses.origin_from_rect(pano["stock"], STOCK_MIN)
    rec["results"].append((len(rec["poses"]), f"Origin ({oxm:.3f}, {oym:.3f}) (true {TRUE_ORIGIN[0]}, {TRUE_ORIGIN[1]})  yaw {yaw_m:.3f} deg (true {TRUE_YAW})"))
    step("Done: offsets into G-code (G10 L2, G43.1, XY rotation)")
    sb._set({"Z": sb.axes["Z"]})
    mujoco.Renderer.render = orig_render
    grblhal_runner.run_gcode = orig_run_gcode
    rec["version"] = 3
    rec["panorama"] = os.path.join(OUT, "panorama.png")
    rec["model"] = dict(tag=a.tag)
    pickle.dump(rec, open(REC, "wb"))
    print(f"錄好 {len(rec['poses'])} 個姿勢、{len(rec['shots'])} 張影像")
    return rec


rec = pickle.load(open(REC, "rb")) if os.path.exists(REC) and not (a.record or a.record_only) else None
if rec is None or rec.get("version", 1) < 3:        # 舊格式（沒有機台時間）→ 重錄
    rec = record()
if a.record_only:
    sys.exit(0)

# ====================================================================== 播放
import mujoco.viewer                                # noqa: E402

if a.fly or a.probe:                                # 只留一段：飛拍 = 步驟 3 到結尾；探棒 = 步驟 2 到步驟 3
    k0 = next(k for k, nm in rec["steps"] if nm.startswith("3." if a.fly else "2."))
    k1 = len(rec["poses"]) if a.fly else next(k for k, nm in rec["steps"] if nm.startswith("3."))
    rec = dict(rec, k0=k0, poses=rec["poses"][k0:k1],
               shots=[(i - k0, img, s) for i, img, s in rec["shots"] if k0 <= i < k1],
               results=[(max(0, k - k0), r) for k, r in rec["results"] if k0 <= k <= k1])

tw = make_twin()
tw.edges = True                                     # 描邊（CAD 真實邊界，E 切換）
tw._build()
m, d, sb = tw.sb.m, tw.sb.d, tw.sb
from view_common import Jog, keep_vis_flags, hide_stand, nice_lighting, toggle_edges   # noqa: E402
hide_stand(m, d)                                    # 只畫 CNC 本體
nice_lighting(m)                                    # 陰影平滑（只影響檢視）
jog = Jog(tw)                                       # J：暫停播放、手動寸動
P = np.array([p[:5] for p in rec["poses"]], float)
tool = [p[5] for p in rec["poses"]]
lab = [p[6] for p in rec["poses"]]
# 播放時間 = 錄製時的機台時間（grblHAL 回報；G0 用快速、量測段用實際進給）
T = np.array([p[7] for p in rec["poses"]], float)
T = T - T[0]
# 探棒接觸（錄製時由 grblHAL 探測回報對到姿勢）：(姿勢索引, 表面 z, 0 快探 / 1 慢探, 點名)
k_off = rec.get("k0", 0)
contacts = {}
for i_, zs, slow, nm in rec.get("contacts", []):
    if 0 <= i_ - k_off < len(P):
        contacts.setdefault(i_ - k_off, []).append((zs, slow, nm))
shot_at = {}
for i, img, s in rec["shots"]:
    shot_at.setdefault(i, []).append(img)
results = rec["results"]
if a.probe:
    print(f"探棒接觸 {sum(map(len, contacts.values()))} 次")
print(f"{len(P)} 個姿勢，播放約 {T[-1] / a.speed:.0f} s；空白鍵 暫停、+/- 調速、R 重播、C 跟隨刀尖、E 描邊、J 手動寸動")

state = dict(paused=False, speed=a.speed, reset=False, follow=False)
CAM_ID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "cam")
FOV = (16.8, 14.0)                                  # 俯視相機視野 X × Y（mm）
footprints = []                                     # 已拍位置（世界座標 m）
touches = []                                        # 探棒接觸：(球底位置 世界 m, 表面 z, 慢探?, 點名)
SITE_BALL = m.site("probe_ball").id
BALL_R = __import__("machine_path").BALL["radius"]


def draw_footprints(scn):
    scn.ngeom = 0
    last_slow = max((k for k, t_ in enumerate(touches) if t_[2]), default=-1)
    for k, ((x, y, zb), zs, slow, nm) in enumerate(touches):
        g = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_SPHERE, np.array([0.0012 if slow else 0.0008, 0, 0]),
                            np.array([x, y, zb]), np.eye(3).ravel(),
                            np.array([1, 0.1, 0.1, 1] if slow else [1, 0.6, 0.1, 0.8], np.float32))
        if k == last_slow:                              # 只標最新一點，避免字疊在一起
            g.label = f"{nm}  z = {zs:.3f}"
        scn.ngeom += 1
    for k, (x, y, z) in enumerate(footprints[-scn.maxgeom:]):
        g = scn.geoms[scn.ngeom]
        rgba = np.array([0.1, 0.8, 1.0, 0.35] if k < len(footprints) - 1 else [1.0, 0.9, 0.1, 0.7], np.float32)
        mujoco.mjv_initGeom(g, mujoco.mjtGeom.mjGEOM_BOX, np.array([FOV[0] / 2000, FOV[1] / 2000, 0.0002]),
                            np.array([x, y, z]), np.eye(3).ravel(), rgba)
        scn.ngeom += 1


def on_key(key):
    if jog.key(key):                                # J 切換寸動；寸動中方向鍵、[ ]、Home 給寸動
        return
    if key == 32:
        state["paused"] = not state["paused"]
    elif key in (61, 334):
        state["speed"] *= 1.5
    elif key in (45, 333):
        state["speed"] /= 1.5
    elif key == 82:
        state["reset"] = True
    elif key == 67:
        state["follow"] = not state["follow"]
    elif key == 69:                                 # E：描邊 開 / 關
        toggle_edges(m)


def pose(i):
    x, y, z, p, c = P[i]
    if tool[i] and tool[i] != tw._active:
        tw._activate(tool[i])
    sb._set({"X": x, "Y": y, "Z": z, "P": p, "C": c})
    mujoco.mj_forward(m, d)


with mujoco.viewer.launch_passive(m, d, key_callback=on_key) as v:
    v.opt.geomgroup[3] = 0
    v.cam.lookat[:] = [-0.06, 0.02, 0.15]
    v.cam.distance = 0.75; v.cam.azimuth = 135; v.cam.elevation = -30
    if a.probe:
        with v.lock():
            pose(min(contacts) if contacts else 0)
        v.cam.lookat[:] = d.site_xpos[SITE_BALL] + np.array([0.01, 0.01, 0])
        v.cam.distance = 0.20; v.cam.azimuth = 140; v.cam.elevation = -20
        with v.lock():
            pose(0)
    if a.fly:
        with v.lock():
            pose(0)
        top_z = (TRUE_ORIGIN[2] + STOCK_MIN[2] + STOCK_SIZE[2]) / 1000
        v.cam.lookat[:] = [d.cam_xpos[CAM_ID][0], d.cam_xpos[CAM_ID][1] + 0.03, top_z]
        v.cam.distance = 0.35; v.cam.azimuth = 150; v.cam.elevation = -40
    t_play, i, last = 0.0, 0, time.time()
    shot_img, shot_until, n_shots = None, 0.0, 0
    jog_on = False
    while v.is_running():
        now = time.time(); wdt = now - last; last = now
        if jog.active:                              # 手動寸動：播放暫停
            with v.lock():
                texts = jog.update(tool[i] or tw._active or 1)
            try:
                v.set_texts(texts); v.clear_images()
            except Exception:
                pass
            jog_on = True
            keep_vis_flags(v)
            v.sync(); time.sleep(1 / 60)
            continue
        if jog_on:                  # 離開寸動：回到播放位置
            jog_on = False
            with v.lock():
                pose(i)
        if state["reset"]:
            t_play, i, n_shots, shot_img = 0.0, 0, 0, None; state["reset"] = False; footprints.clear(); touches.clear()
        if not state["paused"] and i < len(P) - 1:
            t_play += wdt * state["speed"]
            j = int(np.searchsorted(T, t_play))
            j = min(j, len(P) - 1)
            for k in range(i + 1, j + 1):
                if k - 1 in shot_at:
                    shot_img = shot_at[k - 1][-1]; n_shots += len(shot_at[k - 1]); shot_until = now + 1.2
            new_shots = [k - 1 for k in range(i + 1, j + 1) if k - 1 in shot_at]
            new_touch = [k for k in range(i + 1, j + 1) if k in contacts]
            i = j
            with v.lock():
                for k in new_shots:                 # 拍照當下相機的位置 → 毛坯頂面上的視野框
                    pose(k)
                    cx, cy = d.cam_xpos[CAM_ID][:2]
                    footprints.append((cx, cy, (TRUE_ORIGIN[2] + STOCK_MIN[2] + STOCK_SIZE[2]) / 1000 + 0.0003))
                for k in new_touch:                 # 接觸當下球底（球心 − 半徑）
                    pose(k)
                    bx, by, bz = d.site_xpos[SITE_BALL]
                    for zs, slow, nm in contacts[k]:
                        touches.append(((bx, by, bz - BALL_R / 1000), zs, slow, nm))
                pose(i)
                if True:
                    draw_footprints(v.user_scn)
        if state["follow"]:
            tip = (d.cam_xpos[CAM_ID] if a.fly else d.site_xpos[SITE_BALL] if a.probe
                   else d.geom_xpos[tw._gid[f"T{tw._active or 1}_flute"]])
            v.cam.lookat[:] = tip; v.cam.distance = 0.22
        info = [r for (k, r) in results if k <= i]
        txt1 = lab[i] + (f"\nshots: {n_shots}" if n_shots else "")
        if a.probe and touches:
            txt1 += "\n" + "\n".join(f"{nm} {'slow' if slow else 'fast'}  z = {zs:.3f}"
                                     for _, zs, slow, nm in touches[-6:])
        txt2 = "\n".join(info[-3:]) if info else ""
        try:
            v.set_texts([(mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, txt1, ""),
                         (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, txt2, "")])
            if shot_img is not None and now < shot_until:
                vp = v.viewport
                if vp is not None:
                    rect = mujoco.MjrRect(vp.width - INSET[0] - 10, vp.height - INSET[1] - 10, INSET[0], INSET[1])
                    v.set_images((rect, shot_img))
            else:
                v.clear_images()
        except Exception:
            pass
        keep_vis_flags(v)
        v.sync()
        time.sleep(1 / 60)

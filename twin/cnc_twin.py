"""
cnc_twin.py — v14 CNC 虛擬機台（MuJoCo）：讓 AI agent 自己把整個加工過程演練一遍

    from cnc_twin import CNCTwin
    tw = CNCTwin()                                             # 載入 CNC-DESIGN 的 v14 機台（sandbox/cnc_sandbox.py）
    tw.set_tools({1: dict(kind="flat", d=6, flute=20, stickout=32), 2: dict(kind="ball", d=6, flute=16, stickout=32)})
    tw.set_stock(size=(82, 82, 36), work_min=(-1, -1, 0), work_origin_table=(-40, -40, 110))
    tw.add_fixture("jaw_left", size=(15, 100, 30), centre_work=(-12, 40))  # 虎鉗鉗口、壓板、治具（工件座標）
    rep = tw.run_gcode("job.nc", video="run.mp4")              # grblHAL 模擬器驅動，逐點檢查碰撞、切削毛坯
    rep["ok"], rep["crashes"], rep["controller"]["errors"], rep["duration_s"]

組成（誰負責什麼）
  grblHAL 模擬器（grblhal_runner）：控制器收不收、實際怎麼走（加減速）、多久
  CNC-DESIGN sandbox：v14 機台模型（X/Y/Z 軸、主軸、ER11、相機、探針、噴嘴、稜鏡座）與碰撞分側
  本檔：毛坯高度場（MuJoCo hfield，跟著切削更新）、刀具幾何（每把刀的刃長／伸出長）、夾具、工件座標 ↔ 機台軸、
        碰撞分類、行程檢查、影片

碰撞分類（每移動 check_step mm 檢查一次）
  刀刃 vs 毛坯     → 切削（正常，不報）
  刀刃 vs 夾具     → fixture_hit（刀子切到夾具）
  其他工具頭零件（刀桿、ER11 螺帽、主軸、相機、噴嘴、探針…）vs 毛坯／夾具／工作台／稜鏡座 → crash
  距離 < 0.5 mm 但沒撞 → clearance 警告
  軸位置超出行程 → out_of_travel

座標
  工件座標（G-code，G54）= 模擬器輸出的位置；work_origin_table = 工件座標原點在工作台座標（Y = 0 時的機台座標）的位置。
  機台軸 = sandbox.tool_at(工作台點)，刀尖原點高度依刀具伸出長調整（模型刀具伸出 19.5 mm，ER11 螺帽底 z 174.5）。

限制：運動學（不算慣性、切削力）；毛坯高度場只是碰撞與可視化用（0.5 mm），過切／殘料的正式判定是 Stage 3。
     網格碰撞用凸包（凹的夾具請拆成多個方塊）。機台網格含廠商模型，僅限專案內部使用。
"""
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from twin_paths import DESIGN_ROOT              # noqa: E402  平台預設（Windows: glfw / 同層 CNC DESIGN）
sys.path.insert(0, os.path.join(DESIGN_ROOT, "sandbox"))

import mujoco                                              # noqa: E402
from cnc_sandbox import CNCSandbox, RANGE, MAN             # noqa: E402
from heightmap_sim import HeightMap, Tool                  # noqa: E402
from grblhal_runner import run_gcode as grbl_run, V14_SETTINGS   # noqa: E402

NUT_BOTTOM_Z = 174.5            # ER11 螺帽底（工作台座標，Z 軸在原點）
SPINDLE_XY = (32.5, -20.0)      # 主軸中心（工作台座標）
MODEL_TOOL = "Tool_D5"          # CAD 裡的刀具（不參與碰撞，改用 set_tools 的刀）
# 稜鏡座的精確方塊（工作台座標 x0, x1, y0, y1, z0, z1）：MX -195、MY 228、台面 110、底板頂 118、T 槽 SX -130、汽缸軸 XC -217
MIRROR_BRACKET_BOXES = [
    (-200.5, -115.0, 178.0, 219.0, 110.0, 118.0),   # 底板前段（汽缸槽右邊）
    (-209.0, -200.5, 208.5, 219.0, 110.0, 118.0),   # 底板前段（汽缸槽後面）
    (-209.0, -115.0, 237.0, 246.0, 110.0, 118.0),   # 底板後段
    (-130.0, -115.0, 219.0, 237.0, 110.0, 118.0),   # 光路槽右端（校刀時刀尖就在這上面）
    (-209.0, -205.0, 219.0, 237.0, 110.0, 118.0),   # 稜鏡窗左邊
    (-233.5, -200.5, 144.5, 150.5, 110.0, 135.0),   # 汽缸端板
    (-209.0, -205.0, 216.0, 240.0, 118.0, 127.0),   # 靠邊（稜鏡左面靠在這裡）
]


class CNCTwin:
    def __init__(self, settings=None, check_step=0.5, margin=0.5):
        self.sb = CNCSandbox(image_size=(480, 640))
        self.settings = dict(settings or V14_SETTINGS)
        self.check_step = check_step
        self.margin = margin
        self.tools = {}
        self.stock = None
        self.fixtures = []
        self.work_origin = (0.0, 0.0, MAN["table_top"]["z"][1])
        self.yaw = 0.0
        self._built = False

    # ------------------------------------------------------------------ 設定
    def set_tools(self, tools):
        """{刀號: dict(kind='flat'|'ball'|'bull', d=直徑, flute=刃長, stickout=伸出 ER11 螺帽的長度（真實值）, corner_r=,
        break_at_line=, break_loss=)}：break_* = 故障注入，跑到該 G-code 行時刀子斷掉 break_loss mm（之後變成平底）"""
        self.tools = {int(k): dict(v) for k, v in tools.items()}
        self._built = False

    def set_stock(self, size, work_min=(0.0, 0.0, 0.0), work_origin_table=None, res=0.5, heights=None, yaw=0.0):
        """毛坯（真實狀態）：設計座標下 [work_min, work_min + size] 的方塊（或給 heights：同範圍的高度場陣列，例如粗銑後的在製毛坯）。
        work_origin_table：設計座標原點實際在工作台座標的位置 (x, y, z)，z 通常 = 工作台面 110；yaw：毛坯實際歪斜角（度）。
        這是「真相」：agent 要用探棒、相機量出來，寫進 G-code 的 G54；run_gcode(setup="ideal") 則直接用真相（完美對位）。"""
        self.yaw = float(yaw)
        if work_origin_table is not None:
            self.work_origin = tuple(float(v) for v in work_origin_table)
        x0, y0, z0 = work_min
        lx, ly, lz = size
        self.hm = HeightMap(x0, y0, x0 + lx, y0 + ly, z0 + lz, res)
        if heights is not None:
            self.hm.H[:] = heights
        self.stock = dict(min=(x0, y0, z0), size=(lx, ly, lz), res=res)
        self._built = False

    def add_fixture(self, name, size, centre_work, base_z_work=None, yaw=0.0):
        """方塊夾具（虎鉗鉗口、壓板、墊塊…），中心在工件座標 (x, y)，底面在工件 z（預設 = 毛坯底）。"""
        bz = (self.stock["min"][2] if self.stock else 0.0) if base_z_work is None else base_z_work
        self.fixtures.append(dict(name=name, size=tuple(size), centre=tuple(centre_work), base_z=bz, yaw=yaw))
        self._built = False

    # ------------------------------------------------------------------ 建模
    def _w2t(self, x, y, z):
        """工件座標 → 工作台座標"""
        ox, oy, oz = self.work_origin
        return (ox + x, oy + y, oz + z)

    # 座標：控制器機械座標（grblHAL MPos）= sandbox 軸 X、−Y、Z（Y 軸動的是工作台：台子往 +Y = 刀相對工件往 −Y）
    @staticmethod
    def axes_of_machine(m):
        return {"X": float(m[0]), "Y": -float(m[1]), "Z": float(m[2])}

    @staticmethod
    def machine_of_axes(ax):
        return (ax["X"], -ax["Y"], ax["Z"])

    def stickout(self, n):
        """刀 n 目前的真實伸出長（斷刀後變短）"""
        t = self.tools[n]
        return t["stickout"] - t.get("_lost", 0.0)

    def tip_table(self, ax, n):
        """機台軸 → 刀尖的工作台座標（真實刀長）"""
        return (ax["X"] + SPINDLE_XY[0], SPINDLE_XY[1] - ax["Y"], ax["Z"] + NUT_BOTTOM_Z - self.stickout(n))

    def stock_to_table(self, p):
        """設計（毛坯）座標 → 工作台座標（真實位置 + 歪斜）"""
        c, s_ = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        ox, oy, oz = self.work_origin
        return (ox + c * p[0] - s_ * p[1], oy + s_ * p[0] + c * p[1], oz + p[2])

    def table_to_stock(self, p):
        c, s_ = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        ox, oy, oz = self.work_origin
        dx, dy = p[0] - ox, p[1] - oy
        return (c * dx + s_ * dy, -s_ * dx + c * dy, p[2] - oz)

    @staticmethod
    def g54_for(origin_table):
        """設計原點在工作台座標 (x, y, z) → G10 L2 P1 的機械座標值（刀長補正 = 伸出長，G43.1 Z+伸出長）"""
        ox, oy, oz = origin_table
        return (ox - SPINDLE_XY[0], oy - SPINDLE_XY[1], oz - NUT_BOTTOM_Z)

    def ideal_setup(self):
        """完美對位（直接用真相）：preamble 與每把刀的 G43.1 值"""
        g = self.g54_for(self.work_origin)
        return [f"G10 L2 P1 X{g[0]:.4f} Y{g[1]:.4f} Z{g[2]:.4f}", "G54"], {n: t["stickout"] for n, t in self.tools.items()}

    def _set_tool_geom(self, n):
        """依目前（可能斷掉後）的伸出長更新刀 n 的 MuJoCo 幾何"""
        m = self.sb.m; t = self.tools[n]
        r = t["d"] / 2; L = t["stickout"]; lost = t.get("_lost", 0.0); fl = max(0.2, min(t["flute"], L) - lost)
        tip = NUT_BOTTOM_Z - L + lost
        g = self._gid[f"T{n}_flute"]
        if t["kind"] == "ball" and lost <= 0:
            return
        m.geom_type[g] = mujoco.mjtGeom.mjGEOM_CYLINDER
        m.geom_size[g][:2] = [r / 1000, fl / 2000]
        m.geom_pos[g][2] = (tip + fl / 2) / 1000
        m.geom_rbound[g] = math.hypot(r, fl / 2) / 1000

    def _build(self):
        sb = self.sb
        spec = sb.spec
        # 夾具
        for f in self.fixtures:
            cx, cy, cz = self._w2t(f["centre"][0], f["centre"][1], f["base_z"])
            g = spec.body("table").add_geom()
            g.name = "FIX_" + f["name"]; g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.size = [f["size"][0] / 2000, f["size"][1] / 2000, f["size"][2] / 2000]
            g.pos = [cx / 1000, cy / 1000, (cz + f["size"][2] / 2) / 1000]
            q = np.zeros(4); mujoco.mju_axisAngle2Quat(q, np.array([0, 0, 1.0]), math.radians(f["yaw"])); g.quat = q
            g.contype = 0; g.conaffinity = 1; g.rgba = [0.25, 0.35, 0.75, 1]
        # 毛坯高度場：MuJoCo hfield 的頂點放在格子邊界（相鄰格取最大，碰撞偏保守），範圍正好是毛坯大小
        if self.stock:
            hm = self.hm
            ny, nx = hm.H.shape
            self._zlow = self.stock["min"][2]
            self._elev = max(1e-3, float(hm.H.max() - self._zlow))
            hf = spec.add_hfield(); hf.name = "STOCK_hf"; hf.nrow = ny + 1; hf.ncol = nx + 1
            rx = nx * hm.res / 2; ry = ny * hm.res / 2
            hf.size = [rx / 1000, ry / 1000, self._elev / 1000, 0.0005]
            hf.userdata = list(self._vertex_data().ravel())
            g = spec.body("table").add_geom()
            g.name = "STOCK"; g.type = mujoco.mjtGeom.mjGEOM_HFIELD; g.hfieldname = "STOCK_hf"
            cx, cy, cz = self.stock_to_table((hm.x0 + rx, hm.y0 + ry, self._zlow))
            g.pos = [cx / 1000, cy / 1000, cz / 1000]
            q = np.zeros(4); mujoco.mju_axisAngle2Quat(q, np.array([0, 0, 1.0]), math.radians(self.yaw)); g.quat = q
            g.contype = 0; g.conaffinity = 1; g.rgba = [0.78, 0.8, 0.84, 1]
        # 刀具：每把刀一組（刃 + 刀桿），只有目前的刀參與碰撞與顯示
        head = spec.body("head")
        for n, t in self.tools.items():
            r = t["d"] / 2; L = t["stickout"]; fl = min(t["flute"], L)
            tip = NUT_BOTTOM_Z - L
            gf = head.add_geom(); gf.name = f"T{n}_flute"
            if t["kind"] == "ball":
                gf.type = mujoco.mjtGeom.mjGEOM_CAPSULE
                half = max(1e-3, (fl - r) / 2)
                gf.size = [r / 1000, half / 1000, 0]; gf.pos = [SPINDLE_XY[0] / 1000, SPINDLE_XY[1] / 1000, (tip + r + half) / 1000]
            else:
                gf.type = mujoco.mjtGeom.mjGEOM_CYLINDER
                gf.size = [r / 1000, fl / 2000, 0]; gf.pos = [SPINDLE_XY[0] / 1000, SPINDLE_XY[1] / 1000, (tip + fl / 2) / 1000]
            gs = head.add_geom(); gs.name = f"T{n}_shank"; gs.type = mujoco.mjtGeom.mjGEOM_CYLINDER
            sh = max(0.5, L - fl)
            gs.size = [t.get("shank_d", t["d"]) / 2000, sh / 2000, 0]
            gs.pos = [SPINDLE_XY[0] / 1000, SPINDLE_XY[1] / 1000, (tip + fl + sh / 2) / 1000]
            for g, col in ((gf, [0.9, 0.75, 0.2, 1]), (gs, [0.7, 0.7, 0.72, 1])):
                g.contype = 1; g.conaffinity = 0; g.margin = self.margin / 1000; g.rgba = col
        # 稜鏡座（Mirror_bracket）是凹形零件，MuJoCo 的凸包把汽缸端板和底板連成斜面，在校刀位置比實體高約 3 mm。
        # 改用 CAD（CNC-DESIGN freecad/v14/01_v14_toolhead.py）的方塊：底板（扣掉汽缸槽、稜鏡窗、光路槽）、端板、靠邊
        for k, (x0, x1, y0, y1, z0, z1) in enumerate(MIRROR_BRACKET_BOXES):
            g = spec.body("table").add_geom(); g.name = f"Mirror_bracket_box{k}"; g.type = mujoco.mjtGeom.mjGEOM_BOX
            g.size = [(x1 - x0) / 2000, (y1 - y0) / 2000, (z1 - z0) / 2000]
            g.pos = [(x0 + x1) / 2000, (y0 + y1) / 2000, (z0 + z1) / 2000]
            g.contype = 0; g.conaffinity = 1; g.group = 3; g.rgba = [1, 0, 0, 0.3]
        # 稜鏡校刀相機：相機往下看稜鏡，斜面把視線折向 +X 看刀子側面。MuJoCo 不畫反射，所以在折射後的等效位置放一顆正交相機
        # （往 +X 看，影像上 = +Z、影像右 = 工作台 −Y；視野 16.8 高（沿刀子）× 14 寬，與遠心鏡頭相同）
        if not hasattr(self, "prism_fold"):
            self.prism_fold = self._prism_fold()
        fx, fy, fz = self.prism_fold
        c = spec.body("table").add_camera(); c.name = "prism_cam"
        c.pos = [(fx + 10.5) / 1000, fy / 1000, fz / 1000]
        c.alt.type = mujoco.mjtOrientation.mjORIENTATION_XYAXES; c.alt.xyaxes = [0, -1, 0, 0, 0, 1]
        c.proj = mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC; c.fovy = MAN["camera"]["fov"][0] / 1000
        spec.visual.global_.offwidth = max(spec.visual.global_.offwidth, 1600)
        spec.visual.global_.offheight = max(spec.visual.global_.offheight, 1600)
        if getattr(self, "edges", False):                       # 互動檢視的描邊（CAD 真實邊界，fc_edges.py），見 view_common.add_edges
            from view_common import add_edges
            add_edges(spec)
        sb._compile()
        m = sb.m
        m.vis.headlight.ambient[:] = [0.38, 0.38, 0.38]; m.vis.headlight.diffuse[:] = [0.55, 0.55, 0.55]   # 所有相機同一組光
        # CAD 刀具不參與（改用上面的刀）
        gid = m.geom(MODEL_TOOL).id
        m.geom_contype[gid] = 0; m.geom_conaffinity[gid] = 0; m.geom_rgba[gid][3] = 0
        gid = m.geom("Mirror_bracket").id                       # 凸包不用，改用上面的方塊
        m.geom_contype[gid] = 0; m.geom_conaffinity[gid] = 0
        self._gid = {mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i): i for i in range(m.ngeom)}
        if getattr(self, "body_only", True):                    # 顯示只畫 CNC 本體（不畫機殼、下方支架、電箱），見 view_common.py
            from view_common import hide_stand
            hide_stand(m, sb.d)
        self._stock_gid = self._gid.get("STOCK")
        self._fix_gids = {self._gid["FIX_" + f["name"]] for f in self.fixtures}
        self._hf_adr = m.hfield_adr[m.hfield("STOCK_hf").id] if self.stock else None
        self._built = True
        self._active = None
        if self.stock:
            self._upload_stock()          # 編譯時 MuJoCo 會把高度資料正規化（全平的毛坯 → 全 0），編譯後直接寫入實際高度

    def _prism_fold(self):
        """稜鏡折射點（工作台座標）：稜鏡中心、底面上 10 mm（CNC-DESIGN 12_toolhead_check 的定義）"""
        m, d = self.sb.m, self.sb.d
        self.sb._set({"X": 0.0, "Y": 0.0, "Z": 0.0})
        g = m.geom("Tool_mirror"); mid = m.geom_dataid[g.id]
        a, n = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        v = m.mesh_vert[a:a + n] @ d.geom_xmat[g.id].reshape(3, 3).T + d.geom_xpos[g.id]
        v = v * 1000.0
        return (float((v[:, 0].min() + v[:, 0].max()) / 2), float((v[:, 1].min() + v[:, 1].max()) / 2), float(v[:, 2].min() + 10.0))

    def _activate(self, n):
        m = self.sb.m
        for k in self.tools:
            for part in ("flute", "shank"):
                g = self._gid[f"T{k}_{part}"]
                on = (k == n)
                m.geom_contype[g] = 1 if on else 0
                m.geom_rgba[g][3] = 1.0 if on else 0.0
        self._active = n

    def _vertex_data(self):
        """格子中心的高度 → 格子邊界頂點（相鄰 4 格取最大），正規化到 0~1"""
        P = np.pad(self.hm.H, 1, mode="edge")
        V = np.maximum(np.maximum(P[:-1, :-1], P[1:, :-1]), np.maximum(P[:-1, 1:], P[1:, 1:]))
        return np.clip((V - self._zlow) / self._elev, 0, 1)

    def _upload_stock(self):
        m = self.sb.m
        V = self._vertex_data()
        m.hfield_data[self._hf_adr:self._hf_adr + V.size] = V.ravel()

    def axes_for(self, xw, yw, zw, tool=None):
        """工件座標點 → 機台軸（刀尖對到該點）"""
        n = tool if tool is not None else self._active
        L = self.tools[n]["stickout"] if n in self.tools else NUT_BOTTOM_Z - MAN["tool_tip"][2]
        x, y, z = self._w2t(xw, yw, zw)
        return {"X": x - SPINDLE_XY[0], "Y": SPINDLE_XY[1] - y, "Z": z - (NUT_BOTTOM_Z - L)}

    # ------------------------------------------------------------------ 碰撞分類
    def _classify(self):
        sb = self.sb
        crash, fix, warn = [], [], []
        flute = self._gid.get(f"T{self._active}_flute")
        for i in range(sb.d.ncon):
            c = sb.d.contact[i]
            a, b = (c.geom1, c.geom2) if c.geom1 in sb.head_side else (c.geom2, c.geom1)
            if sb.m.geom_contype[a] == 0:                     # 未啟用的刀
                continue
            dist = c.dist * 1000
            if a == flute and b == self._stock_gid:
                continue                                      # 切削
            item = (sb._name(a), sb._name(b), round(dist, 3), [round(v, 2) for v in sb._table(c.pos * 1000)])
            if dist < 0:
                (fix if (a == flute and b in self._fix_gids) else crash).append(item)
            else:
                warn.append(item)
        return crash, fix, warn

    # ------------------------------------------------------------------ 執行 G-code
    def work_of_axes(self, ax, tool=None):
        """機台軸 → 刀尖的工件座標（axes_for 的反函數）"""
        n = tool if tool is not None else self._active
        L = self.tools[n]["stickout"] if n in self.tools else NUT_BOTTOM_Z - MAN["tool_tip"][2]
        tx = ax["X"] + SPINDLE_XY[0]; ty = SPINDLE_XY[1] - ax["Y"]; tz = ax["Z"] + NUT_BOTTOM_Z - L
        ox, oy, oz = self.work_origin
        return (tx - ox, ty - oy, tz - oz)

    def run_gcode(self, nc, video=None, video_every_s=4.0, stop_on_crash=True, report_dt=0.01, cam=None,
                  start_axes=None, setup="ideal", preamble=None):
        """用 grblHAL 模擬器跑 nc，沿實際軌跡（機械座標）逐點：切削毛坯、檢查碰撞與行程。回傳報告 dict。
        setup="ideal"  ：控制器的 G54 / 刀長補正直接用真相（完美對位；程式沒有 G43.1 時在每個 M6 後補上）
        setup="program"：G54 / G43.1 全由程式（或 preamble）決定，就像真機——量錯了就會切錯、撞機
        start_axes：程式開始時的機台軸位置（預設 X 0、Y 0、Z 最上面 = 回原點後的安全位置）。"""
        if not self._built:
            self._build()
        T0 = time.time()
        sa = dict(start_axes or {"X": 0.0, "Y": 0.0, "Z": RANGE["Z"][1]})
        if setup == "ideal":
            pre, tlo = self.ideal_setup()
            pre = list(preamble) + pre if preamble else pre
        else:
            pre, tlo = list(preamble or []), None
        g = grbl_run(nc, settings=self.settings, report_dt=report_dt, start_machine=self.machine_of_axes(sa),
                     preamble=pre, tlo=tlo)
        t_grbl = time.time() - T0
        t, mach, lines, ops = g["t"], g["machine"], g["line"], g["op"]
        tseq = g["tool_seq"]
        if g["tool_change_found"] != len(g["tool_changes"]):
            print(f"warning: found {g['tool_change_found']} of {len(g['tool_changes'])} tool-change markers", file=sys.stderr)
        sb = self.sb
        crashes, fixture_hits, warnings, oot, tool_events = [], [], {}, [], []
        frames = []
        renderer = None
        if video:
            renderer = mujoco.Renderer(sb.m, 480, 640)
            cam = cam or _default_cam()
        last_chk = None
        next_frame = 0.0
        prev = None
        stopped = None
        first_tool = min(self.tools) if self.tools else None
        for k in range(len(t)):
            n = int(tseq[k]) if len(tseq) and tseq[k] >= 0 else first_tool
            if n not in self.tools:
                n = first_tool
            if n != self._active:
                self._activate(n)
                last_chk = None; prev = None
            tl = self.tools[n]
            if tl.get("break_at_line") and not tl.get("_lost") and int(lines[k]) >= tl["break_at_line"]:
                tl["_lost"] = float(tl.get("break_loss", 5.0))
                self._set_tool_geom(n)
                tool_events.append(dict(t=round(float(t[k]), 2), line=int(lines[k]), op=ops[k], tool=n, event="broken",
                                        lost_mm=tl["_lost"]))
            ax = self.axes_of_machine(mach[k])
            tip_s = self.table_to_stock(self.tip_table(ax, n))          # 刀尖在毛坯（設計）座標
            p = np.array(tip_s)
            if prev is not None and self.stock:
                kind = tl["kind"] if not tl.get("_lost") else "flat"
                self.hm.carve(tuple(prev), tuple(p), Tool(kind, tl["d"] / 2, tl.get("corner_r", 0)))
            prev = p
            if last_chk is None or np.linalg.norm(p - last_chk) >= self.check_step or k == len(t) - 1:
                bad = {kk: round(v, 3) for kk, v in ax.items() if not (RANGE[kk][0] - 1e-6 <= v <= RANGE[kk][1] + 1e-6)}
                ev = dict(t=round(float(t[k]), 2), line=int(lines[k]), op=ops[k], tool=n, work=[round(float(v), 3) for v in p],
                          machine=[round(float(v), 3) for v in mach[k]], axes={kk: round(v, 3) for kk, v in ax.items()})
                if bad:
                    oot.append(dict(ev, axes=bad))
                    if stop_on_crash:
                        stopped = "out_of_travel"; break
                    last_chk = p.copy(); continue
                if self.stock:
                    self._upload_stock()
                sb._set(ax)
                cr, fx, wn = self._classify()
                for it in wn:
                    key = (it[0], it[1])
                    if key not in warnings or it[2] < warnings[key]["min_gap"]:
                        warnings[key] = dict(min_gap=it[2], t=round(float(t[k]), 2), line=int(lines[k]))
                if fx:
                    fixture_hits.append(dict(ev, parts=fx[:3]))
                if cr:
                    crashes.append(dict(ev, parts=cr[:3]))
                if (cr or fx) and stop_on_crash:
                    stopped = "crash" if cr else "fixture_hit"
                    if renderer is not None:
                        frames.append(self._frame(renderer, cam))
                    break
                last_chk = p.copy()
            if renderer is not None and t[k] >= next_frame:
                if self.stock:
                    self._upload_stock()
                sb._set(ax)
                frames.append(self._frame(renderer, cam))
                next_frame += video_every_s
        vid = None
        if renderer is not None and frames:
            vid = _write_video(frames, video)
        removed = None
        if self.stock:
            lx, ly, lz = self.stock["size"]
            removed = round(float(lx * ly * lz - np.sum(self.hm.H - self.stock["min"][2]) * self.stock["res"] ** 2), 1)
        rep = dict(ok=not (crashes or fixture_hits or oot or g["errors"] or g["alarms"]),
                   stopped=stopped, setup=setup, preamble=pre,
                   controller=dict(errors=g["errors"][:20], n_errors=len(g["errors"]), alarms=g["alarms"][:10],
                                   responses=g["responses"], sent=g["sent"]),
                   duration_s=round(g["duration_s"], 1), duration_min=round(g["duration_s"] / 60, 2),
                   manual_tool_changes=len(g["tool_changes"]), manual_tool_change_s=g["manual_tool_change_s"],
                   crashes=crashes[:20], fixture_hits=fixture_hits[:20], out_of_travel=oot[:20], tool_events=tool_events,
                   clearance_warnings=sorted([dict(parts=list(k), **v) for k, v in warnings.items()], key=lambda w: w["min_gap"])[:20],
                   removed_mm3=removed, video=vid, samples=int(len(t)),
                   secs=dict(grblhal=round(t_grbl, 1), check=round(time.time() - T0 - t_grbl, 1)))
        return rep

    def _frame(self, renderer, cam):
        if self.stock:
            try:
                renderer._gl_context.make_current()
            except Exception:
                pass
            mujoco.mjr_uploadHField(self.sb.m, renderer._mjr_context, self.sb.m.hfield("STOCK_hf").id)
        opt = mujoco.MjvOption()
        opt.geomgroup[:] = 0; opt.geomgroup[0] = opt.geomgroup[1] = opt.geomgroup[2] = 1   # 群組 3 = 碰撞網格（紅色半透明），不畫
        opt.sitegroup[:] = 0
        renderer.update_scene(self.sb.d, camera=cam, scene_option=opt)
        return renderer.render().copy()

    def render(self, path, cam=None):
        """目前狀態的一張圖"""
        if not self._built:
            self._build()
        r = mujoco.Renderer(self.sb.m, 480, 640)
        img = self._frame(r, cam or _default_cam())
        from PIL import Image
        Image.fromarray(img).save(path)
        return path


def _default_cam():
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.lookat[:] = [0.0, -0.03, 0.14]
    c.distance = 0.42; c.azimuth = 120; c.elevation = -25
    return c


def _write_video(frames, path):
    try:
        import imageio.v2 as imageio
        if path.lower().endswith(".gif"):
            imageio.mimsave(path, frames[::2], duration=0.08)
        else:
            imageio.mimsave(path, frames, fps=15, quality=7)
        return path
    except Exception as e:                       # 沒有 ffmpeg 時退回 GIF
        alt = os.path.splitext(path)[0] + ".gif"
        try:
            import imageio.v2 as imageio
            imageio.mimsave(alt, frames[::2], duration=0.08)
            return alt
        except Exception:
            return f"video failed: {e}"

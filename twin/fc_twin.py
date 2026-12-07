"""
fc_twin.py — v14 虛擬試機（FreeCAD 版）：grblHAL 模擬器跑 G-code，沿實際軌跡在 FreeCAD 的 v14 實體模型（B-rep）上檢查干涉

    freecadcmd twin/fc_twin.py          （直接執行 = 縮小版 case01 範例，結果寫到 twin/out/fc_case01/）

    from fc_twin import FCTwin
    tw = FCTwin()                                             # 讀 CNC-DESIGN output/v14/CNC_v14_base.FCStd
    tw.set_tools({1: dict(kind="flat", d=6, flute=22, stickout=40)})
    tw.set_stock(size=(82, 82, 25), work_min=(-1, -1, 0), work_origin_table=(-40, -40, 110))
    tw.add_fixture("clamp_w", size=(12, 30, 12), centre_work=(-16, 40))
    rep = tw.run_gcode("job.nc")                              # 報告格式與 cnc_twin.CNCTwin.run_gcode 相同

和 MuJoCo 版（cnc_twin.py）的差別
  干涉用 FreeCAD 的實體：每個姿勢先用包圍盒（numpy 一次比完所有零件對）篩選，只有盒子重疊（含 margin）的零件對
  才做精確 distToShape。凹形零件（稜鏡座等）不會像 MuJoCo 凸包那樣誤判。
  毛坯一直在變，不轉成實體：主軸頭零件表面取樣成點雲（≤ 0.5 mm），和切削高度場比（點低於高度場 = 撞到毛坯）。
  沒有相機 / 探棒量測（那部分用 MuJoCo 版的 setup_session）。

座標（與 cnc_twin 相同）
  工作台座標 = Y 軸在 0 時的機台座標（台面 z 110）。grblHAL 機械座標 = 軸 X、−Y、Z。
  FreeCAD 模型的零件依 cls() 分類：z = 主軸頭（跟 X、Z 動）、x = X 滑座（跟 X 動）、y = 工作台（跟 Y 動）、'' = 機架。
"""
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from twin_paths import DESIGN_ROOT              # noqa: E402
FCSTD = os.path.join(DESIGN_ROOT, "output", "v14", "CNC_v14_base.FCStd")
MAN = json.load(open(os.path.join(DESIGN_ROOT, "output", "v14", "mujoco", "manifest.json"), encoding="utf-8"))
RANGE = {k: tuple(v["range"]) for k, v in MAN["joints"].items() if k in ("X", "Y", "Z")}

import FreeCAD as App                                      # noqa: E402
import Part                                                # noqa: E402
from FreeCAD import Vector as V                            # noqa: E402
from heightmap_sim import HeightMap, Tool                  # noqa: E402
from grblhal_runner import run_gcode as grbl_run, V14_SETTINGS   # noqa: E402

NUT_BOTTOM_Z = 174.5
SPINDLE_XY = (32.5, -20.0)
MODEL_TOOL = "Tool_D5"


def cls(o):
    """CNC-DESIGN freecad/v14/12_toolhead_check_v14.py 的分類"""
    n = o.Label
    if "Motion" in o.PropertiesList and o.Motion:
        return o.Motion
    if n.startswith(("Y_rail", "Work_table", "Y_ballscrew", "Y_support", "Y_coupling", "Y_motor")):
        return "y"
    if n.startswith(("Z_block", "Z_spacer", "Z_slide", "Z_ball_nut", "Z_nut_housing", "Spindle", "ER11", "Tool")):
        return "z"
    if n.startswith(("X_block", "X_carriage", "X_ball_nut", "X_nut_bracket", "X_saddle", "Z_")):
        return "x"
    return ""


def _cloud(shape, spacing=0.5):
    """實體表面取樣成點雲（三角化後每個三角形細分到邊長 ≤ spacing）"""
    verts, tris = shape.tessellate(0.05)
    P = np.array([[v.x, v.y, v.z] for v in verts]); T = np.array(tris, int)
    if len(T) == 0:
        return P
    out = [P]
    A, B, C = P[T[:, 0]], P[T[:, 1]], P[T[:, 2]]
    L = np.maximum(np.maximum(np.linalg.norm(B - A, axis=1), np.linalg.norm(C - B, axis=1)), np.linalg.norm(A - C, axis=1))
    nsub = np.ceil(L / spacing).astype(int)
    for n in np.unique(nsub):
        if n <= 1:
            continue
        idx = nsub == n
        uv = np.array([(i / n, j / n) for i in range(n + 1) for j in range(n + 1 - i)])
        a, b, c = A[idx], B[idx], C[idx]
        pts = a[:, None, :] + uv[None, :, 0:1] * (b - a)[:, None, :] + uv[None, :, 1:2] * (c - a)[:, None, :]
        out.append(pts.reshape(-1, 3))
    return np.concatenate(out)


class FCTwin:
    def __init__(self, fcstd=FCSTD, settings=None, check_step=0.5, margin=0.5):
        t = time.time()
        self.doc = App.openDocument(fcstd)
        self.settings = dict(settings or V14_SETTINGS)
        self.check_step, self.margin = check_step, margin
        objs = {o.Label: o for o in self.doc.Objects if o.TypeId == "Part::Feature" and not o.Shape.isNull()}
        self.parts = {}                                    # 名稱 -> dict(shape, cls, side)
        for n, o in objs.items():
            c = cls(o)
            if n == MODEL_TOOL:
                continue
            side = "head" if c in ("z", "x") else ("table" if c == "y" else None)
            if side:
                sh = o.Shape.copy()
                self.parts[n] = dict(shape=sh, cls=c, side=side, base=App.Placement(sh.Placement))
        self.tools, self.fixtures, self.stock = {}, [], None
        self.work_origin = (0.0, 0.0, 110.0)
        self.yaw = 0.0
        self._built = False
        self.load_s = round(time.time() - t, 2)

    # ------------------------------------------------------------------ 設定（與 CNCTwin 相同）
    def set_tools(self, tools):
        self.tools = {int(k): dict(v) for k, v in tools.items()}
        self._built = False

    def set_stock(self, size, work_min=(0.0, 0.0, 0.0), work_origin_table=None, res=0.5, heights=None, yaw=0.0):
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
        bz = (self.stock["min"][2] if self.stock else 0.0) if base_z_work is None else base_z_work
        self.fixtures.append(dict(name=name, size=tuple(size), centre=tuple(centre_work), base_z=bz, yaw=yaw))
        self._built = False

    # ------------------------------------------------------------------ 座標
    @staticmethod
    def axes_of_machine(m):
        return {"X": float(m[0]), "Y": -float(m[1]), "Z": float(m[2])}

    @staticmethod
    def machine_of_axes(ax):
        return (ax["X"], -ax["Y"], ax["Z"])

    def stickout(self, n):
        t = self.tools[n]
        return t["stickout"] - t.get("_lost", 0.0)

    def tip_table(self, ax, n):
        return (ax["X"] + SPINDLE_XY[0], SPINDLE_XY[1] - ax["Y"], ax["Z"] + NUT_BOTTOM_Z - self.stickout(n))

    def stock_to_table(self, p):
        c, s_ = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        ox, oy, oz = self.work_origin
        return (ox + c * p[0] - s_ * p[1], oy + s_ * p[0] + c * p[1], oz + p[2])

    def table_to_stock_np(self, P):
        c, s_ = math.cos(math.radians(self.yaw)), math.sin(math.radians(self.yaw))
        ox, oy, oz = self.work_origin
        dx, dy = P[:, 0] - ox, P[:, 1] - oy
        return np.stack([c * dx + s_ * dy, -s_ * dx + c * dy, P[:, 2] - oz], 1)

    @staticmethod
    def g54_for(origin_table):
        ox, oy, oz = origin_table
        return (ox - SPINDLE_XY[0], oy - SPINDLE_XY[1], oz - NUT_BOTTOM_Z)

    def ideal_setup(self):
        g = self.g54_for(self.work_origin)
        return [f"G10 L2 P1 X{g[0]:.4f} Y{g[1]:.4f} Z{g[2]:.4f}", "G54"], {n: t["stickout"] for n, t in self.tools.items()}

    # ------------------------------------------------------------------ 建模
    def _tool_shapes(self, n):
        t = self.tools[n]
        r = t["d"] / 2; L = t["stickout"]; lost = t.get("_lost", 0.0); fl = max(0.2, min(t["flute"], L) - lost)
        tip = NUT_BOTTOM_Z - L + lost
        cx, cy = SPINDLE_XY
        if t["kind"] == "ball" and lost <= 0:
            fs = Part.makeCylinder(r, fl - r, V(cx, cy, tip + r)).fuse(Part.makeSphere(r, V(cx, cy, tip + r)))
        else:
            fs = Part.makeCylinder(r, fl, V(cx, cy, tip))
        sh = max(0.5, L - fl - lost)
        ss = Part.makeCylinder(t.get("shank_d", t["d"]) / 2, sh, V(cx, cy, tip + fl))
        return fs, ss

    def _build(self):
        for n in [k for k in self.parts if k.startswith(("T_flute", "T_shank", "FIX_"))]:
            del self.parts[n]
        for f in self.fixtures:
            cx, cy, cz = self.stock_to_table((f["centre"][0], f["centre"][1], f["base_z"]))
            b = Part.makeBox(f["size"][0], f["size"][1], f["size"][2], V(cx - f["size"][0] / 2, cy - f["size"][1] / 2, cz))
            if f["yaw"] + self.yaw:
                b.rotate(V(cx, cy, cz), V(0, 0, 1), f["yaw"] + self.yaw)
            self.parts["FIX_" + f["name"]] = dict(shape=b, cls="y", side="table", fixture=True)
        self._names = list(self.parts)
        for n in self._names:
            self.parts[n]["shape"].Placement = self.parts[n].get("base", App.Placement())
        self._bb = np.array([[self.parts[n]["shape"].BoundBox.XMin, self.parts[n]["shape"].BoundBox.YMin, self.parts[n]["shape"].BoundBox.ZMin,
                              self.parts[n]["shape"].BoundBox.XMax, self.parts[n]["shape"].BoundBox.YMax, self.parts[n]["shape"].BoundBox.ZMax]
                             for n in self._names])
        self._cls = np.array([self.parts[n]["cls"] for n in self._names])
        self._head = np.array([self.parts[n]["side"] == "head" for n in self._names])
        self._clouds = {}
        self._built = True
        self._active = None
        self.stats = dict(poses=0, bbox_pairs=0, exact_checks=0, exact_s=0.0, stock_point_checks=0, stock_s=0.0)

    def _activate(self, n):
        fs, ss = self._tool_shapes(n)
        self._tool = {"T_flute": fs, "T_shank": ss}
        self._tool_bb = {k: np.array([s.BoundBox.XMin, s.BoundBox.YMin, s.BoundBox.ZMin, s.BoundBox.XMax, s.BoundBox.YMax, s.BoundBox.ZMax])
                         for k, s in self._tool.items()}
        self._clouds.pop("T_flute", None); self._clouds.pop("T_shank", None)
        self._active = n

    def _shift(self, c, ax):
        return np.array([ax["X"] if c in ("x", "z") else 0.0, ax["Y"] if c == "y" else 0.0, ax["Z"] if c == "z" else 0.0])

    def _shape(self, name, ax):
        """名稱 -> 在姿勢 ax 下的實體（設定 Placement，不複製幾何）"""
        if name in self._tool:
            s, c, base = self._tool[name], "z", App.Placement()
        else:
            s, c, base = self.parts[name]["shape"], self.parts[name]["cls"], self.parts[name].get("base", App.Placement())
        d = self._shift(c, ax)
        s.Placement = App.Placement(V(*d), App.Rotation()).multiply(base)     # 零件本身的 Placement 要保留
        return s

    def _cloud_of(self, name):
        if name not in self._clouds:
            s = self._tool[name] if name in self._tool else self.parts[name]["shape"]
            s.Placement = App.Placement() if name in self._tool else self.parts[name].get("base", App.Placement())
            self._clouds[name] = _cloud(s, 0.5)
        return self._clouds[name]

    # ------------------------------------------------------------------ 干涉
    def check(self, ax):
        """姿勢 ax 的干涉：回傳 (crash, fixture, warn)，每項 (零件 a, 零件 b, 距離 mm)"""
        st = self.stats
        st["poses"] += 1
        m = self.margin
        sh = {c: self._shift(c, ax) for c in ("x", "y", "z", "")}
        S = np.stack([sh[c] for c in self._cls])
        BB = self._bb + np.concatenate([S, S], 1)
        heads = [(self._names[i], BB[i]) for i in np.nonzero(self._head)[0]]
        heads += [(k, b + np.concatenate([sh["z"], sh["z"]])) for k, b in self._tool_bb.items()]
        tab_idx = np.nonzero(~self._head)[0]
        TB = BB[tab_idx]
        crash, fix, warn = [], [], []
        for hn, hb in heads:
            ov = np.all((hb[:3] - m <= TB[:, 3:]) & (hb[3:] + m >= TB[:, :3]), axis=1)
            for j in tab_idx[ov]:
                tn = self._names[j]
                st["bbox_pairs"] += 1
                t0 = time.time()
                d = self._shape(hn, ax).distToShape(self._shape(tn, ax))[0]
                st["exact_checks"] += 1; st["exact_s"] += time.time() - t0
                if d < 1e-6:
                    (fix if (hn == "T_flute" and self.parts[tn].get("fixture")) else crash).append((hn, tn, 0.0))
                elif d < m:
                    warn.append((hn, tn, round(d, 3)))
        # 毛坯：盒子重疊的主軸頭零件，點雲 vs 高度場（刀刃 = 切削，不算）
        if self.stock:
            t0 = time.time()
            hm = self.hm
            cs = [self.stock_to_table((x, y, 0)) for x in (hm.x0, hm.x0 + hm.nx * hm.res) for y in (hm.y0, hm.y0 + hm.ny * hm.res)]
            sb = np.array([min(c[0] for c in cs), min(c[1] for c in cs) + ax["Y"], self.work_origin[2] + self.stock["min"][2],
                           max(c[0] for c in cs), max(c[1] for c in cs) + ax["Y"], self.work_origin[2] + float(hm.H.max())])
            for hn, hb in heads:
                if hn == "T_flute" or not np.all((hb[:3] - m <= sb[3:]) & (hb[3:] + m >= sb[:3])):
                    continue
                P = self._cloud_of(hn) + sh["z"] if hn in self._tool or self.parts[hn]["cls"] == "z" else self._cloud_of(hn) + sh["x"]
                P = P[P[:, 2] <= sb[5] + m]
                if len(P) == 0:
                    continue
                Q = P.copy(); Q[:, 1] -= ax["Y"]                     # 工作台座標
                W = self.table_to_stock_np(Q)
                i = np.floor((W[:, 0] - hm.x0) / hm.res).astype(int); j = np.floor((W[:, 1] - hm.y0) / hm.res).astype(int)
                ok = (i >= 0) & (i < hm.nx) & (j >= 0) & (j < hm.ny)
                if not ok.any():
                    continue
                gap = W[ok, 2] - hm.H[j[ok], i[ok]]
                st["stock_point_checks"] += int(ok.sum())
                g = float(gap.min())
                if g < 0:
                    crash.append((hn, "STOCK", round(g, 3)))
                elif g < m:
                    warn.append((hn, "STOCK", round(g, 3)))
            st["stock_s"] += time.time() - t0
        return crash, fix, warn

    # ------------------------------------------------------------------ 執行
    def run_gcode(self, nc, stop_on_crash=True, report_dt=0.01, start_axes=None, setup="ideal", preamble=None, keyframes_every_s=None, grbl_cache=None, tlo=None):
        """tlo：{刀號: G43.1 用的伸出長}，預設 = 真實伸出長（完美校刀）；給名目值可模擬沒校刀"""
        tlo_user = tlo
        if not self._built:
            self._build()
        T0 = time.time()
        sa = dict(start_axes or {"X": 0.0, "Y": 0.0, "Z": RANGE["Z"][1]})
        if setup == "ideal":
            pre, tlo = self.ideal_setup()
            tlo = {**tlo, **(tlo_user or {})}
            pre = list(preamble) + pre if preamble else pre
        else:
            pre, tlo = list(preamble or []), None
        g = None
        if grbl_cache and os.path.exists(grbl_cache):
            import pickle
            g = pickle.load(open(grbl_cache, "rb"))
        if g is None:
            g = grbl_run(nc, settings=self.settings, report_dt=report_dt, start_machine=self.machine_of_axes(sa), preamble=pre, tlo=tlo)
            if grbl_cache:
                import pickle
                pickle.dump(g, open(grbl_cache, "wb"))
        t_grbl = time.time() - T0
        t, mach, lines, ops, tseq = g["t"], g["machine"], g["line"], g["op"], g["tool_seq"]
        crashes, fixture_hits, warnings, oot, tool_events, keys = [], [], {}, [], [], []
        first_tool = min(self.tools)
        last_chk = prev = None
        stopped = None
        next_key = 0.0
        for k in range(len(t)):
            n = int(tseq[k]) if tseq[k] >= 0 else first_tool
            n = n if n in self.tools else first_tool
            if n != self._active:
                self._activate(n); last_chk = None; prev = None
            tl = self.tools[n]
            if tl.get("break_at_line") and not tl.get("_lost") and int(lines[k]) >= tl["break_at_line"]:
                tl["_lost"] = float(tl.get("break_loss", 5.0)); self._activate(n)
                tool_events.append(dict(t=round(float(t[k]), 2), line=int(lines[k]), op=ops[k], tool=n, event="broken", lost_mm=tl["_lost"]))
            ax = self.axes_of_machine(mach[k])
            tip = np.array(self.tip_table(ax, n))
            p = self.table_to_stock_np(tip[None, :])[0]
            if prev is not None and self.stock:
                kind = tl["kind"] if not tl.get("_lost") else "flat"
                self.hm.carve(tuple(prev), tuple(p), Tool(kind, tl["d"] / 2, tl.get("corner_r", 0)))
            prev = p
            if keyframes_every_s and t[k] >= next_key:
                keys.append(dict(t=float(t[k]), axes=ax, tool=n, H=self.hm.H.copy() if self.stock else None)); next_key += keyframes_every_s
            if last_chk is None or np.linalg.norm(p - last_chk) >= self.check_step or k == len(t) - 1:
                ev = dict(t=round(float(t[k]), 2), line=int(lines[k]), op=ops[k], tool=n, work=[round(float(v), 3) for v in p],
                          axes={kk: round(v, 3) for kk, v in ax.items()})
                bad = {kk: round(v, 3) for kk, v in ax.items() if not (RANGE[kk][0] - 1e-6 <= v <= RANGE[kk][1] + 1e-6)}
                if bad:
                    oot.append(dict(ev, axes=bad))
                    if stop_on_crash:
                        stopped = "out_of_travel"; break
                    last_chk = p.copy(); continue
                cr, fx, wn = self.check(ax)
                for it in wn:
                    key = (it[0], it[1])
                    if key not in warnings or it[2] < warnings[key]["min_gap"]:
                        warnings[key] = dict(min_gap=it[2], t=ev["t"], line=ev["line"])
                if fx:
                    fixture_hits.append(dict(ev, parts=fx[:3]))
                if cr:
                    crashes.append(dict(ev, parts=cr[:3]))
                if (cr or fx) and stop_on_crash:
                    stopped = "crash" if cr else "fixture_hit"; break
                last_chk = p.copy()
        removed = None
        if self.stock:
            lx, ly, lz = self.stock["size"]
            removed = round(float(lx * ly * lz - np.sum(self.hm.H - self.stock["min"][2]) * self.stock["res"] ** 2), 1)
        st = dict(self.stats); st["exact_s"] = round(st["exact_s"], 1); st["stock_s"] = round(st["stock_s"], 1)
        rep = dict(ok=not (crashes or fixture_hits or oot or g["errors"] or g["alarms"]), stopped=stopped, setup=setup, preamble=pre,
                   controller=dict(errors=g["errors"][:20], n_errors=len(g["errors"]), alarms=g["alarms"][:10],
                                   responses=g["responses"], sent=g["sent"]),
                   duration_s=round(g["duration_s"], 1), duration_min=round(g["duration_s"] / 60, 2),
                   manual_tool_changes=len(g["tool_changes"]), crashes=crashes[:20], fixture_hits=fixture_hits[:20],
                   out_of_travel=oot[:20], tool_events=tool_events,
                   clearance_warnings=sorted([dict(parts=list(k), **v) for k, v in warnings.items()], key=lambda w: w["min_gap"])[:20],
                   removed_mm3=removed, samples=int(len(t)), check_stats=st,
                   secs=dict(load=self.load_s, grblhal=round(t_grbl, 1), check=round(time.time() - T0 - t_grbl, 1)))
        self.keyframes = keys
        return rep


if __name__ == "__main__" or (__name__ == "fc_twin" and sys.argv and sys.argv[-1].endswith("fc_twin.py")):   # freecadcmd 直接跑檔案時 __name__ = 檔名
    sys.path.insert(0, os.path.join(HERE, "..", "claude_case01"))
    import case_geom
    from gcode_postprocess import sanitize_comments
    tag = os.environ.get("CASE_TAG", "v7s")
    G = case_geom.from_tag(tag)
    out = os.path.join(HERE, "out", f"fc_case01_{tag}")
    os.makedirs(out, exist_ok=True)
    nc = os.path.join(out, "in.nc")
    src = os.path.join(HERE, "..", "claude_case01", "out", f"case01_{tag}arc.nc")
    open(nc, "w", encoding="utf-8").write("\n".join(sanitize_comments(open(src, encoding="utf-8").read().split("\n"))[0]))
    tw = FCTwin()
    fault = os.environ.get("FC_FAULT") == "stickout"            # T1 實際伸出 41.27，程式用名目 40
    if fault:
        out = out + "_fault"; os.makedirs(out, exist_ok=True)
    tw.set_tools({1: dict(kind="flat", d=6, flute=22, stickout=41.27 if fault else 40), 2: dict(kind="ball", d=6, flute=22, stickout=40)})
    sz = tuple(G.stock[k + 3] - G.stock[k] for k in range(3))
    tw.set_stock(size=sz, work_min=tuple(G.stock[:3]), work_origin_table=(-40, -40, 110))
    for nm, cx, cy in (("clamp_w", -16, 40), ("clamp_e", 96, 40), ("clamp_s", 40, -16), ("clamp_n", 40, 96)):
        sx, sy = (12, 30) if nm in ("clamp_w", "clamp_e") else (30, 12)
        tw.add_fixture(nm, size=(sx, sy, 12), centre_work=(cx, cy))
    rep = tw.run_gcode(nc, report_dt=0.02, grbl_cache=os.path.join(out, "grbl.pkl"), tlo={1: 40.0} if fault else None, keyframes_every_s=float(os.environ.get("KEY_EVERY", "0") or 0) or None)
    json.dump(rep, open(os.path.join(out, "report.json"), "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    np.savez_compressed(os.path.join(out, "final.npz"), H=tw.hm.H, hm=[tw.hm.x0, tw.hm.y0, tw.hm.res], origin=tw.work_origin, yaw=tw.yaw,
                        z0=tw.stock["min"][2])
    if tw.keyframes:
        np.savez_compressed(os.path.join(out, "keyframes.npz"), t=[k["t"] for k in tw.keyframes],
                            axes=[[k["axes"]["X"], k["axes"]["Y"], k["axes"]["Z"]] for k in tw.keyframes],
                            tool=[k["tool"] for k in tw.keyframes], H=np.array([k["H"] for k in tw.keyframes]),
                            hm=[tw.hm.x0, tw.hm.y0, tw.hm.res], origin=tw.work_origin, yaw=tw.yaw)
    print(json.dumps({k: rep[k] for k in ("ok", "stopped", "duration_min", "crashes", "fixture_hits", "clearance_warnings",
                                         "removed_mm3", "samples", "check_stats", "secs")}, default=str, indent=1))

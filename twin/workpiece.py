"""
workpiece.py — 工件設定檔（twin/cases/*.json）：換一個工件只要寫一份設定檔，整個流程（刀路 → 上機量測 → 虛擬加工 → 檢視）都讀它

    from workpiece import Workpiece
    wp = Workpiece.load("case01_v7s")            # 名稱（twin/cases/<名稱>.json）或路徑
    tw = wp.make_twin(truth=True)                # 照「真相」擺好的虛擬機台（擺放誤差、刀具伸出、故障）
    D = wp.design_heights(tw.hm)                 # 設計高度場（同 tw.hm 的格點），比對加工結果用

設定檔欄位（路徑都相對於 CNC_WORKFLOW；以 "_" 開頭的欄位是註解）：
  name          工件名稱（輸出到 twin/out/cases/<name>/）
  material      材料（記錄用，例如 "AL6061"；Stage 0 的答案，進給轉速寫在案例 cfg）
  toolpath      nc：上機用的 G-code；cwd / env / steps：重新產生 G-code 的指令（{freecadcmd}、{python} 會換成實際路徑）；
                verify：刀路驗證指令（Stage 2 / 3，可省略）。
                注意 tag 要一致：claude_case01 範本的 02 / 03 / 05 用 tag 去讀 out/stage1_<tag>.json（tag 尾巴的 arc / opt 會去掉），
                所以 steps 裡 01 的 cfg tag、05 的第 3 個參數、verify 的 tag 必須對得上
  design        設計形狀：file = .step / .stp（建議：最單純，直接用客戶給的模型）或 .FCStd（加 object = 物件 Label）；
                make = 檔案不存在時產生它的指令（可省略）
  stock         毛坯：min（設計座標）、size（mm）。頂面（台面 110 + 墊板 + size z）要在相機焦平面範圍內：
                v14 相機最高只能對焦到台面上 30 mm，毛坯高超過約 28 mm 時全景只能離焦拍（仍可量，但誤差變大）
  tools         {刀號: kind（flat / ball / bull）、d、flute、corner_r}
  fixtures      "clamps"（毛坯四邊外 15 mm 各一塊壓板，12 × 30 × 12）、"vise"（左右鉗口），或自己列 [{name, size, centre}]
  nominal       agent 知道的名目值：origin（設計原點大約在工作台哪裡）、stickout（刀具伸出名目值）。
                origin 怎麼選：讓毛坯中心大約在工作台座標 (0, 0)，即 origin = (−毛坯中心 x, −毛坯中心 y, 110)
                （110 = 台面高；case01 毛坯中心 (40, 40) → (−40, −40, 110)）。工作區 300 × 300，偏太多會超行程
  scenario      模擬用的「真相」（只有 twin 知道）：origin_offset（實際 − 名目，z 含墊板）、yaw（度）、
                stickout {刀號: 真實伸出}、fault {tool, op（工序名開頭）, loss（斷掉 mm）}（可省略）
  measure       probe_grid（探棒 N × N）、probe_margin（離毛坯邊）、probe_clear（G0 下到頂面上方幾 mm）、pano_margin（全景外擴）
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
CASES = os.path.join(HERE, "cases")

DEFAULT_MEASURE = dict(probe_grid=5, probe_margin=6.0, probe_clear=2.0, pano_margin=10.0)
CLAMP_GAP, CLAMP = 15.0, (12.0, 30.0, 12.0)


def _subst(s):
    from twin_paths import FREECADCMD
    return s.replace("{freecadcmd}", FREECADCMD).replace("{python}", sys.executable)


def run_steps(steps, cwd=None, env=None, label=""):
    """依序執行指令串列（每個指令是字串串列）；任一失敗就丟例外"""
    e = dict(os.environ, PYTHONIOENCODING="utf-8")
    e.update(env or {})
    for cmd in steps:
        cmd = [_subst(c) for c in cmd]
        print(f"[{label}] {' '.join(os.path.basename(c) if i == 0 else c for i, c in enumerate(cmd))}", flush=True)
        r = subprocess.run(cmd, cwd=cwd, env=e)
        if r.returncode != 0:
            raise RuntimeError(f"{label} 指令失敗（exit {r.returncode}）：{cmd}")


class Workpiece:
    def __init__(self, cfg, path=None):
        self.cfg, self.path = cfg, path
        self.name = cfg["name"]
        st = cfg["stock"]
        self.stock_min = tuple(float(v) for v in st["min"])
        self.stock_size = tuple(float(v) for v in st["size"])
        self.tools = {int(k): dict(v) for k, v in cfg["tools"].items()}
        nm = cfg.get("nominal", {})
        self.nominal_origin = tuple(float(v) for v in nm.get("origin", (-40.0, -40.0, 110.0)))
        self.nominal_stickout = float(nm.get("stickout", 40.0))
        sc = cfg.get("scenario", {})
        off = sc.get("origin_offset", (0.0, 0.0, 0.0))
        self.true_origin = tuple(round(o + d, 4) for o, d in zip(self.nominal_origin, off))
        self.true_yaw = float(sc.get("yaw", 0.0))
        self.true_stickout = {n: float(sc.get("stickout", {}).get(str(n), self.nominal_stickout)) for n in self.tools}
        self.fault = sc.get("fault")
        self.measure = dict(DEFAULT_MEASURE, **cfg.get("measure", {}))
        tp = cfg.get("toolpath", {})
        self.nc = self.abspath(tp["nc"]) if tp.get("nc") else None
        self.out = os.path.join(HERE, "out", "cases", self.name)

    # ------------------------------------------------------------------ 載入
    @classmethod
    def load(cls, name_or_path):
        p = name_or_path
        if not os.path.exists(p):
            p = os.path.join(CASES, name_or_path if name_or_path.endswith(".json") else name_or_path + ".json")
        cfg = json.load(open(p, encoding="utf-8"))
        return cls(cfg, os.path.abspath(p))

    @staticmethod
    def abspath(p):
        return p if os.path.isabs(p) else os.path.normpath(os.path.join(ROOT, p))

    @property
    def stock_top(self):
        return self.stock_min[2] + self.stock_size[2]

    @property
    def stock_centre(self):
        return (self.stock_min[0] + self.stock_size[0] / 2, self.stock_min[1] + self.stock_size[1] / 2)

    # ------------------------------------------------------------------ 夾具
    def fixtures(self, kind=None):
        """kind：覆寫設定檔（"clamps" / "vise"）"""
        f = kind or self.cfg.get("fixtures", "clamps")
        (x0, y0, _), (lx, ly, _) = self.stock_min, self.stock_size
        cx, cy = self.stock_centre
        if f == "clamps":
            w, h, t = CLAMP
            return [dict(name="clamp_w", size=(w, h, t), centre=(x0 - CLAMP_GAP, cy)),
                    dict(name="clamp_e", size=(w, h, t), centre=(x0 + lx + CLAMP_GAP, cy)),
                    dict(name="clamp_s", size=(h, w, t), centre=(cx, y0 - CLAMP_GAP)),
                    dict(name="clamp_n", size=(h, w, t), centre=(cx, y0 + ly + CLAMP_GAP))]
        if f == "vise":                                          # 鉗口內面貼毛坯兩側，夾下方 8 mm
            return [dict(name="jaw_left", size=(12.0, ly + 18, 8.0), centre=(x0 - 6, cy)),
                    dict(name="jaw_right", size=(12.0, ly + 18, 8.0), centre=(x0 + lx + 6, cy))]
        return [dict(name=d["name"], size=tuple(d["size"]), centre=tuple(d["centre"])) for d in (f or [])]

    # ------------------------------------------------------------------ 虛擬機台
    def tool_dict(self, truth=True, stickout=None):
        out = {}
        for n, t in self.tools.items():
            d = dict(kind=t.get("kind", "flat"), d=float(t["d"]), flute=float(t.get("flute", 22.0)),
                     stickout=self.true_stickout[n] if truth else (stickout or self.nominal_stickout))
            if "corner_r" in t:
                d["corner_r"] = float(t["corner_r"])
            out[n] = d
        return out

    def make_twin(self, truth=True, heights=None, fixtures=None, stickout=None, fault=False):
        """truth=True：毛坯照「真相」擺（擺放誤差、歪斜、真實伸出）；False：完美對位在名目位置、伸出 = 名目（或 stickout）。
        fault=True 且設定檔有 scenario.fault：在該工序中途斷刀（需要 self.nc）"""
        from cnc_twin import CNCTwin
        tw = CNCTwin()
        tools = self.tool_dict(truth, stickout)
        if fault and self.fault and self.nc:
            l0, l1 = op_lines(self.nc, self.fault["op"])
            tools[int(self.fault["tool"])].update(break_at_line=(l0 + l1) // 2, break_loss=float(self.fault["loss"]))
        tw.set_tools(tools)
        tw.set_stock(size=self.stock_size, work_min=self.stock_min,
                     work_origin_table=self.true_origin if truth else self.nominal_origin,
                     yaw=self.true_yaw if truth else 0.0, heights=heights)
        for fx in (self.fixtures() if fixtures is None else fixtures):
            tw.add_fixture(fx["name"], size=fx["size"], centre_work=fx["centre"])
        return tw

    # ------------------------------------------------------------------ 刀路
    def ensure_nc(self, regen=False, verify=False):
        """G-code 不存在（或 regen）就照 toolpath.steps 重新產生；verify=True 再跑 toolpath.verify（Stage 2 / 3）"""
        tp = self.cfg.get("toolpath", {})
        cwd = self.abspath(tp["cwd"]) if tp.get("cwd") else ROOT
        if regen or not (self.nc and os.path.exists(self.nc)):
            if not tp.get("steps"):
                raise FileNotFoundError(f"沒有 G-code（{self.nc}），設定檔也沒有 toolpath.steps 可以產生")
            run_steps(tp["steps"], cwd, tp.get("env"), "toolpath")
        if verify and tp.get("verify"):
            run_steps(tp["verify"], cwd, tp.get("env"), "verify")
        return self.nc

    # ------------------------------------------------------------------ 設計高度場
    def design_heights(self, hm):
        """設計形狀在 hm 格點上的高度（形狀外 = NaN）；用 freecadcmd 算一次後快取。沒有 design 欄位回傳 None"""
        import numpy as np
        ds = self.cfg.get("design")
        if not ds:
            return None
        src = self.abspath(ds["file"])
        if not os.path.exists(src):
            if not ds.get("make"):
                raise FileNotFoundError(f"設計檔不存在：{src}")
            run_steps(ds["make"], self.abspath(ds.get("cwd", ".")), ds.get("env"), "design")
        os.makedirs(self.out, exist_ok=True)
        cache = os.path.join(self.out, "design_hm.npz")
        key = [hm.x0, hm.y0, hm.res, hm.nx, hm.ny, os.path.getmtime(src), src, ds.get("object", "")]
        if os.path.exists(cache):
            z = np.load(cache, allow_pickle=True)
            if list(z["key"]) == [str(k) for k in key]:
                return z["h"]
        from twin_paths import FREECADCMD
        args = json.dumps(dict(src=src, object=ds.get("object"), x0=hm.x0, y0=hm.y0, res=hm.res, nx=hm.nx, ny=hm.ny,
                               out=cache, key=[str(k) for k in key]))
        print("設計高度場：用 FreeCAD 計算（", os.path.basename(src), "）…", flush=True)
        r = subprocess.run([FREECADCMD, os.path.join(HERE, "design_heightmap.py")], capture_output=True, text=True,
                           encoding="utf-8", errors="replace", env=dict(os.environ, DESIGN_HM_ARGS=args, PYTHONIOENCODING="utf-8"))
        if not os.path.exists(cache):
            raise RuntimeError("design_heightmap.py 失敗：" + (r.stderr or r.stdout)[-800:])
        return np.load(cache, allow_pickle=True)["h"]

    def compare(self, tw, wall_deg=60.0):
        """加工結果（twin 高度場）vs 設計：形狀範圍內（往內縮 1.5 mm）的殘料統計與過切格數。
        陡壁（設計坡度 > wall_deg，例如凸台側壁、台階）和旁邊一格不評：twin 格點 0.5 mm，落在台階邊上的格子
        高度差可達整個壁高，會誤報成殘料 / 過切（精確的全場檢查看 Stage 3）。"""
        import numpy as np
        D = self.design_heights(tw.hm)
        if D is None:
            return None
        from scipy.ndimage import binary_dilation, binary_erosion
        res = tw.hm.res
        part = np.isfinite(D)
        inside = binary_erosion(part, iterations=max(1, int(round(1.5 / res))))
        Df = np.where(part, D, np.nanmin(D))
        gy, gx = np.gradient(Df, res)
        wall = binary_dilation(np.degrees(np.arctan(np.hypot(gx, gy))) > wall_deg, iterations=1)
        ok = inside & ~wall
        E = tw.hm.H[ok] - D[ok]
        if E.size == 0:
            return None
        q = lambda p: round(float(np.percentile(E, p)), 3)
        return dict(residual=dict(median=q(50), p95=q(95), min=round(float(E.min()), 3), max=round(float(E.max()), 3)),
                    overcut_cells=int((E < -0.1).sum()), cells=int(E.size), wall_cells_skipped=int((inside & wall).sum()))


def op_lines(nc, name):
    """工序 name（開頭比對）在 nc 裡的行號範圍"""
    L = open(nc, encoding="utf-8").read().split("\n")
    i0 = next(i for i, l in enumerate(L) if l.startswith("(Begin operation: " + name))
    i1 = next((i for i in range(i0 + 1, len(L)) if L[i].startswith("(Begin operation:")), len(L))
    return i0 + 1, i1


def add_case_arg(ap, default="case01_v7s"):
    ap.add_argument("--case", default=default, help="工件設定檔：twin/cases/<名稱>.json 或路徑（預設 %(default)s）")

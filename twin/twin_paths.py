"""
twin_paths.py — twin 的路徑與平台預設（Windows / Linux 共用）

優先順序：環境變數 > 依平台找候選位置（第一個存在的）> 第一個候選。
  CNC_DESIGN_ROOT  CNC-DESIGN checkout（v14 機台：output/v14/CNC_v14_base.FCStd、mujoco/manifest.json、meshes/）
  GRBLHAL_SIM      grblHAL 模擬器執行檔
  MUJOCO_GL        MuJoCo 無頭渲染後端：Windows = glfw（隱藏視窗走顯示卡），Linux = egl
  FREECADCMD       freecadcmd 執行檔（fc_twin / fc_render 用）

Windows 預設資料夾配置（與這台開發機相同，皆為 CNC_WORKFLOW 的同層目錄）：
  <parent>\\CNC_WORKFLOW\\      本 repo
  <parent>\\CNC DESIGN\\        CNC-DESIGN repo（或 cnc-design）
  <parent>\\grblhal-sim\\build\\grblHAL_sim.exe   見 twin/windows/README_windows.md
"""
import os

IS_WIN = os.name == "nt"
HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(HERE)
PARENT = os.path.dirname(REPO)


def _pick(env, candidates):
    v = os.environ.get(env)
    if v:
        return v
    for c in candidates:
        if os.path.exists(c):
            return c
    return candidates[0]


if IS_WIN:
    DESIGN_ROOT = _pick("CNC_DESIGN_ROOT", [os.path.join(PARENT, "CNC DESIGN"), os.path.join(PARENT, "cnc-design")])
    SIM = _pick("GRBLHAL_SIM", [os.path.join(PARENT, "grblhal-sim", "build", "grblHAL_sim.exe")])
    FREECADCMD = _pick("FREECADCMD", [r"C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe",
                                      r"C:\Program Files\FreeCAD 1.0\bin\freecadcmd.exe"])
    os.environ.setdefault("MUJOCO_GL", "glfw")
else:
    DESIGN_ROOT = _pick("CNC_DESIGN_ROOT", ["/home/user/arco651749/cnc-design", os.path.join(PARENT, "cnc-design")])
    SIM = _pick("GRBLHAL_SIM", ["/home/user/grblsim/grblhal-sim/build/grblHAL_sim",
                                os.path.join(PARENT, "grblhal-sim", "build", "grblHAL_sim")])
    FREECADCMD = _pick("FREECADCMD", ["/opt/freecad11/bin/freecadcmd", "/opt/freecad/bin/freecadcmd", "freecadcmd"])
    os.environ.setdefault("MUJOCO_GL", "egl")

os.environ.setdefault("CNC_ROOT", DESIGN_ROOT)       # CNC-DESIGN 的 sandbox 讀這個


def has_display():
    """能不能開視窗：Windows 一律可以；Linux 要有 DISPLAY（X11）或 WAYLAND_DISPLAY"""
    return IS_WIN or bool(os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY"))


def use_gl(window):
    """選 MuJoCo 的 OpenGL 後端，要在 import mujoco 之前呼叫。
    window=True（互動視窗）：glfw；Linux 沒有顯示器時直接結束並說明（egl / osmesa 開不了視窗）。
    window=False（只算圖、不開視窗，例如 --record-only）：Windows = glfw（隱藏視窗）；Linux 有顯示器 = glfw，
    沒有顯示器（雲端、SSH、CI）= egl（可用 MUJOCO_GL 環境變數改成 osmesa）。回傳選到的後端。"""
    if window:
        if not has_display():
            raise SystemExit("互動視窗需要顯示器：這台 Linux 沒有 DISPLAY / WAYLAND_DISPLAY。"
                             "請在有桌面的電腦上執行，或只錄資料（例如 view_setup.py --record-only）。")
        os.environ["MUJOCO_GL"] = "glfw"
    elif IS_WIN or has_display():
        os.environ["MUJOCO_GL"] = "glfw"
    elif os.environ.get("MUJOCO_GL") not in ("egl", "osmesa"):
        os.environ["MUJOCO_GL"] = "egl"
    return os.environ["MUJOCO_GL"]


if __name__ == "__main__":
    for k in ("DESIGN_ROOT", "SIM", "FREECADCMD"):
        p = globals()[k]
        print(f"{k:12s} {'OK ' if os.path.exists(p) else 'MISSING'} {p}")
    print(f"MUJOCO_GL    {os.environ['MUJOCO_GL']}")
    man = os.path.join(DESIGN_ROOT, "output", "v14", "mujoco", "manifest.json")
    mesh = os.path.join(DESIGN_ROOT, "output", "v14", "mujoco", "meshes")
    print(f"manifest     {'OK ' if os.path.exists(man) else 'MISSING'} {man}")
    n = len([f for f in os.listdir(mesh) if f.endswith('.stl')]) if os.path.isdir(mesh) else 0
    print(f"meshes       {'OK ' if n else 'MISSING'} {n} stl  (freecadcmd freecad/v14/26_export_mujoco_v14.py)")

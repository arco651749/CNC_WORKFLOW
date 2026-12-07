"""view_common.py — 互動檢視（view_twin.py / view_setup.py）共用的小工具"""
import math
import os

import mujoco
import numpy as np

# 世界座標（mm）：CNC 本體（底座框架、立柱、X/Y/Z 組件、工作台）所在的範圍。機殼外牆、下方支架、電箱在範圍外
BODY_BOX_MM = ((-420.0, -420.0, -200.0), (420.0, 480.0, 2000.0))


def hide_stand(m, d, box_mm=BODY_BOX_MM):
    """只畫 CNC 本體：vis_base_* 網格中有頂點落在 box_mm 外的三角面變成退化面（不顯示）。
    v14 的底座網格依顏色合併，機殼、支架和機台框架在同一個網格裡，所以用空間範圍切。
    只影響顯示（group 1、不參與碰撞）。要在 mujoco.viewer.launch_passive 之前呼叫（viewer 開啟時才把網格送進顯示卡）。"""
    mujoco.mj_forward(m, d)
    lo, hi = np.array(box_mm[0]) / 1000, np.array(box_mm[1]) / 1000
    n_hidden = 0
    for i in range(m.ngeom):
        name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or ""
        if not name.startswith("vis_base") or m.geom_type[i] != mujoco.mjtGeom.mjGEOM_MESH:
            continue
        mid = m.geom_dataid[i]
        a, k = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
        V = m.mesh_vert[a:a + k] @ d.geom_xmat[i].reshape(3, 3).T + d.geom_xpos[i]
        inside = ((V >= lo) & (V <= hi)).all(axis=1)
        fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
        F = m.mesh_face[fa:fa + fn]
        bad = ~inside[F].all(axis=1)
        F[bad] = 0
        n_hidden += int(bad.sum())
    return n_hidden


def nice_lighting(m, target=(-0.03, 0.0, 0.12)):
    """互動檢視用的光影（只給 viewer 用；相機取像的光源不動，免得影響飛拍影像與毛坯辨識）。
    原本主光源（light 0）在 2.6 m 外、照射角 45°，2048 的陰影貼圖攤在好幾公尺上 → 陰影鋸齒很粗。
    改成：主光源拉近到工作區斜上方約 1.1 m、照射角 22°，陰影貼圖 8192；關掉主軸旁的小聚光燈（light 1，
    在毛坯上留下硬邊白色弧形）；頭燈調暗一點補環境光。"""
    m.vis.quality.shadowsize = 8192
    m.vis.quality.offsamples = 8
    tgt = np.array(target, float)
    p = np.array([0.35, -0.55, 0.95])
    m.light_pos[0] = p
    m.light_dir[0] = (tgt - p) / np.linalg.norm(tgt - p)
    m.light_cutoff[0] = 22.0
    m.light_exponent[0] = 2.0
    m.light_diffuse[0] = [0.75, 0.75, 0.75]
    if m.nlight > 1:
        m.light_active[1] = 0
    m.vis.headlight.ambient[:] = [0.32, 0.32, 0.32]
    m.vis.headlight.diffuse[:] = [0.45, 0.45, 0.45]


# ---------------------------------------------------------------- 描邊（CAD 真實邊界）
EDGES_NPZ = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "edges", "v14_edges.npz")
EDGE_RGBA = (0.05, 0.05, 0.06, 1.0)


def add_edges(spec, path=EDGES_NPZ, radius_mm=0.22):
    """把 fc_edges.py 抽出的 CAD 邊（BREP 邊，不是 STL 三角形邊）加進模型：每條線段做成細三稜柱，每個 body 合成一個網格
    （跟著 X/Y/Z 軸動，被零件擋住的部分會被遮住）。要在編譯前呼叫（CNCTwin.edges = True 時 _build() 會呼叫）。
    回傳加入的 geom 名稱；沒有 npz 時印提示並回傳空串列。"""
    if not os.path.exists(path):
        print("沒有描邊資料，先執行：freecadcmd twin/fc_edges.py  →", path)
        return []
    mat = spec.add_material(); mat.name = "edge_mat"
    mat.rgba = list(EDGE_RGBA); mat.specular = 0.0; mat.shininess = 0.0; mat.reflectance = 0.0
    names = []
    E = np.load(path)
    for b in E.files:
        S = E[b].astype(np.float64) / 1000.0                       # (N, 2, 3) m
        if len(S) == 0:
            continue
        p0, p1 = S[:, 0], S[:, 1]
        t = p1 - p0
        t /= np.linalg.norm(t, axis=1, keepdims=True) + 1e-12
        a = np.where((np.abs(t[:, 0]) < 0.9)[:, None], [1.0, 0, 0], [0, 1.0, 0])
        n1 = np.cross(t, a); n1 /= np.linalg.norm(n1, axis=1, keepdims=True)
        n2 = np.cross(t, n1)
        r = radius_mm / 1000.0
        ring = [r * (math.cos(th) * n1 + math.sin(th) * n2) for th in (0.0, 2 * math.pi / 3, 4 * math.pi / 3)]
        V = np.concatenate([np.stack([p0 + q for q in ring], 1), np.stack([p1 + q for q in ring], 1)], 1)   # (N, 6, 3)
        base = (np.arange(len(S)) * 6)[:, None]
        quads = []
        for i in range(3):
            j = (i + 1) % 3
            quads += [(i, j, 3 + j), (i, 3 + j, 3 + i)]
        F = (base[:, None, :] + np.array(quads)[None]).reshape(-1, 3)
        ms = spec.add_mesh(); ms.name = f"edge_{b}"
        ms.uservert = V.reshape(-1).tolist(); ms.userface = F.reshape(-1).tolist()
        ms.inertia = mujoco.mjtMeshInertia.mjMESH_INERTIA_SHELL
        body = spec.worldbody if b == "base" else spec.body(b)
        g = body.add_geom(); g.name = f"edge_{b}"; g.type = mujoco.mjtGeom.mjGEOM_MESH; g.meshname = ms.name
        g.material = "edge_mat"; g.contype = 0; g.conaffinity = 0; g.group = 1; g.mass = 0
        names.append(g.name)
    return names


def toggle_edges(m, on=None):
    """顯示 / 隱藏描邊（改 rgba alpha，viewer 每幀讀模型，立即生效）。回傳新狀態"""
    ids = [i for i in range(m.ngeom) if (mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_GEOM, i) or "").startswith("edge_")]
    if not ids:
        return False
    mid = m.material("edge_mat").id
    if on is None:
        on = m.mat_rgba[mid][3] < 0.5
    m.mat_rgba[mid][3] = 1.0 if on else 0.0
    return on

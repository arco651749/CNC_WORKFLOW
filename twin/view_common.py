"""view_common.py — 互動檢視（view_twin.py / view_setup.py）共用的小工具"""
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

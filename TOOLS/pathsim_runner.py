"""
pathsim_runner.py — 用 FreeCAD PathSimulator.PathSim 對 parse_nc 的 moves 做體素模擬（需 freecadcmd）

    from pathsim_runner import run_pathsim, save_compare_doc, add_solid_from_mesh
    m_out, m_in = run_pathsim(moves, {1: ("flat", 3.0), 2: ("ball", 3.0)}, stock_bbox, res=0.12)
    doc = save_compare_doc(target_shape, m_in, "x_compare.FCStd")     # Target / Target_SideBySide / CutMaterial_Mesh
    add_solid_from_mesh(doc, m_in)                                     # CutMaterial_Solid（最後才呼叫）

注意
- SetToolShape 必須是刀尖對齊 Z=0 的切削幾何（此處自動產生平底圓柱 / 球頭+圓柱）。
- 體素網格頂點有 ±√3·res 量化雜訊（res=0.12 實測 ±0.27 mm），體積也會偏小約 3%：
  只能當粗篩與視覺化，精確判定請用 heightmap_sim。
- 19 萬面網格直接 makeShapeFromMesh 會讓 freecadcmd 崩潰 (0xC0000005)：
  add_solid_from_mesh 會先 decimate，且應放在其他輸出都存檔之後。
"""
import FreeCAD as App
import Part
import Path
import PathSimulator


def tool_shape(kind, r, length=30.0):
    if kind == "flat":
        return Part.makeCylinder(r, length)
    s = Part.makeSphere(r, App.Vector(0, 0, r))
    c = Part.makeCylinder(r, length - r, App.Vector(0, 0, r))
    return s.fuse(c).removeSplitter()


def run_pathsim(moves, tools, stock, res=0.12):
    """tools: {刀號: (kind, r)}；stock = (xmin, ymin, zmin, xmax, ymax, zmax)；回傳 (m_out, m_in)"""
    x0, y0, z0, x1, y1, z1 = stock
    box = Part.makeBox(x1 - x0, y1 - y0, z1 - z0, App.Vector(x0, y0, z0))
    sim = PathSimulator.PathSim()
    sim.BeginSimulation(box, res)
    pl, cur = App.Placement(), None
    for mv in moves:
        if mv["tool"] not in tools:
            continue
        if mv["tool"] != cur:
            cur = mv["tool"]
            sim.SetToolShape(tool_shape(*tools[cur]), res)
            pl = App.Placement(App.Vector(*mv["p0"]), App.Rotation())
        x, y, z = mv["p1"]
        pl = sim.ApplyCommand(pl, Path.Command("G0" if mv["g"] == 0 else "G1", {"X": x, "Y": y, "Z": z}))
    res_ = sim.GetResultMesh()
    meshes = list(res_) if isinstance(res_, (tuple, list)) else [res_]
    if len(meshes) > 1:
        return meshes[0], meshes[1]
    return None, meshes[0]


def save_compare_doc(target_shape, m_in, path, side_offset=100.0, name="compare"):
    doc = App.newDocument(name)
    o = doc.addObject("Part::Feature", "Target"); o.Shape = target_shape
    o2 = doc.addObject("Part::Feature", "Target_SideBySide"); o2.Shape = target_shape.copy()
    o2.Placement.Base = App.Vector(side_offset, 0, 0)
    mo = doc.addObject("Mesh::Feature", "CutMaterial_Mesh"); mo.Mesh = m_in
    doc.recompute()
    doc.saveAs(path)
    return doc


def add_solid_from_mesh(doc, mesh, reduction=0.85, sew_tol=0.05):
    mm = mesh.copy()
    mm.decimate(0.02, reduction)
    sh = Part.Shape(); sh.makeShapeFromMesh(mm.Topology, sew_tol)
    so = doc.addObject("Part::Feature", "CutMaterial_Solid")
    so.Shape = Part.Solid(Part.Shell(sh.Faces))
    doc.recompute(); doc.save()
    return so

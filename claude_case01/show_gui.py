"""FreeCAD GUI 展示：freecad.exe show_gui.py
  文件 1：case01_v4.FCStd       — CAM Job 與 7 道刀路
  文件 2：case01_v4opt_compare  — CutMaterial（模擬成品）與 Target_SideBySide 並排（X+100）
"""
import os
import FreeCAD as App
import FreeCADGui as Gui

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "out")

job_doc = App.openDocument(os.path.join(OUT, "case01_v4.FCStd"))
Gui.activateWorkbench("CAMWorkbench")
for o in job_doc.Objects:
    vo = getattr(o, "ViewObject", None)
    if vo is None:
        continue
    if o.Name.startswith("Target") or o.TypeId.startswith("PartDesign") or "ToolBit" in o.Label or "Tool" == o.Label:
        vo.Visibility = False
    if o.Label.startswith("Stock"):
        vo.Visibility = False
Gui.SendMsgToActiveView("ViewFit")
Gui.activeDocument().activeView().viewIsometric()
Gui.SendMsgToActiveView("ViewFit")

cmp_doc = App.openDocument(os.path.join(OUT, "case01_v4opt_compare.FCStd"))
for o in cmp_doc.Objects:
    vo = o.ViewObject
    if o.Name == "Target":
        vo.Visibility = False
    elif o.Name == "CutMaterial_Mesh":
        vo.Visibility = True
        vo.ShapeColor = (0.80, 0.62, 0.35)
    elif o.Name == "CutMaterial_Solid":
        vo.Visibility = False
    elif o.Name == "Target_SideBySide":
        vo.Visibility = True
        vo.ShapeColor = (0.45, 0.65, 0.90)
lbl = cmp_doc.addObject("App::Annotation", "Labels") if False else None
Gui.activeDocument().activeView().viewIsometric()
Gui.SendMsgToActiveView("ViewFit")
App.setActiveDocument(cmp_doc.Name)
print("左：CutMaterial_Mesh（PathSim 模擬成品，case01_v4opt.nc）  右：Target_SideBySide（設計目標）")

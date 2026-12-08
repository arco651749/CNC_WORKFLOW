"""make_test01.py — 測試工件 test01：70 x 50 x 6 底座 + D30 x 8 圓柱凸台（頂邊 R3 圓角），凸台中心 (35, 25)
    freecadcmd test_parts/make_test01.py   → test_parts/test01.step"""
import os
import FreeCAD as App
import Part
HERE = os.path.dirname(os.path.abspath(__file__))
base = Part.makeBox(70, 50, 6)
boss = Part.makeCylinder(15, 8, App.Vector(35, 25, 6))
top = [e for e in boss.Edges if abs(e.BoundBox.ZMin - 14) < 1e-6 and abs(e.BoundBox.ZMax - 14) < 1e-6]
boss = boss.makeFillet(3, top)
s = base.fuse(boss).removeSplitter()
s.exportStep(os.path.join(HERE, "test01.step"))
print("TEST01 vol", round(s.Volume, 2), "bbox", s.BoundBox)

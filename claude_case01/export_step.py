import os, FreeCAD as App, Part
HERE = os.path.dirname(os.path.abspath(__file__))
box = Part.makeBox(80, 80, 10)
hemi = Part.makeSphere(25, App.Vector(40, 40, 10), App.Vector(0, 0, 1), 0, 90)
s = box.fuse(hemi).removeSplitter()
s.exportStep(os.path.join(HERE, "out", "case01_claude.step"))
print("vol", s.Volume)

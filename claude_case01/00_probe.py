import FreeCAD as App, inspect
doc = App.newDocument("p")
import Part
o = doc.addObject("Part::Feature", "T"); o.Shape = Part.makeBox(10, 10, 10)
import Path.Main.Job as J
job = J.Create("Job", [o])
import Path.Op.Custom as C
op = C.Create("c")
print([(p, op.getTypeIdOfProperty(p)) for p in op.PropertiesList if p not in ("Label",)])
for p in ("Source", "CoordinateSystem"):
    if hasattr(op, p):
        print(p, getattr(op, p), op.getEnumerationsOfProperty(p))

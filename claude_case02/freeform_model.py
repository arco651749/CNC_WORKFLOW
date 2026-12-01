"""
freeform_model.py — case02 自由曲面測試件（需 FreeCAD）

底座 100 × 80 × 10，上面一個自由曲面凸起（B-spline，無解析公式可用）：
  主凸起：旋轉 20° 的橢圓（半軸 32 × 24），高 20，剖面 (1 − s²)²（與底面相切，沒有根部直角）
  副峰  ：中心 (62, 47)、半徑 11、高 6
  波紋  ：0.8·sin(x/4)·cos(y/5)，只在主凸起範圍內（產生凹區）
頂面是單一 B-spline 面（凸起以外精確為 z = 10 的平面），與底座側面相接。
"""
import math

import FreeCAD as App
import Part

RECT = (10.0, 8.0, 90.0, 72.0)
FLOOR = 10.0


def height(x, y):
    c, s = math.cos(math.radians(20)), math.sin(math.radians(20))
    dx, dy = x - 50.0, y - 40.0
    xr, yr = dx * c + dy * s, -dx * s + dy * c
    s1 = (xr / 32.0) ** 2 + (yr / 24.0) ** 2
    w1 = (1 - s1) ** 2 if s1 < 1 else 0.0
    s2 = ((x - 62.0) ** 2 + (y - 47.0) ** 2) / 11.0 ** 2
    w2 = (1 - s2) ** 2 if s2 < 1 else 0.0
    return FLOOR + 20.0 * w1 + 6.0 * w2 + 0.8 * math.sin(x / 4.0) * math.cos(y / 5.0) * w1


def _bump(x, y, cx, cy, a, b, h, ang=0.0):
    c, s = math.cos(math.radians(ang)), math.sin(math.radians(ang))
    dx, dy = x - cx, y - cy
    u = (dx * c + dy * s) / a; v = (-dx * s + dy * c) / b
    q = u * u + v * v
    return h * (1 - q) ** 2 if q < 1 else 0.0


def height_multipeak(x, y):
    """case03：兩個以鞍部相連的凸起（鞍部約 z 15）＋ 一個分離的小凸起。
    凸起與底面的凹形過渡半徑約 1~2 mm（< R3 球刀）→ 有一圈球刀碰不到的殘料區，用來驗證可達性判定。"""
    return (FLOOR + _bump(x, y, 34, 42, 22, 17, 20, 15) + _bump(x, y, 64, 40, 18, 15, 14, -10)
            + _bump(x, y, 84, 12, 9, 7, 6))


def make_part(step=1.6, height_fn=None):
    """自由曲面直接由控制網格定義（B-spline，degree 3，矩形參數域、無極點）：控制點 = height() 在規則網格上的值。
    凸起以外的控制點全部剛好 z = 10，所以那一區的曲面「精確」是平面 z = 10（B-spline 單位分割）。
    零件 = 長方體被「曲面往上擠出」切掉；曲面比長方體大一圈，避免共面布林運算。
    （試過橢圓極座標 + 中心極點的做法：OCC 三角化在 deflection 0.005 就吃掉 3 GB，0.002 記憶體不足。）"""
    x0, y0, x1, y1 = -3.2, -3.2, 103.2, 83.2
    nx, ny = int(round((x1 - x0) / step)) + 1, int(round((y1 - y0) / step)) + 1
    hf = height_fn or height
    poles = [[App.Vector(x0 + i * step, y0 + j * step, hf(x0 + i * step, y0 + j * step)) for j in range(ny)]
             for i in range(nx)]

    def kn(n):
        k = n - 2
        return [i / (k - 1) for i in range(k)], [4] + [1] * (k - 2) + [4]
    uk, um = kn(nx); vk, vm = kn(ny)
    bs = Part.BSplineSurface()
    bs.buildFromPolesMultsKnots(poles, um, vm, uk, vk, False, False, 3, 3)
    face = bs.toShape()
    block = Part.makeBox(100.0, 80.0, 40.0)
    part = block.cut(face.extrude(App.Vector(0, 0, 50.0)))
    assert part.isValid() and len(part.Solids) == 1
    return part


def freeform_face_name(shape):
    for i, f in enumerate(shape.Faces):
        if f.Surface.__class__.__name__ == "BSplineSurface":
            return f"Face{i+1}"
    raise RuntimeError("no BSpline face")

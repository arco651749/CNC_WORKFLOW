"""
case_geom.py — case01 幾何參數（01 / 02 / 03 / 05 共用）

cfg 的 "model": {"size": 底座邊長, "base": 底座厚, "R": 半球半徑}；沒給就是原版 case01（80 × 80 × 10 + R25）。
毛坯 = 底座每邊外擴 1 mm、頂面高出成品 1 mm（FreeCAD Job：ExtX/Y ±1、ExtZpos 1、ExtZneg 0）。

    G = case_geom.from_cfg(CFG)          # 01：直接給 cfg
    G = case_geom.from_tag("v7")         # 02 / 03 / 05：讀 out/stage1_<tag>.json 的 cfg（tag 的 opt / arc 尾巴會去掉）
"""
import json
import os

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT = dict(size=80.0, base=10.0, R=25.0)


class Geom:
    def __init__(self, size=80.0, base=10.0, R=25.0):
        self.size, self.base, self.R = float(size), float(base), float(R)
        self.cx = self.cy = self.size / 2
        self.ztop = self.base + self.R                    # 成品最高點（半球頂）
        self.stock_top = self.ztop + 1.0
        self.stock = (-1.0, -1.0, 0.0, self.size + 1.0, self.size + 1.0, self.stock_top)
        self.safe = self.ztop + 6.0                       # 原版 41
        self.root_band = self.R + 3.5                     # 球根帶外緣（刀半徑 3 + 0.5）

    def root_z_top(self, tool_r=3.0):
        """球根清角起點：球刀最後一層接觸點 z_floor + R·r/(R+r) 再高 0.3（原版 12.68 → 13）"""
        return round(self.base + self.R * tool_r / (self.R + tool_r) + 0.3, 1)

    def as_dict(self):
        return dict(size=self.size, base=self.base, R=self.R)


def from_cfg(cfg):
    d = dict(DEFAULT); d.update((cfg or {}).get("model", {}))
    return Geom(**d)


def stage1_cfg(tag, out=None):
    """out/stage1_<tag>.json 的 cfg（tag 的 opt / arc 尾巴會去掉）；找不到回傳 {}"""
    out = out or os.path.join(HERE, "out")
    cands = [tag] + [tag[:-len(s)] for s in ("opt", "arc") if tag.endswith(s)]
    for t in cands:
        p = os.path.join(out, f"stage1_{t}.json")
        if os.path.exists(p):
            return json.load(open(p, encoding="utf-8")).get("cfg", {})
    return {}


def from_tag(tag, out=None):
    return from_cfg(stage1_cfg(tag, out))

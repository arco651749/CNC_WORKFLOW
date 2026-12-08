"""case_geom.py — test01 幾何（01 / 02 / 03 / 05 共用）
70 x 50 x 6 底座 + D30 x 8 圓柱凸台（頂邊 R3 圓角），凸台中心 (35, 25)；毛坯每邊 +1（X/Y）、頂面 +1。"""
import os

HERE = os.path.dirname(os.path.abspath(__file__))
STEP = os.path.normpath(os.path.join(HERE, "..", "test_parts", "test01.step"))
LX, LY, BASE = 70.0, 50.0, 6.0          # 底座
CX, CY = 35.0, 25.0                      # 凸台中心
BR, BH, FR = 15.0, 8.0, 3.0              # 凸台半徑、高、頂邊圓角
ZTOP = BASE + BH                         # 14
Z_FILLET0 = ZTOP - FR                    # 11 圓角起點（圓柱壁到此為止）
STOCK = (-1.0, -1.0, 0.0, LX + 1.0, LY + 1.0, ZTOP + 1.0)   # 72 x 52 x 15
SAFE = ZTOP + 6.0

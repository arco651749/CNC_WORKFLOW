"""
demo_case01.py — case01（80×80 底座 + R25 半球）整支程式在 v14 虛擬機台上試跑

    python3 twin/demo_case01.py [nc] [--setup vise|clamps] [--video out.mp4] [--keep-going]

流程：讀 nc → 修註解括號（grblHAL error:93）→ grblHAL 模擬器 → MuJoCo 機台逐點檢查碰撞、切削毛坯 → 報告（JSON）。
夾持：
  vise   ：虎鉗鉗口夾毛坯兩側下方 8 mm（毛坯底 z 0）。外框切到 z 0.15 → 預期會切到鉗口，正是試機要抓的問題。
  clamps ：毛坯用雙面膠／壓板在毛坯外側固定（壓板離毛坯 15 mm、高 12 mm），刀路不會碰到。
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from cnc_twin import CNCTwin                       # noqa: E402
from gcode_postprocess import sanitize_comments    # noqa: E402

DEFAULT_NC = os.path.join(HERE, "..", "claude_case01", "out", "case01_v6arc.nc")

ap = argparse.ArgumentParser()
ap.add_argument("nc", nargs="?", default=DEFAULT_NC)
ap.add_argument("--setup", default="clamps", choices=["vise", "clamps"])
ap.add_argument("--video", default=None)
ap.add_argument("--video-every", type=float, default=4.0, help="每幾秒機台時間取一格影片")
ap.add_argument("--keep-going", action="store_true", help="撞到也繼續跑完（列出全部事件）")
ap.add_argument("--report", default=None, help="報告 JSON 路徑")
a = ap.parse_args()

lines = open(a.nc, encoding="utf-8").read().split("\n")
lines, n_fixed = sanitize_comments(lines)
nc = os.path.splitext(a.report or a.nc)[0] + "_twin_in.nc"
open(nc, "w", encoding="utf-8").write("\n".join(lines))

tw = CNCTwin()
# Ø6 刀：刃長 22、伸出 40（外框要切 36 mm 深，伸出要比深度長，刀桿才不會擦到毛坯）
tw.set_tools({1: dict(kind="flat", d=6, flute=22, stickout=40),
              2: dict(kind="ball", d=6, flute=22, stickout=40)})
tw.set_stock(size=(82, 82, 36), work_min=(-1, -1, 0), work_origin_table=(-40, -40, 110))
if a.setup == "vise":
    tw.add_fixture("jaw_left", size=(12, 100, 8), centre_work=(-7, 40))     # 鉗口內面 x -1（夾住毛坯）
    tw.add_fixture("jaw_right", size=(12, 100, 8), centre_work=(87, 40))
else:
    for nm, cx, cy in (("clamp_w", -16, 40), ("clamp_e", 96, 40), ("clamp_s", 40, -16), ("clamp_n", 40, 96)):
        sx, sy = (12, 30) if nm in ("clamp_w", "clamp_e") else (30, 12)
        tw.add_fixture(nm, size=(sx, sy, 12), centre_work=(cx, cy))

t0 = time.time()
rep = tw.run_gcode(nc, video=a.video, video_every_s=a.video_every, stop_on_crash=not a.keep_going, report_dt=0.02)
rep["comments_fixed"] = n_fixed
rep["setup"] = a.setup
rep["wall_s"] = round(time.time() - t0, 1)
out = a.report or os.path.splitext(a.nc)[0] + f"_twin_{a.setup}.json"
json.dump(rep, open(out, "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)

c = rep["controller"]
print(f"setup={a.setup} ok={rep['ok']} stopped={rep['stopped']}  comments_fixed={n_fixed}")
print(f"grblHAL: sent {c['sent']} responses {c['responses']} errors {c['n_errors']} alarms {len(c['alarms'])}")
print(f"machine time {rep['duration_min']} min + {rep['manual_tool_changes']} manual tool changes; removed {rep['removed_mm3']} mm3")
for key in ("crashes", "fixture_hits", "out_of_travel"):
    for e in rep[key][:3]:
        print(f"  {key}: t={e['t']}s line {e['line']} op {e['op']} T{e.get('tool')} work {[float(v) for v in e['work']]} {e.get('parts', e.get('axes'))}")
for w in rep["clearance_warnings"][:5]:
    print(f"  clearance {w['parts']} min {w['min_gap']} mm @ line {w['line']}")
print(f"wall {rep['wall_s']} s (grblHAL {rep['secs']['grblhal']} s, check {rep['secs']['check']} s)  report {out}  video {rep['video']}")

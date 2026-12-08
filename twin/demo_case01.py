"""
demo_case01.py — case01（80×80 底座 + R25 半球）整支程式在 v14 虛擬機台上試跑

    python3 twin/demo_case01.py [nc] [--case case01_v6] [--setup vise|clamps] [--video out.mp4] [--keep-going]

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
from workpiece import Workpiece, add_case_arg      # noqa: E402
from gcode_postprocess import sanitize_comments    # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("nc", nargs="?", default=None, help="G-code（預設 = 工件設定檔 toolpath.nc）")
add_case_arg(ap, default="case01_v6")
ap.add_argument("--setup", default=None, choices=["vise", "clamps"], help="夾具（預設 = 設定檔 fixtures）")
ap.add_argument("--video", default=None)
ap.add_argument("--video-every", type=float, default=4.0, help="每幾秒機台時間取一格影片")
ap.add_argument("--keep-going", action="store_true", help="撞到也繼續跑完（列出全部事件）")
ap.add_argument("--report", default=None, help="報告 JSON 路徑")
a = ap.parse_args()

wp = Workpiece.load(a.case)
a.nc = a.nc or wp.ensure_nc()
a.setup = a.setup or (wp.cfg.get("fixtures") if isinstance(wp.cfg.get("fixtures"), str) else "custom")
lines = open(a.nc, encoding="utf-8").read().split("\n")
lines, n_fixed = sanitize_comments(lines)
nc = os.path.splitext(a.report or a.nc)[0] + "_twin_in.nc"
open(nc, "w", encoding="utf-8").write("\n".join(lines))

tw = wp.make_twin(truth=False, fixtures=wp.fixtures(a.setup) if a.setup in ("vise", "clamps") else None)   # 完美對位、伸出 = 名目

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

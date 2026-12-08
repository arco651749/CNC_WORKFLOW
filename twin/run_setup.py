"""
run_setup.py — 上機流程演練（任何工件，讀工件設定檔）：校刀 → 探棒量頂面 → 飛拍全景對位 → 修 G-code → grblHAL 加工 → 刀具檢查 → 比對設計

    python twin/run_setup.py [--case case01_v7s] [--out DIR] [--video] [--no-fault] [--naive]

- 工件、毛坯、刀具、夾具、名目值、模擬用的「真相」（擺放誤差、刀具伸出、斷刀）都在 twin/cases/<名稱>.json（見 workpiece.py）。
- agent 只用名目值：毛坯尺寸、大約放在工作台哪裡、刀具伸出約多少；其餘都要量。
- 探棒：先在名目毛坯中央探一點找到真實頂面，再整面 N × N 網格（一支 G-code），算平均高度、傾斜、平面度。
- 全景：名目毛坯外擴 pano_margin，飛拍 60 mm/s，找出毛坯的實際位置與歪斜 → 設計原點。
- --naive：另外用名目值（不量測）直接跑一次，看會發生什麼。--no-fault：不注入斷刀。
- 輸出 twin/out/cases/<名稱>/setup/：report.json、修好的 G-code（<名稱>_setup.nc）、全景圖、（--video）run.mp4。
"""
import argparse
import json
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from setup_session import SetupSession              # noqa: E402
from gcode_postprocess import sanitize_comments     # noqa: E402
from workpiece import Workpiece, add_case_arg       # noqa: E402


def probe_top(ses, wp):
    """中央種子點 + 整面 N × N 網格（蛇行）。回傳 dict(points, top, plane, flatness, tilt_deg, duration_s)"""
    m = wp.measure
    ox, oy, oz = wp.nominal_origin
    (x0, y0, _), (lx, ly, lz) = wp.stock_min, wp.stock_size
    n, mg = int(m["probe_grid"]), float(m["probe_margin"])
    gx = np.linspace(ox + x0 + mg, ox + x0 + lx - mg, n)
    gy = np.linspace(oy + y0 + mg, oy + y0 + ly - mg, n)
    pts = [(float(x), float(y)) for j, y in enumerate(gy) for x in (gx if j % 2 == 0 else gx[::-1])]
    cx, cy = wp.stock_centre
    seed = ses.probe_points([(ox + cx, oy + cy)], z_top_guess=oz + wp.stock_top + 6)    # 只知道名目高度：預估再高 6（墊板未知）
    z_seed = seed["points"][0]["z"]
    pr = ses.probe_points(pts, z_top_guess=z_seed, clear=float(m["probe_clear"]), back=0.5)
    xyz = np.array([(p["table"][0], p["table"][1], p["z"]) for p in pr["points"]], float)
    A = np.c_[np.ones(len(xyz)), xyz[:, 0], xyz[:, 1]]
    c = np.linalg.lstsq(A, xyz[:, 2], rcond=None)[0]                                     # z = c0 + cx·x + cy·y
    return dict(points=xyz.round(4).tolist(), top=round(float(xyz[:, 2].mean()), 4), plane=[float(v) for v in c],
                flatness=round(float(np.ptp(xyz[:, 2] - A @ c)), 4), range=round(float(np.ptp(xyz[:, 2])), 4),
                tilt_deg=[round(math.degrees(math.atan(c[1])), 4), round(math.degrees(math.atan(c[2])), 4)],
                duration_s=round(seed["duration_s"] + pr["duration_s"], 1))


def measure(ses, wp, log=print):
    """校刀 → 探棒 → 全景；回傳 (量測結果, 每把刀伸出)"""
    T0 = time.time()
    ts = {n: ses.tool_setting(n, wp.nominal_stickout) for n in sorted(wp.tools)}
    log("1 tool setting:", {n: (r["stickout"], r["diameter"], r["tries"]) for n, r in ts.items()})
    pr = probe_top(ses, wp)
    log(f"2 probe {len(pr['points'])} pts: top {pr['top']} range {pr['range']} flatness {pr['flatness']} "
        f"tilt {pr['tilt_deg']} deg ({pr['duration_s']} s machine time)")
    ox, oy, _ = wp.nominal_origin
    mg = float(wp.measure["pano_margin"])
    x0, y0 = ox + wp.stock_min[0] - mg, oy + wp.stock_min[1] - mg
    pano = ses.panorama_fly(x0, y0, x0 + wp.stock_size[0] + 2 * mg, y0 + wp.stock_size[1] + 2 * mg, z_focus=pr["top"])
    st = pano["stock"]
    log("3 panorama:", pano["images"], "images; stock", st["centre"], st["size"], "yaw", st["yaw"], "; fixtures", len(pano["fixtures"]),
        "; defocus", pano["defocus_mm"], "mm;", pano["duration_s"], "s machine time")
    (oxm, oym), yaw_m = ses.origin_from_rect(st, wp.stock_min)
    origin = (oxm, oym, round(pr["top"] - wp.stock_top, 4))
    stick = {n: r["stickout"] for n, r in ts.items()}
    meas = dict(origin=origin, yaw=yaw_m, stickout=stick, tool_setting=ts, probe=pr, stock_rect=st,
                panorama_time_s=pano["duration_s"], panorama_images=pano["images"], blur_um=pano["blur_um_max"],
                fixtures=pano["fixtures"], defocus_mm=pano["defocus_mm"], measure_wall_s=round(time.time() - T0, 1))
    return meas


def main(argv=None):
    ap = argparse.ArgumentParser()
    add_case_arg(ap)
    ap.add_argument("--nc", default=None, help="G-code（預設 = 設定檔 toolpath.nc）")
    ap.add_argument("--out", default=None, help="預設 twin/out/cases/<名稱>/setup")
    ap.add_argument("--video", action="store_true")
    ap.add_argument("--no-fault", action="store_true")
    ap.add_argument("--naive", action="store_true")
    a = ap.parse_args(argv)
    wp = Workpiece.load(a.case)
    nc_in = a.nc or wp.ensure_nc()
    out = a.out or os.path.join(wp.out, "setup")
    os.makedirs(out, exist_ok=True)
    fault = not a.no_fault

    nc_src = os.path.join(out, f"{wp.name}_src.nc")
    lines, _ = sanitize_comments(open(nc_in, encoding="utf-8").read().split("\n"))
    open(nc_src, "w", encoding="utf-8").write("\n".join(lines))
    REPORT = dict(case=wp.name, case_file=wp.path, nc=nc_in, stock=dict(min=wp.stock_min, size=wp.stock_size),
                  truth=dict(origin=wp.true_origin, yaw=wp.true_yaw, stickout=wp.true_stickout,
                             fault=wp.fault if fault else None))

    if a.naive:
        tw = wp.make_twin(truth=True, fault=fault)
        ses = SetupSession(tw, os.path.join(out, "naive"))
        nc_n = ses.adjust_gcode(nc_src, os.path.join(out, f"{wp.name}_naive.nc"), wp.nominal_origin,
                                {n: wp.nominal_stickout for n in wp.tools}, note="nominal values, nothing measured")
        t0 = time.time(); r = ses.run(nc_n)
        REPORT["naive"] = dict(ok=r["ok"], stopped=r["stopped"], first=(r["crashes"] or r["fixture_hits"] or r["out_of_travel"] or [None])[0],
                               wall_s=round(time.time() - t0, 1))
        print("NAIVE:", json.dumps(REPORT["naive"], default=str)[:600])

    tw = wp.make_twin(truth=True, fault=fault)
    ses = SetupSession(tw, out)
    meas = measure(ses, wp)
    nc_adj = ses.adjust_gcode(nc_src, os.path.join(out, f"{wp.name}_setup.nc"), meas["origin"], meas["stickout"], yaw=meas["yaw"])
    err = dict(origin=[round(m - t, 4) for m, t in zip(meas["origin"], wp.true_origin)], yaw=round(meas["yaw"] - wp.true_yaw, 4),
               stickout={n: round(meas["stickout"][n] - wp.true_stickout[n], 4) for n in wp.tools})
    print("4 measured origin", meas["origin"], "yaw", meas["yaw"], "| error vs truth", err)
    t0 = time.time()
    rep = ses.run(nc_adj, video=os.path.join(out, "run.mp4") if a.video else None, video_every_s=4.0, report_dt=0.02)
    print(f"5 run: ok={rep['ok']} stopped={rep['stopped']} errors={rep['controller']['n_errors']} {rep['duration_min']} min "
          f"tool events {rep['tool_events']} wall {time.time() - t0:.0f}s")
    chk = {n: ses.tool_check(n) for n in sorted(wp.tools)}
    print("6 tool check:", {n: (c["status"], c["d_length"]) for n, c in chk.items()})
    cmp_ = wp.compare(tw)
    print("7 result vs design:", cmp_)
    REPORT.update(measured=meas, error=err, setup_nc=nc_adj,
                  run={k: rep[k] for k in ("ok", "stopped", "duration_min", "manual_tool_changes", "crashes", "fixture_hits",
                                           "out_of_travel", "tool_events", "clearance_warnings", "removed_mm3", "video", "controller")},
                  tool_check=chk, result_vs_design=cmp_, log=[dict(what=l["what"], ok=l["ok"], time_s=l["time_s"]) for l in ses.log])
    path = os.path.join(out, "report.json")
    json.dump(REPORT, open(path, "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print("report", path)
    return REPORT


if __name__ == "__main__":
    main()

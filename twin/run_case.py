"""
run_case.py — 一個指令跑完一個工件的整套流程：編程（刀路）→ 刀路驗證 → 對刀 → 工件校正（探棒 + 飛拍）→ 修 G-code → 虛擬加工 → 比對設計 → 準備互動檢視

    python twin/run_case.py case01_v7s                    # 跑整套（G-code 已存在就不重產）
    python twin/run_case.py case01_v7s --regen --verify   # 重新編程，並跑 Stage 2 / 3 刀路驗證
    python twin/run_case.py --new my_part                 # 產生新工件的設定檔範本 twin/cases/my_part.json

工件的一切都在 twin/cases/<名稱>.json（欄位說明見 workpiece.py）。步驟：
  1. toolpath  G-code 不存在（或 --regen）→ 執行設定檔 toolpath.steps（例如 claude_caseXX 的 01 → 05）
  2. verify    （--verify）執行 toolpath.verify（Stage 2 切削模擬、Stage 3 殘料 / 過切）
  3. setup     run_setup.py：校刀 → 探棒 N × N → 飛拍全景 → 原點 / 歪斜 / 伸出寫進 G-code → grblHAL 加工 → 刀具檢查 → 比對設計
  4. record    view_setup.py --record-only：錄好上機量測的播放資料（之後開視窗立即播放）
輸出 twin/out/cases/<名稱>/（setup/report.json、setup/<名稱>_setup.nc、summary.json）。
"""
import argparse
import json
import os
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from workpiece import CASES, Workpiece             # noqa: E402

TEMPLATE = {
    "name": "NAME",
    "_note": "工件說明（尺寸、特徵）",
    "material": "AL6061",
    "toolpath": {
        "_note": "nc = 上機用 G-code；steps = 重新產生它的指令（在 cwd 執行，{freecadcmd}/{python} 自動換成實際路徑）；verify = 刀路驗證。TAG 要和 cfg 的 tag 一致（02/03/05 用它讀 out/stage1_<tag>.json）",
        "nc": "claude_NAME/out/NAME_arc.nc",
        "cwd": "claude_NAME",
        "env": {"CASE_CFG": "cfg.json"},
        "steps": [["{freecadcmd}", "01_generate_toolpath.py"],
                  ["{python}", "05_postprocess.py", "out/NAME.nc", "out/NAME_arc.nc", "TAG"]],
        "verify": [["{freecadcmd}", "02_simulate_cut.py", "out/NAME_arc.nc", "TAG"],
                   ["{freecadcmd}", "03_check_residual.py", "TAG"]]
    },
    "design": {"_note": "設計形狀：.step（建議）或 .FCStd + object（物件 Label）", "file": "test_parts/NAME.step"},
    "stock": {"_note": "毛坯：設計座標最小角 + 尺寸（mm）", "min": [-1, -1, 0], "size": [82, 82, 25]},
    "tools": {"1": {"kind": "flat", "d": 6, "flute": 22}, "2": {"kind": "ball", "d": 6, "flute": 22}},
    "fixtures": "clamps",
    "nominal": {"_note": "agent 知道的：設計原點大約在工作台哪裡 = (−毛坯中心 x, −毛坯中心 y, 110)、刀具伸出名目值", "origin": [-40, -40, 110], "stickout": 40},
    "scenario": {"_note": "模擬用真相（只有 twin 知道）；fault 可刪", "origin_offset": [2.0, -1.5, 2.0], "yaw": 0.5,
                 "stickout": {"1": 41.0, "2": 34.0}},
    "measure": {"probe_grid": 5, "probe_margin": 6, "probe_clear": 2.0, "pano_margin": 10}
}


def new_case(name):
    p = os.path.join(CASES, name + ".json")
    if os.path.exists(p):
        sys.exit(f"已經有 {p}")
    s = json.dumps(TEMPLATE, ensure_ascii=False, indent=2).replace("NAME", name)
    open(p, "w", encoding="utf-8").write(s + "\n")
    print("已建立", p)
    print("下一步：填好 toolpath / design / stock / tools，然後  python twin/run_case.py", name)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("case", nargs="?", help="twin/cases/<名稱>.json 或路徑")
    ap.add_argument("--new", metavar="NAME", help="產生新工件的設定檔範本")
    ap.add_argument("--regen", action="store_true", help="重新產生 G-code（執行 toolpath.steps）")
    ap.add_argument("--verify", action="store_true", help="執行 toolpath.verify（Stage 2 / 3）")
    ap.add_argument("--skip", default="", help="略過步驟，逗號分隔：setup,record")
    ap.add_argument("--video", action="store_true", help="虛擬加工輸出 mp4")
    ap.add_argument("--no-fault", action="store_true", help="不注入斷刀")
    a = ap.parse_args()
    if a.new:
        return new_case(a.new)
    if not a.case:
        ap.error("要給工件名稱（或 --new NAME）")
    skip = set(filter(None, a.skip.split(",")))
    wp = Workpiece.load(a.case)
    os.makedirs(wp.out, exist_ok=True)
    S = dict(case=wp.name, case_file=wp.path, steps={})
    t0 = time.time()
    print(f"=== {wp.name}：1 toolpath")
    nc = wp.ensure_nc(regen=a.regen, verify=a.verify)
    S["steps"]["toolpath"] = dict(nc=nc, regenerated=a.regen, verified=a.verify)
    if "setup" not in skip:
        print(f"=== {wp.name}：3 setup（對刀 → 校正工件 → 修 G-code → 虛擬加工）")
        import run_setup
        argv = ["--case", wp.path] + (["--video"] if a.video else []) + (["--no-fault"] if a.no_fault else [])
        R = run_setup.main(argv)
        S["steps"]["setup"] = dict(report=os.path.join(wp.out, "setup", "report.json"), setup_nc=R["setup_nc"],
                                   error_vs_truth=R["error"], run_ok=R["run"]["ok"], duration_min=R["run"]["duration_min"],
                                   crashes=len(R["run"]["crashes"]), fixture_hits=len(R["run"]["fixture_hits"]),
                                   tool_check={n: c["status"] for n, c in R["tool_check"].items()},
                                   result_vs_design=R["result_vs_design"])
    if "record" not in skip:
        print(f"=== {wp.name}：4 record（互動檢視的播放資料）")
        r = subprocess.run([sys.executable, os.path.join(HERE, "view_setup.py"), "--case", wp.path, "--record", "--record-only"],
                           env=dict(os.environ, PYTHONIOENCODING="utf-8"))
        S["steps"]["record"] = dict(ok=r.returncode == 0, file=os.path.join(wp.out, "view_setup", "record.pkl"))
    S["wall_s"] = round(time.time() - t0, 1)
    S["view"] = {"量測播放": f"python twin/view_setup.py --case {wp.name}  （--probe / --fly 只播一段）",
                 "加工播放": f"python twin/view_twin.py --case {wp.name}",
                 "手動寸動": f"python twin/view_jog.py --case {wp.name}"}
    path = os.path.join(wp.out, "summary.json")
    json.dump(S, open(path, "w", encoding="utf-8"), ensure_ascii=False, indent=1, default=str)
    print(json.dumps(S, ensure_ascii=False, indent=1, default=str))
    print("summary", path)


if __name__ == "__main__":
    main()

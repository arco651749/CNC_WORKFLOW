"""
demo_setup_case01.py — case01 的上機流程演練（相容舊指令）：等於 run_setup.py --case case01_<tag>

    python twin/demo_setup_case01.py [--tag v7s] [--video] [--no-fault] [--naive]

流程與情境都在 run_setup.py 和 twin/cases/case01_<tag>.json（v7s = 縮小版，毛坯 82 × 82 × 25；v6 = 原版，毛坯高 36）。
新工件請寫一份 twin/cases/<名稱>.json，然後用 run_case.py / run_setup.py。
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import run_setup                                    # noqa: E402

argv = sys.argv[1:]
tag = "v7s"
if "--tag" in argv:
    i = argv.index("--tag"); tag = argv[i + 1]; del argv[i:i + 2]
run_setup.main(["--case", f"case01_{tag}"] + argv)

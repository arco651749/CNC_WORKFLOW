"""case01 歸檔：呼叫 ../TOOLS/archive_case.py"""
import os, subprocess, sys
HERE = os.path.dirname(os.path.abspath(__file__))
subprocess.run([sys.executable, os.path.join(HERE, "..", "TOOLS", "archive_case.py"),
                "--summary", os.path.join(HERE, "case_summary_template.md"),
                "--step", os.path.join(HERE, "out", "case01_claude.step"),
                "--gcode", os.path.join(HERE, "out", "case01_v4opt.nc"),
                "--out", os.path.join(HERE, "..", "cnc_cases", "case_01b_hemisphere_boss_claude.md")], check=True)

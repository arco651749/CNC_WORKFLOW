"""
archive_case.py — 組裝自包含 CNC 案例 .md（摘要 + STEP + G-code），回填頂部 AI_AGENT_READING_DIRECTIVE 行號並自檢

    python archive_case.py --summary summary.md --step model.step --gcode final.nc --out ../cnc_cases/case_XX.md

摘要模板可用的佔位符：{SUMMARY_END} {STEP_START} {STEP_END} {GCODE_START} {GCODE_END}
（模板開頭請放 AI_AGENT_READING_DIRECTIVE 區塊，見 FreeCAD_CNC_Workflow.md 第七節）
"""
import argparse


def build(summary_text, step_lines, gcode_lines, step_name="model.step", gcode_name="final.nc"):
    summary = summary_text.rstrip("\n").split("\n")
    n = len(summary)
    sh = ["", "## 附錄 A：原始 3D 模型（STEP）", "", "<details>", f"<summary>展開 STEP（{step_name}）</summary>", "", "```step"]
    st = ["```", "", "</details>"]
    gh = ["", f"## 附錄 B：最終 G-code（{gcode_name}）", "", "<details>", "<summary>展開 G-code</summary>", "", "```gcode"]
    gt = ["```", "", "</details>", ""]
    s0 = n + len(sh) + 1; s1 = s0 + len(step_lines) - 1
    g0 = s1 + len(st) + len(gh) + 1; g1 = g0 + len(gcode_lines) - 1
    rep = {"{SUMMARY_END}": n, "{STEP_START}": s0, "{STEP_END}": s1, "{GCODE_START}": g0, "{GCODE_END}": g1}

    def fill(s):
        for k, v in rep.items():
            s = s.replace(k, str(v))
        return s
    lines = [fill(s) for s in summary] + sh + step_lines + st + gh + gcode_lines + gt
    return lines, rep


if __name__ == "__main__":
    import os
    ap = argparse.ArgumentParser()
    ap.add_argument("--summary", required=True); ap.add_argument("--step", required=True)
    ap.add_argument("--gcode", required=True); ap.add_argument("--out", required=True)
    a = ap.parse_args()
    step = open(a.step, encoding="utf-8").read().rstrip("\n").split("\n")
    gcode = open(a.gcode, encoding="utf-8").read().rstrip("\n").split("\n")
    lines, rep = build(open(a.summary, encoding="utf-8").read(), step, gcode,
                       os.path.basename(a.step), os.path.basename(a.gcode))
    open(a.out, "w", encoding="utf-8", newline="\n").write("\n".join(lines))
    chk = open(a.out, encoding="utf-8").read().split("\n")
    assert chk[rep["{STEP_START}"] - 1] == step[0] and chk[rep["{STEP_END}"] - 1] == step[-1], "STEP 行號錯"
    assert chk[rep["{GCODE_START}"] - 1] == gcode[0] and chk[rep["{GCODE_END}"] - 1] == gcode[-1], "G-code 行號錯"
    print("wrote", a.out, rep)

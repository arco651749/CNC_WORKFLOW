"""
cam_helpers.py — FreeCAD 1.1 無頭 CAM 腳本的避坑輔助函式（需 freecadcmd）

    from cam_helpers import setup_tc, add_tool_controller, timed_recompute, clear_expr, post_grbl

每個函式對應一個實測踩過的坑（見 FreeCAD_CNC_Workflow.md 第四節）：
  setup_tc            進給用 "xxx mm/min" 字串（直接給數字會被當 mm/s → F72000）
  add_tool_controller 先用單把刀建立所有工序，最後才加第二把刀（避開 findToolController UnboundLocalError）
  timed_recompute     單一工序 recompute + 計時；空刀路自動 touch 重算一次並警告（避免整份 doc.recompute 卡死）
  clear_expr          清掉 ExpressionEngine 預設公式（否則 StartDepth/StepDown 會被鎖住）
  recompute_tcs       ToolController 要個別 recompute，否則 G-code 沒有 M6 / M3
  post_grbl           grbl 後處理 + --tool-change（預設不輸出 M6）
  using_tc            Job 已有兩把刀時建立工序（無頭 Create() 會在 findToolController 丟 UnboundLocalError）
"""
import contextlib
import time

import FreeCAD as App


def setup_tc(tc, label, number, dia, rpm, feed, plunge):
    tc.Label = label
    tc.ToolNumber = number
    tc.Tool.Diameter = dia
    tc.SpindleSpeed = rpm
    tc.HorizFeed = f"{feed} mm/min"
    tc.VertFeed = f"{plunge} mm/min"
    return tc


def add_tool_controller(job, shape_id, label, number, dia, rpm, feed, plunge):
    """shape_id: "endmill.fcstd" / "ballend.fcstd" / "bullnose.fcstd" ..."""
    from Path.Tool.toolbit import ToolBit
    import Path.Tool.Controller as PathTC
    tool = ToolBit.from_shape_id(shape_id).attach_to_doc(doc=job.Document)
    tc = PathTC.Create(label, tool=tool, toolNumber=number)
    setup_tc(tc, label, number, dia, rpm, feed, plunge)
    job.Proxy.addToolController(tc)
    return tc


@contextlib.contextmanager
def using_tc(tc):
    """with using_tc(tc1): op = OpProfile.Create("...")
    Job 已有兩把以上刀具時，無頭模式的 Op Create() 會呼叫 PathUtils.findToolController，
    沒有 GUI 可以問使用者而丟 UnboundLocalError。期間暫時讓它直接回傳指定的 tc。"""
    import PathScripts.PathUtils as PathUtils
    orig = PathUtils.findToolController
    PathUtils.findToolController = lambda obj, proxy, name=None: tc
    try:
        yield tc
    finally:
        PathUtils.findToolController = orig


def clear_expr(op, props=("StartDepth", "FinalDepth", "StepDown")):
    for p in props:
        try:
            op.setExpression(p, None)
        except Exception:
            pass


def timed_recompute(op, report=None, min_cmds=5):
    t = time.time()
    op.recompute()
    n = len(op.Path.Commands)
    if n < min_cmds:
        op.touch(); op.recompute(); n = len(op.Path.Commands)
    dt = time.time() - t
    if report is not None:
        report.append(dict(label=op.Label, cmds=n, secs=round(dt, 2)))
    print(f"  {op.Label:30s} cmds={n:7d}  {dt:7.2f}s" + ("   !! EMPTY TOOLPATH" if n < min_cmds else ""))
    return n


def recompute_tcs(job):
    for tc in job.Tools.Group:
        tc.touch(); tc.recompute()


def post_grbl(job, path, extra_args="--no-show-editor"):
    from Path.Post.Processor import PostProcessorFactory
    recompute_tcs(job)
    job.PostProcessorArgs = f"--tool-change {extra_args}".strip()
    res = PostProcessorFactory.get_post_processor(job, "grbl").export()
    gcode = "\n".join(g for _, g in res if g)
    with open(path, "w", encoding="utf-8") as f:
        f.write(gcode)
    return gcode

"""
grblhal_runner.py — 用 grblHAL 模擬器（真正的 grblHAL 韌體，編譯成電腦程式）跑 G-code

    from grblhal_runner import run_gcode, V14_SETTINGS
    res = run_gcode("job.nc", settings=V14_SETTINGS)
    res["errors"]      # [(行號, 原始行, 'error:N')]：控制器會拒收的行
    res["duration_s"]  # 含加減速、轉角降速的真實機台時間（不含人工換刀）
    res["t"], res["xyz"]            # 每 report_dt 秒的軸位置（mm，G-code 座標系）
    res["line"], res["tool"], res["op"]   # 每個取樣點對應的 G-code 行號、刀號、工序

為什麼要它：我們的工時估算是「長度 ÷ 進給」，沒算加減速；也不知道控制器會不會拒收某些指令（例如圓弧半徑對不上 error:33）。
grblHAL 模擬器回答「這份 G-code 交給 grblHAL，它收不收、怎麼走、要多久」，不管切削（切削由高度場模擬負責）。

處理：
  - M6 Tn（人工換刀）在 grblHAL 會停下等操作員按 Cycle Start，模擬器會一直等 → 模擬前改成註解；真機用原檔。
    人工換刀時間另計（manual_tool_change_s）。
  - 軌跡對回 G-code：兩者走的是同一條路徑，以「累積路徑長」對應（gcode_parser 解析的移動 vs 模擬器取樣點）。

模擬器：https://github.com/grblHAL/Simulator（cmake 建置，見 twin/README.md）。執行速度約 5 倍實際時間。
"""
import math
import os
import re
import subprocess
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
from gcode_parser import parse_nc                      # noqa: E402

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from twin_paths import SIM                      # noqa: E402  Windows: ../grblhal-sim/build/grblHAL_sim.exe

# v14 機台（CNC-DESIGN）：每步 0.005 mm（伺服每轉 1000 脈衝、導程 5 mm）、進給上限 100 mm/s。
# 加速度、轉角偏差尚未實測，先用保守值；換成真機 `$$` 的輸出即可。
V14_SETTINGS = {
    "$100": 200, "$101": 200, "$102": 200,          # steps/mm
    "$110": 6000, "$111": 6000, "$112": 6000,       # 最高速度 mm/min（100 mm/s）
    "$120": 500, "$121": 500, "$122": 500,          # 加速度 mm/s²（待實測）
    "$11": 0.01,                                    # junction deviation mm
    "$12": 0.002,                                   # arc tolerance mm
}


TC_DWELL = 0.9                  # 換刀標記：M6 換成這段暫停（模擬器暫停時不輸出取樣，時間軸會跳一段 → 準確知道換刀時刻）
_AX = re.compile(r"([XYZ])\s*([-+]?\d*\.?\d+)", re.I)


def _tool_word(code, last):
    m = re.search(r"T\s*(\d+)", code, re.I)
    return int(m.group(1)) if m else last


def _shift_line(code, shift):
    """G10 L2 / G53 行的 XYZ 值減掉 shift（模擬器原點 = 開始位置，不是機械原點）"""
    up = re.sub(r"\(.*?\)", "", code).upper().replace(" ", "")
    if not (re.search(r"G10L2(?!0)", up) or re.search(r"G53(?![0-9])", up)):
        return code
    k = {"X": 0, "Y": 1, "Z": 2}
    return _AX.sub(lambda m: f"{m.group(1)}{float(m.group(2)) - shift[k[m.group(1).upper()]]:.4f}", code)


def _sanitize(lines, shift=None, tlo=None):
    """模擬用的程式：M6 → 註解 + 換刀標記暫停（避免停在換刀等待）；G10 L2 / G53 平移到模擬器座標；
    tlo={刀號: 刀長補正}：程式本身沒有 G43.1 時，在每個 M6 後補上。回傳 (sim_lines, src_index, tool_changes[(行號, 刀號)])"""
    out, idx, tcs = [], [], []
    has_tlo = any(re.search(r"G43\.1", l, re.I) for l in lines)
    tool = None
    for k, raw in enumerate(lines):
        s = raw.strip()
        if not s:
            continue
        code = re.sub(r"\(.*?\)", "", s.split(";")[0]).upper()
        tool = _tool_word(code, tool)
        if re.search(r"(?<![0-9.])M0?6(?![0-9])", code):
            tcs.append((k + 1, tool))
            out += ["(" + s.replace("(", "[").replace(")", "]") + ")", f"G4 P{TC_DWELL}"]
            idx += [k + 1, k + 1]
            if tlo and not has_tlo and tool in tlo:
                out.append(f"G43.1 Z{tlo[tool]:.4f}"); idx.append(k + 1)
            continue
        if shift is not None:
            s = _shift_line(s, shift)
        out.append(s)
        idx.append(k + 1)
    return out, idx, tcs


def run_gcode(src, settings=None, report_dt=0.01, timeout_s=3600, sim=None, keep_files=False,
              manual_tool_change_s=60.0, start_work=(0.0, 0.0, 0.0), start_machine=None, preamble=(), tlo=None,
              probe_map=None, probe_gate=1):
    """src：.nc 路徑或行的 list。回傳 dict（見檔頭）。
    兩種座標模式：
      工件模式（預設）：start_work = 程式開始時刀尖所在的工件座標。先送 G10 L20 P1 把目前位置設成 start_work，
        輸出的 xyz = 工件座標。
      機械模式（給 start_machine）：程式開始時的機械座標（grblHAL 的 MPos）。G54（G10 L2 P1）、刀長（G43.1）由程式或
        preamble 決定，就像真機控制器裡存的值。輸出 machine = 機械座標，xyz = 機械座標 − G54 − 刀長（近似，只供對照）。
        模擬器從自己的原點出發，所以 G10 L2 / G53 的值會先減掉 start_machine。
    tlo={刀號: 刀長補正}：程式沒有 G43.1 時，在每個 M6 後補上（理想對刀）。
    probe_map=(x0, y0, dx, dy, Zc)：探棒接觸高度圖（機械座標 mm；Zc[j, i] = 在 (x0 + i·dx, y0 + j·dy) 碰到時的機械 Z），
      需打過補丁的模擬器；probe_gate = 探棒放下的 Aux 輸出埠（M64 P1），只有放下時才會觸發。結果在 probes。"""
    sim = sim or SIM
    if not os.path.exists(sim):
        raise FileNotFoundError(f"grblHAL simulator not found: {sim} (see twin/README.md)")
    lines = open(src, encoding="utf-8").read().split("\n") if isinstance(src, str) else list(src)
    shift = tuple(start_machine) if start_machine is not None else None
    prog, src_idx, tcs = _sanitize(lines, shift=shift, tlo=tlo)
    settings = settings or V14_SETTINGS
    head = [f"{k}={v}" for k, v in settings.items()]
    if shift is None:
        sx, sy, sz = start_work
        head.append(f"G10 L20 P1 X{sx:.4f} Y{sy:.4f} Z{sz:.4f}")
    else:
        head += [_shift_line(l, shift) for l in preamble]
    wd = tempfile.mkdtemp(prefix="grblhal_")
    inp = os.path.join(wd, "in.nc")
    with open(inp, "w", encoding="utf-8") as f:
        f.write("\n".join(head + prog) + "\n\x06")       # Ctrl-F：模擬器正常結束
    stp, blk, rsp = (os.path.join(wd, n) for n in ("step.out", "block.out", "resp.out"))
    env = dict(os.environ)
    if probe_map is not None:
        x0, y0, dx, dy, Zc = probe_map
        o = np.array(shift if shift is not None else (0.0, 0.0, 0.0), float)      # 模擬器座標 = 機械座標 − 開始位置
        Zc = np.asarray(Zc, float)
        with open(os.path.join(wd, "probe_map.txt"), "w") as f:
            f.write(f"{x0 - o[0]:.4f} {y0 - o[1]:.4f} {dx:.4f} {dy:.4f} {Zc.shape[1]} {Zc.shape[0]}\n")
            np.savetxt(f, Zc - o[2], fmt="%.4f")
        env["GRBLSIM_PROBE_MAP"] = os.path.join(wd, "probe_map.txt")
        env["GRBLSIM_PROBE_GATE"] = str(probe_gate)
    # 看門狗：模擬器偶爾（CPU 很忙時）會卡住不結束（執行緒競態），依估算時間設逾時、自動重試
    est_s = _estimate_s(src if isinstance(src, str) else None, lines)
    tmo = min(timeout_s, max(60.0, est_s / 2.0 + 60.0))
    attempts = 0
    while True:
        attempts += 1
        with open(inp, "rb") as fin:
            try:
                p = subprocess.run([sim, "-t", "0", "-r", str(report_dt), "-n", "-s", stp, "-b", blk, "-g", rsp],
                                   stdin=fin, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, cwd=wd, timeout=tmo, env=env)
                break
            except subprocess.TimeoutExpired:
                if attempts >= 3:
                    raise RuntimeError(f"grblHAL simulator stalled {attempts} times (timeout {tmo:.0f} s)")
                for n_ in (stp, blk, rsp, os.path.join(wd, "EEPROM.DAT")):
                    try:
                        os.remove(n_)
                    except OSError:
                        pass
    # 回應：開機訊息（GrblHAL ...）之後，第 k 個 ok/error 對應送出的第 k 行（開機前可能有 error:7 之類，不算）
    resp_all = [l.strip() for l in open(rsp, encoding="utf-8", errors="replace") if l.strip()]
    ban = next((i for i, l in enumerate(resp_all) if l.lower().startswith("grblhal")), -1)
    resp = [l for l in resp_all[ban + 1:] if l.startswith(("ok", "error", "ALARM"))]
    errors, alarms = [], [l for l in resp if l.startswith("ALARM")]
    oks = [l for l in resp if l.startswith(("ok", "error"))]
    for k, r in enumerate(oks):
        if r.startswith("error"):
            j = k - len(head)
            if j >= 0 and j < len(prog):
                errors.append((src_idx[j], lines[src_idx[j] - 1].strip(), r))
            else:
                errors.append((None, head[k] if k < len(head) else "?", r))
    # 取樣軌跡（step file：時間, X, Y, Z, A 步數）
    T, P, DOUT = [], [], []
    spm = np.array([settings.get("$100", 200), settings.get("$101", 200), settings.get("$102", 200)], float)
    for l in open(stp, encoding="utf-8", errors="replace"):
        if l.startswith("# dout"):                       # 數位輸出變化（M62–M65，需打過飛拍補丁的模擬器）
            a = l[6:].replace(",", " ").split()
            try:
                DOUT.append((int(a[0]), int(a[1]), float(a[2]), [float(a[3]), float(a[4]), float(a[5])]))
            except (ValueError, IndexError):
                pass
            continue
        if not l.strip() or l.startswith("#"):
            continue
        a = l.replace(",", " ").split()
        try:
            T.append(float(a[0])); P.append([float(a[1]), float(a[2]), float(a[3])])
        except (ValueError, IndexError):
            continue
    T = np.array(T)
    S = (np.array(P) / spm) if P else np.zeros((0, 3))          # 模擬器座標（從開始位置算起）
    t0 = T[0] if len(T) else 0.0
    T = T - t0
    # 換刀標記：取樣時間跳了約 TC_DWELL 秒且沒有移動 → 第 k 次換刀
    # 第一次移動之前的 M6 看不到暫停（模擬器還沒開始取樣）→ 這些換刀直接當成開始時的刀
    first_mv = next((i for i, l in enumerate(prog) if re.match(r"\s*(G0*[0-3](?![0-9])|[XYZ])", re.sub(r"\(.*?\)", "", l), re.I)
                     and _AX.search(re.sub(r"\(.*?\)", "", l))), len(prog))
    n_pre = sum(1 for (l, _) in tcs if src_idx.index(l) < first_mv) if tcs else 0
    gaps = [k for k in range(1, len(T)) if T[k] - T[k - 1] > TC_DWELL - 0.05] if len(T) else []
    tool_seq = np.full(len(T), -1, int)
    if n_pre:
        tool_seq[:] = tcs[n_pre - 1][1] if tcs[n_pre - 1][1] is not None else -1
    tc_idx = gaps[:len(tcs) - n_pre]
    for i, k in enumerate(tc_idx):
        n_ = tcs[n_pre + i][1]
        tool_seq[k:] = n_ if n_ is not None else -1
    tc_found = n_pre + len(tc_idx)
    dwell = TC_DWELL * len(tcs)
    if shift is None:
        XYZ = S + np.array(start_work, float)
        machine = None
        map_start = start_work
    else:
        machine = S + np.array(shift, float)
        g54, h = _offsets(list(preamble) + lines)
        XYZ = machine - np.array(g54) - np.array([0.0, 0.0, h])
        map_start = tuple(np.array(shift) - np.array(g54) - np.array([0.0, 0.0, h]))
    # 飛拍觸發：每個輸出上升沿 = 一次觸發（時間、機械座標或工件座標、脈寬）
    triggers = []
    for k, (port, on, tt, st) in enumerate(DOUT):
        if not on:
            continue
        pos = np.array(st) / spm + (np.array(shift, float) if shift is not None else np.array(start_work, float))
        off = next((d[2] for d in DOUT[k + 1:] if d[0] == port and not d[1]), None)
        triggers.append(dict(port=port, t=round(float(tt - t0), 6), pos=[round(float(v), 4) for v in pos],
                             pulse_ms=round((off - tt) * 1000, 3) if off is not None else None))
    # 探測結果 [PRB:x,y,z:ok]（模擬器座標）→ 機械座標
    probes = []
    for l in resp_all:
        mm = re.match(r"\[PRB:([-\d.]+),([-\d.]+),([-\d.]+)(?:,[-\d.]+)*:(\d)\]", l.strip())
        if mm:
            pos = np.array([float(mm.group(i)) for i in (1, 2, 3)]) + (np.array(shift, float) if shift is not None else 0.0)
            probes.append(dict(pos=[round(float(v), 4) for v in pos], ok=mm.group(4) == "1"))
    res = dict(errors=errors, alarms=alarms, triggers=triggers, probes=probes, responses=len(oks), sent=len(head) + len(prog), attempts=attempts,
               comment_issues=comment_issues(lines),
               returncode=p.returncode, t=T, xyz=XYZ, machine=machine,
               duration_s=max(0.0, float(T[-1]) - dwell) if len(T) else 0.0,
               tool_changes=[l for l, _ in tcs], tool_change_tools=[n for _, n in tcs],
               tool_change_found=tc_found, tool_seq=tool_seq,
               manual_tool_change_s=manual_tool_change_s * len(tcs), workdir=wd if keep_files else None)
    res.update(_map_to_source(src if isinstance(src, str) else None, lines, XYZ, map_start))
    if not keep_files:
        for n in (inp, stp, blk, rsp):
            try:
                os.remove(n)
            except OSError:
                pass
        try:
            os.rmdir(wd)
        except OSError:
            pass
    return res


def _offsets(lines):
    """程式裡最後設定的 G54（G10 L2 P1，機械座標）與 G43.1 刀長（只供 xyz 近似對照）"""
    g54, h = [0.0, 0.0, 0.0], 0.0
    for l in lines:
        up = re.sub(r"\(.*?\)", "", l).upper()
        if re.search(r"G10\s*L2(?!0)\s*P1", up):
            for m in _AX.finditer(up.split("P1", 1)[1]):
                g54["XYZ".index(m.group(1))] = float(m.group(2))
        m = re.search(r"G43\.1\s*Z\s*([-+]?\d*\.?\d+)", up)
        if m:
            h = float(m.group(1))
    return g54, h


def comment_issues(lines):
    """靜態檢查：註解內有巢狀或不成對的括號（grblHAL 回 error:93，之後每一行都拒收），或整行註解提早結束（error:2）。回傳 [(行號, 內容)]"""
    bad = []
    for k, s in enumerate(lines):
        if "(" not in s and ")" not in s:
            continue
        depth, ok = 0, True
        for ch in s:
            if ch == "(":
                depth += 1
                if depth > 1:
                    ok = False
            elif ch == ")":
                depth -= 1
                if depth < 0:
                    ok = False
        if depth != 0:
            ok = False
        st = s.strip()
        if st.startswith("(") and st.find(")") < len(st) - 1:   # 整行註解提早結束，後面的字會被當成 G-code（error:2）
            ok = False
        if not ok:
            bad.append((k + 1, s.strip()[:100]))
    return bad


def _estimate_s(path, lines):
    """長度 ÷ 進給的粗估（秒），給看門狗用"""
    try:
        if path is None:
            fd, path = tempfile.mkstemp(suffix=".nc"); os.close(fd)
            open(path, "w", encoding="utf-8").write("\n".join(lines))
        mv, _ = parse_nc(path, arc_tol=0.01, start_pos=(0.0, 0.0, 0.0))
        return sum(math.dist(m["p0"], m["p1"]) / (m["f"] or 6000.0 if m["g"] else 6000.0) * 60.0 for m in mv)
    except Exception:
        return 600.0


def _map_to_source(path, lines, XYZ, start_work=(0.0, 0.0, 0.0)):
    """以累積路徑長把模擬器取樣點對回 G-code 行號、刀號、工序。"""
    if len(XYZ) == 0:
        return dict(line=np.zeros(0, int), tool=np.zeros(0, int), op=[])
    if path is None:
        fd, path = tempfile.mkstemp(suffix=".nc"); os.close(fd)
        open(path, "w", encoding="utf-8").write("\n".join(lines))
    mv, _ = parse_nc(path, arc_tol=0.002, start_pos=tuple(start_work))
    seg = np.array([math.dist(m["p0"], m["p1"]) for m in mv])
    s_src = np.cumsum(seg)                               # 每個移動結束時的累積長度
    s_sim = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(XYZ, axis=0), axis=1))])
    if s_src[-1] > 0 and s_sim[-1] > 0:
        s_sim = s_sim * (s_src[-1] / s_sim[-1])          # 取樣弦長略短於圓弧：整體比例校正
    k = np.clip(np.searchsorted(s_src, s_sim - 1e-9), 0, len(mv) - 1)
    line = np.array([mv[i]["line"] for i in k]); tool = np.array([mv[i]["tool"] for i in k])
    ops = [mv[i]["op"] for i in k]
    return dict(line=line, tool=tool, op=ops)

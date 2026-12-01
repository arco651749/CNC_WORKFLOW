<!-- AI_AGENT_READING_DIRECTIVE
SUMMARY_LINES: 1-{SUMMARY_END}
RAW_STEP_LINES: {STEP_START}-{STEP_END}
RAW_GCODE_LINES: {GCODE_START}-{GCODE_END}
POLICY: Do NOT read lines > {SUMMARY_END} unless the task explicitly requires inspecting, extracting, or restoring raw STEP geometry or G-code.
-->

> [!IMPORTANT]
> **AI Agent 按需讀取指引**
> - 一般參考與設計複用：只讀 **第 `1 ~ {SUMMARY_END}` 行**。
> - 原始 STEP：**第 `{STEP_START} ~ {STEP_END}` 行**。
> - 完整 G-code（GRBL）：**第 `{GCODE_START} ~ {GCODE_END}` 行**。

# CNC 刀具路徑設計案例 01b：方形底座＋凸半球凸台（Claude 重做版）

> **建立日期**：2026-12-01
> **軟體環境**：FreeCAD 1.1.4（CAM 工作台、opencamlib 2023.01.11、`PathSimulator.PathSim`）
> **後處理器**：`grbl_post`，參數 `--tool-change`（輸出真正的 `M6 T2`）
> **最終驗收**：**ALL PASS (OK)**。全場法向誤差 `[-0.0055, +0.0162] mm`，過切 0 格，快速移動撞刀 0 次，外圍殘牆 0 mm³
> **對照案例**：`cnc_cases/case_01_hemisphere_boss.md`（Antigravity V4）
> **腳本目錄**：`claude_case01/`（01 → 02 → 03 → 05，全部用 `freecadcmd.exe` 無頭執行）

---

## 一、工件、毛坯與刀具（與 Antigravity 相同，方便對照）

| 項目 | 規格 |
| :--- | :--- |
| 底座 | 80 × 80 × 10 mm |
| 凸台 | R25 半球，球心 (40, 40, 10)，頂點 Z = 35 |
| 目標體積 | 96,724.92 mm³ |
| 毛坯 | 82 × 82 × 36 mm（ExtX/Y = ±1、ExtZpos = 1、ExtZneg = 0） |
| T1 | 6 mm 平底刀，12000 RPM，F1200，下刀 F300 |
| T2 | 6 mm 球刀，16000 RPM，F900，下刀 F300 |

## 二、最終 7 道工序（單次換刀 T1 → M6 T2）

| # | 工序 | 刀 | 生成方式 | 關鍵參數 | 為什麼這樣選 |
| :-: | :--- | :-: | :--- | :--- | :--- |
| 1 | `T1_01_TopFacing` | T1 | `MillFace` | Stock + ClearEdges，36 → 35，Base 為肩部平面 | 沒有 Base 時，無頭模式下 MillFace 產出空刀路 |
| 2 | `T1_02_AdaptiveRough` | T1 | `Adaptive` 模型感知（`ModelAwareExperiment`） | Clearing / Outside，StepDown 3，StepOver 25%，StockToLeave 0.3，ZStockToLeave 0.3，**KeepToolDownRatio 0** | 一道工序同時粗銑半球、肩部與外圍圍牆。切削負載恆定，不會整刀滿刃。KeepToolDownRatio 用預設 3 mm 時，會在材料裡用 G0 連接（見第三節 R2） |
| 3 | `T1_03_ShoulderFinish` | T1 | `MillFace` | ExcludeRaisedAreas，10.3 → 10.0，StepOver 30% | 平面精修 |
| 4 | `T1_04_PerimeterFinish` | T1 | `Profile` | Outside，10 → 0，OffsetExtra 0 | Z10 以上沒有零件牆，圍牆已由 Adaptive 清掉，Tier 3 實測外圍殘牆 = 0 |
| 5 | `T1_05_DomeRoot_FlatContour` | T1 | `Custom`（解析） | Z 13 → 10，每層 0.2 mm，刀心半徑 = r_s(z) + 3，G2 順銑整圈 | 球刀做不出球根直角，會留 R3 圓角。由平底刀逐層相切清掉 |
| 6 | `T2_05_UpperDome_Surface` | T2 | `3D Surface` ZigZag | StepOver 6%，SampleInterval 0.5，角度 45°，FinalDepth 19 | 實測準確（殘料 ≤ 0.008 mm），保留 FreeCAD 原生做法 |
| 7 | `T2_06_LowerDome_Spiral` | T2 | `Custom`（解析球面螺旋） | 球心走 R28 球面，θ 50° → 6.15°，3D 步距 0.2535 mm（理論殘料高 0.003 mm），75.5 圈，連續下降，零提刀 | FreeCAD OCL Waterline 實測精度不足（見第三節 R3） |

> 解析工序仍然是 FreeCAD Job 裡的 `Path.Op.Custom`，同樣走 grbl 後處理、PathSim 模擬與三層驗證，不是在 Job 外面另外拼 G-code。

## 三、迭代紀錄（每一輪都由 03 的全場診斷驅動）

| 輪 | 做法 | 03 抓到的問題 | 修正 |
| :-: | :--- | :--- | :--- |
| R0 | 環境探測 | ① 無頭 MillFace 沒有 Base 時刀路為空。② ToolController 不 recompute 就沒有 M6/M3。③ 進給直接給數字會被當 mm/s，G-code 變成 F72000。④ grbl_post 預設不輸出 M6 | ① 加 Base。② 個別 `tc.recompute()`。③ 給 `"1200 mm/min"` 字串。④ 加 `--tool-change` |
| R1 | Adaptive 2 mm + OCL Waterline（取樣 0.25） | Rapid Gouge：Adaptive 第 36833 行的 G0 在 Z 9 深處穿過 2.0 mm 材料。下半球殘料 0.24 mm。球根殘料 0.83 mm | — |
| R2 | KeepToolDownRatio = 0；Waterline 取樣 0.1、LinearDeflection 0.005 | 撞刀歸零。Waterline 殘料只降到 0.11 mm，計算時間 20 s → 123 s。逐點量測：Waterline 球心系統性外偏 +0.04 ~ +0.14 mm，對角方位（±135°）最大。Experimental 演算法產生 0 條刀路 | 判定 OCL Waterline 精度不足，改用解析螺旋 |
| R3 | 解析球面螺旋 + T1 解析球根清角 | ALL PASS，工時 83.0 min | — |
| R4 | Adaptive 層深 3 mm、步距 25% | ALL PASS，工時 55.4 min（後處理後） | 定案 |
| Post | 05_postprocess：依「當下」殘留材料高度場降低 113 次工序內提刀，刪 567 行零長度 G1、壓縮 78 段共線（Adaptive 每次執行輸出略有差異，數字為重構後重跑版） | 重跑 02 + 03：零撞刀，最終高度場與最佳化前逐格比對差 0.0 | 交付 |

## 四、驗證方法（與 Antigravity 的關鍵差異）

1. **模擬的是上機那份 `.nc`**，不是 FreeCAD 內部的 Path。02 先解析 G-code（G2/G3 以 0.0005 mm 弦高插補）再模擬，所以後處理錯誤（F72000、缺 M6）也會被抓到。
2. **雙模擬器**：
   - `PathSim` 體素（0.12 mm）依規範輸出 `CutMaterial_Solid`。
   - 自寫 numpy 高度場 dexel（0.1 mm）。3 軸垂直刀具的結果必定是高度場，所以每一格都是精確的刀具下包絡。
   - PathSim 網格頂點本身有約 ±0.27 mm 的量化雜訊，只能當粗篩，**精確判定以高度場為準**。
3. **全場而不是抽樣**：672,400 格逐格算法向誤差，分成外圍、四角、肩部、球根、下半球、上半球六區，並輸出半徑環剖面。
4. **快速移動撞刀檢查**：每個 G0 執行前，以「當下」材料檢查刀具掃掠是否入料（R1 因此抓到 Adaptive 的 G0 穿料 2 mm）。

## 五、最終驗證數據（`case01_v4opt.nc`）

- **Tier 1**：
  - Facing minZ 35.000。
  - 肩部 minZ 10.000。
  - 外框 Z0，X/Y = [-3.000, 83.000]（剛好 R 偏置）。
  - T2 上半球 maxZ 34.999、minR 0.249。
  - T2 下半球 minZ 10.000、maxR 27.839。
  - 上下重疊 9.45 mm。
- **Tier 2**：
  - 過切 0 格（最小法向誤差 −0.0055 mm，門檻 −0.010）。
  - Rapid Gouge 0。
  - PathSim 交叉驗證 PASS。
- **Tier 3**：
  - 外圍 / 四角 / 肩部 / 球根殘料皆 0.0000 mm。
  - 下半球最大殘料 +0.0162 mm，位置 z = 12.38（球刀接觸極限下緣）。
  - 上半球最大殘料 +0.0080 mm。
- **估算工時**：55.4 min（切削 54.0 + 快移 1.4，G0 以 3000 mm/min 估）。G-code 50,533 行。

## 六、同一把尺量 Antigravity V4 的 G-code（02/03 原封不動跑 `case_01_hemisphere_boss.md` 附錄的 G-code）

| 指標 | Antigravity V4 | Claude 01b |
| :--- | :--- | :--- |
| 過切（全場，門檻 −0.010 mm） | **NG**：7,164 格（約 72 mm²），最深 −0.0155 mm，位置 (20.35, 37.75, 25.27) | 0 格（最小 −0.0055） |
| 下半球最大殘料 | **+0.082 mm**，位置 z ≈ 12.0（球根帶 z 10~12.7，原驗證只抽樣到 r ≤ 24.5，沒有量到這一帶） | +0.016 mm |
| 上半球最大殘料 | +0.0045 mm | +0.0080 mm |
| 外圍 / 肩部 / 球根平面 | 全 0 | 全 0 |
| Rapid Gouge | 0 | 0（R1 曾抓到 1 次，已修） |
| 估算工時 | **34.8 min** | 55.4 min |
| G-code 行數 | 11,703 | 50,533 |
| 粗銑策略 | Waterline 3 mm + MillFace 肩部 5 mm / 50%（重負載） | Adaptive 3 mm / 25%（恆定負載） |
| 下半球精修 | 51 層解析 G2 等高（每層有下刀接痕） | 75.5 圈解析球面螺旋（無接痕、等 3D 步距） |
| 球根直角 | 無專門工序 | T1 平底刀 16 層相切等高 |

## 七、可複用結論

1. FreeCAD 1.1 的 **OCL Waterline 在球面上有 0.04 ~ 0.14 mm 的系統性外偏**，對角方位最大。公差要求 < 0.05 mm 時，不能只靠它做陡壁精修；解析曲面可改用 Custom 解析刀路。
2. **球刀做不出凸台根部直角**：最後一層球刀只能讓刀尖碰到 Z10，接觸點在 z = 12.68；這中間要由平底刀逐層相切清掉。驗證時必須涵蓋 r → 25 的球根帶。
3. **Adaptive 預設 KeepToolDownRatio = 3 mm** 會在連接失敗時用 G0 穿過材料（log 會出現 "Unable to resolve tool down linking path"）。務必設 0，或做 G0 撞刀檢查。
4. 無頭腳本務必做的事：
   - `tc.recompute()`。
   - 進給給 `"xxx mm/min"` 字串。
   - grbl 加 `--tool-change`。
   - MillFace 要給 Base。
   - 大網格 `makeShapeFromMesh` 會讓 freecadcmd 崩潰（0xC0000005），先 decimate 再轉。

## 八、檔案索引

- 腳本：
  - [01_generate_toolpath.py](../claude_case01/01_generate_toolpath.py)
  - [02_simulate_cut.py](../claude_case01/02_simulate_cut.py)
  - [03_check_residual.py](../claude_case01/03_check_residual.py)
  - [05_postprocess.py](../claude_case01/05_postprocess.py)
  - 通用模組（解析刀路、G-code 解析、高度場模擬、三層驗證、後處理、歸檔）已移至 [TOOLS/](../TOOLS/)，見 FreeCAD_CNC_Workflow.md 第八節
- 設定：`claude_case01/cfg_v4.json`（以環境變數 `CASE_CFG` 傳入）
- 成果：
  - `claude_case01/out/case01_v4.FCStd`（Job 與刀路）
  - `case01_v4opt.nc`（最終 G-code）
  - `case01_v4opt_compare.FCStd`
  - `errormap_v4opt.png`

---
{SUMMARY_TAIL}

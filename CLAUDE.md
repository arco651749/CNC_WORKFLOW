# CNC_WORKFLOW：給 AI agent 的入口

這個 repo 是「拿到一個工件 → 編程 → 驗證 → 對刀 → 校正工件 → 虛擬加工」的完整流程，機台是 v14 CNC（虛擬機台在 `twin/`）。

## 使用者給一個新工件時，照這個順序做

1. **先讀流程文件，不要憑印象做**
   - 編程：`FreeCAD_CNC_Workflow.md`。必讀第一章（三階段閉環、Stage 0 必問）、第二／三章（刀路選擇）、第四章 Gotchas。
   - 之後的流程：`twin/PROGRAMS.md` 的「換一個新工件：照這個流程」。
2. **Stage 0 必問**：寫刀路前，先問使用者 `FreeCAD_CNC_Workflow.md` Stage 0 表格裡的問題（外框要不要銑、底部留肉厚、曲面走法…），還有材料、夾持方式、可用刀具。答案寫進案例的 cfg。
3. **開工件設定檔**：`python twin/run_case.py --new <工件>`，填 `twin/cases/<工件>.json`（欄位說明在 `twin/workpiece.py` 開頭，範例 `twin/cases/test01.json`、`case01_v7s.json`）。
   - `design` 直接指向客戶的 STEP 最單純。
   - `nominal.origin` = (−毛坯中心 x, −毛坯中心 y, 110)。
   - 毛坯頂面要在台面上約 28 mm 以內（相機對焦範圍），否則全景只能離焦拍。
4. **編程**：開 `claude_<工件>/`（01 產生刀路、02 切削模擬、03 殘料／過切、05 後處理、06 歸檔）。範本：
   - 客戶給 STEP 的一般工件 → **`claude_test01/`**（STEP 讀進來、設計高度場當目標，平面 + 垂直壁 + 圓角）。
   - 球面（半球、球冠）→ `claude_case01/`（解析目標，`dome_spiral`）。
   - 範本的 `03_check_residual.py` 裡目標幾何、Tier 1 規則、分區公差都是那個工件專屬的，**要依新工件重寫**，不是只改參數。
   - tag 要一致：01 的 cfg tag、05 的第 3 個參數、02 / 03 的 tag（02 / 03 / 05 用它讀 `out/stage1_<tag>.json`）。
   - 通用邏輯 `import` 自 `TOOLS/`，案例資料夾只放這個工件專屬的東西。
   - 設計形狀存成 FCStd 的 `Target` 物件或 STEP，給設定檔的 `design` 用。
   - Stage 3 不過就回頭改 01，直到零過切、殘料達標。
5. **一鍵跑完上機流程**：`python twin/run_case.py <工件> --regen --verify`。
   - 依序：對刀 → 探棒量頂面 → 飛拍校正工件 → 修 G-code → grblHAL 虛擬加工 → 刀具檢查 → 比對設計。
   - 結果看 `twin/out/cases/<工件>/summary.json` 和 `setup/report.json`。
6. **回報使用者**：量測誤差、撞機／撞夾具、工時、斷刀檢查、和設計的差異；上機用的是 `setup/<工件>_setup.nc`。
7. **歸檔**：照 `FreeCAD_CNC_Workflow.md` 第七章寫 `cnc_cases/case_XX.md`（`TOOLS/archive_case.py`）。

## 規則

- **不要為新工件改 `twin/` 的程式**。工件差異（毛坯、刀具、夾具、擺放、量測參數）一律寫進設定檔；真的缺功能才改 twin，而且要讓所有工件都能用。
- 讀 `cnc_cases/*.md` 只讀頂部 `SUMMARY_LINES`，不要整份讀進來（STEP、G-code 有數萬行）。
- 機台顯示只畫 CNC 本體（`view_common.hide_stand`）；MuJoCo 畫面上的文字用英文（字型沒有中文）。
- `CNC DESIGN` repo 的 v14 網格含廠商模型，只限內部使用，不要提交或公開。
- Windows 原生環境：Python `C:\Python312\python.exe`、FreeCAD `C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe`；終端機先設 `PYTHONIOENCODING=utf-8`。設定與實測見 `twin/windows/README_windows.md`。

# 虛擬機台模擬流程：程式一覽

用 v14 虛擬機台模擬 CNC 的校正、工件對位與加工流程時，會用到的程式。分三層：直接執行的入口程式、負責各項功能的模組、外部軟體與機台模型。
路徑都相對於 CNC_WORKFLOW。最常用的入口：整套流程跑 `twin/run_case.py <工件>`，看畫面跑 `twin/view_setup.py --case <工件>`。

## 換一個新工件：照這個流程

每個工件一份設定檔 `twin/cases/<工件>.json`，裡面有：
- 刀路怎麼產生；
- 設計形狀；
- 毛坯；
- 刀具；
- 夾具；
- 名目擺放位置；
- 模擬用的擺放誤差；
- 量測參數。

欄位說明在 `twin/workpiece.py` 開頭。之後所有程式都讀它，不用改程式。

| 步驟 | 做什麼 | 指令 / 檔案 |
| :--- | :--- | :--- |
| 1. 開設定檔 | 產生範本，填毛坯、刀具、夾具、名目位置 | `python twin/run_case.py --new <工件>` → 編輯 `twin/cases/<工件>.json` |
| 2. 編程 | 照 `FreeCAD_CNC_Workflow.md`，以 `claude_test01/`（STEP 一般工件）或 `claude_case01/`（球面）為範本開 `claude_<工件>/`，03 的目標與規則要依工件重寫：建模型（設計形狀存成 FCStd 的 `Target` 或 STEP）、`01_generate_toolpath.py` 選工序與參數、`05_postprocess.py` 後處理。**這一步依工件形狀而定，要逐件規劃**（AI agent 照流程文件做） | 設定檔 `toolpath.steps` 寫上這些指令 |
| 3. 刀路驗證 | Stage 2 切削模擬、Stage 3 殘料與過切，不過就回步驟 2 | 設定檔 `toolpath.verify` |
| 4. 一鍵跑完 | 編程 → 驗證 → 對刀 → 探棒量頂面 → 飛拍校正工件 → 修 G-code → 虛擬加工 → 刀具檢查 → 比對設計 → 錄好播放資料 | `python twin/run_case.py <工件> --regen --verify` |
| 5. 看結果 | `twin/out/cases/<工件>/summary.json`（摘要）、`setup/report.json`（完整報告）、`setup/<工件>_setup.nc`（修好的上機程式） | — |
| 6. 看畫面 | 量測播放、加工播放、手動寸動 | `view_setup.py --case <工件>`、`view_twin.py --case <工件>`、`view_jog.py --case <工件>` |

步驟 4 的對刀、校正工件、虛擬加工對任何工件都通用；只有步驟 2 的編程要依形狀規劃。
現有設定檔：`case01_v7s`（縮小版半球，預設）、`case01_v6`（原版）、`test01`（STEP 一般工件：底座 + 圓柱凸台 + R3 圓角，Sonnet subagent 照文件從零做出來的）。

## 一、流程總表（照實際上機的順序）

| 階段 | 做什麼 | 主要程式 | 用到的模組 |
| :--- | :--- | :--- | :--- |
| 0. 準備機台模型 | v14 機台匯出成 MuJoCo 網格，抽出描邊資料 | CNC DESIGN 的 `freecad/v14/26_export_mujoco_v14.py`、`sandbox/build_mjcf.py`；`twin/fc_edges.py`；Windows 一鍵設定 `twin/windows/setup_windows.ps1` | FreeCAD |
| 1. 產生刀路 | 從 CAD 產生 G-code，後處理最佳化 | `claude_case01/01_generate_toolpath.py` → `05_postprocess.py` | `TOOLS/cam_helpers`、`dome_spiral`、`surface_spiral`、`cl_paths`、`analytic_paths`、`gcode_postprocess` |
| 2. 刀路驗證（不含機台） | 切削模擬、殘料與過切檢查 | `claude_case01/02_simulate_cut.py`、`03_check_residual.py` | `heightmap_sim`、`pathsim_runner`、`residual_check`、`target_heightmap`、`gcode_parser` |
| 3. 校刀（機台校正） | 相機透過稜鏡量刀具伸出長，順便檢查斷刀 | `twin/setup_session.py` | `cnc_twin`、`camera_optics` |
| 4. 量工件高度與平面度 | 探棒 5×5 網格連續探測，算出傾斜與翹曲 | `twin/probe_grid.py` | `grblhal_runner`、`machine_path` |
| 5. 工件對位 | 相機飛拍全景（M62/M63 觸發），算出原點和歪斜角 | `twin/fly_capture.py` | `grblhal_runner`、`camera_optics`、`machine_path` |
| 6. 修正 G-code | 量到的原點、伸出長和 XY 旋轉寫進程式（G10 L2、G43.1） | `twin/run_setup.py --case <工件>`（串起 3～7；`demo_setup_case01.py` 是 case01 的相容入口） | `setup_session`、`workpiece` |
| 7. 虛擬加工與干涉檢查 | grblHAL 跑真正的韌體，沿實際軌跡在機台上檢查碰撞，並模擬切削，最後比對設計 | `twin/run_setup.py`（量測後加工）、`twin/demo_case01.py --case <工件>`（完美對位，可輸出 mp4）、`twin/fc_twin.py`（FreeCAD 實體版，比較精確） | `cnc_twin`、`grblhal_runner`、`heightmap_sim` |
| 8. 歸檔 | 摘要、STEP、G-code 組成一份案例 .md | `claude_case01/06_archive_case.py` | `TOOLS/archive_case` |

## 二、看畫面用的檢視程式

| 程式 | 用途 | 操作 |
| :--- | :--- | :--- |
| `twin/view_setup.py` | 播放上機量測：校刀 → 探棒 → 飛拍。`--probe` 只播探棒、`--fly` 只播飛拍、`--warp 0.3` 讓毛坯翹曲 | 空白鍵暫停、`+`/`-` 調速、`R` 重播、`C` 跟隨、`E` 描邊、`J` 手動寸動 |
| `twin/view_twin.py` | 播放加工，毛坯邊播邊切 | 同上 |
| `twin/view_jog.py` | 只有手動寸動，自己移動 X/Y/Z 看干涉 | 方向鍵、PageUp/PageDown、`[` `]` |
| `twin/fc_render.py` | 用 FreeCAD 出一張機台加上切削後毛坯的靜態圖 | — |
| `twin/view_common.py` | 上面幾支共用：只畫 CNC 本體、光影、描邊、寸動 | — |

## 三、核心模組（被上面呼叫，不直接執行）

| 模組 | 角色 |
| :--- | :--- |
| `twin/run_case.py` | 一鍵流程：編程 → 驗證 → 上機流程 → 錄播放資料；`--new` 產生新工件設定檔 |
| `twin/workpiece.py` | 讀工件設定檔：建虛擬機台、夾具、斷刀情境、重產 G-code、設計高度場與加工結果比對 |
| `twin/design_heightmap.py` | 設計形狀（FCStd / STEP）→ 高度場（freecadcmd，自動呼叫並快取） |
| `twin/cnc_twin.py` | 虛擬機台本體：載入 v14、刀具、毛坯、夾具 |
| `twin/grblhal_runner.py` | 呼叫 grblHAL 模擬器跑 G-code，取回真實軌跡和時間 |
| `twin/machine_path.py` | 座標換算、表面高度、沿軌跡檢查碰撞 |
| `twin/camera_optics.py` | 俯視相機的景深模糊 |
| `twin/twin_paths.py` | Windows 和 Linux 的路徑設定 |
| `TOOLS/heightmap_sim.py` | 高度場切削模擬，加上快速移動撞刀檢查 |
| `TOOLS/gcode_parser.py` | 解析 G-code |

## 四、外部軟體與模型

| 項目 | 用途 |
| :--- | :--- |
| FreeCAD 1.1 | 產生刀路、匯出網格、實體干涉檢查 |
| grblHAL 模擬器（`grblHAL_sim.exe`，加了 Windows 補丁） | 真正的控制器韌體，負責時間、加減速、探棒、M62 觸發 |
| MuJoCo 3.16 | 機台運動、渲染、碰撞偵測 |
| CNC DESIGN repo 的 v14 模型與 sandbox | 機台幾何。含廠商模型，只限內部使用 |

安裝與指令細節見 [README.md](README.md) 和 [windows/README_windows.md](windows/README_windows.md)。

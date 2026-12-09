# twin：v14 CNC 虛擬機台（grblHAL 模擬器 + MuJoCo）

讓 AI agent（或人）在電腦裡把整個加工過程先跑一遍：**真正的 grblHAL 韌體**決定控制器收不收、實際怎麼走、要多久；
**MuJoCo 裡的 v14 機台**（CNC-DESIGN 的模型）照著軌跡移動，逐點檢查刀桿、ER11 螺帽、主軸、相機、探針有沒有撞到毛坯、夾具、工作台，
同時用高度場把毛坯切掉，輸出報告與影片。

> 校正、工件對位、加工各階段用到哪些程式：見 [PROGRAMS.md](PROGRAMS.md)。

```
G-code ──► sanitize_comments（error:93 防呆）──► grblHAL 模擬器（0.005 mm/step，$100–102 = 200）
                                                   │  每 report_dt 秒的軸位置、ok/error、時間
                                                   ▼
                     MuJoCo v14 機台 ◄── 工件座標 → 機台軸（依刀具伸出長）
                     │  毛坯 hfield 跟著切削更新、刀具/夾具幾何、碰撞分類、行程檢查
                     ▼
                     報告 JSON（crash / fixture_hit / out_of_travel / clearance / controller errors / 工時）＋ mp4
```

| 檔案 | 內容 |
| :--- | :--- |
| `grblhal_runner.py` | `run_gcode(nc, settings)`：跑 grblHAL 模擬器，回傳拒收行、警報、軌跡、真實工時，軌跡對回 G-code 行號／刀號／工序 |
| `cnc_twin.py` | `CNCTwin`：機台 + 刀具 + 毛坯 + 夾具，`run_gcode()` 試機，`render()` 截圖 |
| `setup_session.py` | `SetupSession`：上機前量測與加工中檢查（稜鏡校刀、探棒量高、相機全景、修 G-code、刀具檢查） |
| `run_case.py` | **一鍵流程（任何工件）**：讀 `cases/<工件>.json` → 編程（必要時重產 G-code）→ 刀路驗證 → `run_setup` → 錄播放資料；`--new <工件>` 產生設定檔範本 |
| `workpiece.py` / `cases/*.json` | 工件設定檔：毛坯、刀具、夾具、名目位置、模擬真相（擺放誤差、伸出、斷刀）、刀路指令、設計形狀；欄位說明在 `workpiece.py` 開頭 |
| `run_setup.py` | 完整上機流程演練（任何工件，`--case`）：毛坯位置、歪斜、墊板、刀長都未知，agent 自己量（含斷刀故障注入），加工後比對設計 |
| `demo_case01.py` | 整支程式試機（`--case`，預設 case01_v6；`--setup vise|clamps`，完美對位） |
| `fly_capture.py` | 相機飛拍：產生蛇行掃描 + `M62/M63` 觸發的 G-code（可單獨給真機用）；twin 上在實際觸發位置拍照、拼接、找邊 |
| `probe_grid.py` | 探棒連續探測：一支 G-code 探完所有點（`G38.2` 快探 + 慢探）；twin 上由模擬器回報 `[PRB]` |
| `machine_path.py` | 量測程式共用：相機／探棒 ↔ 機台軸換算（只用 manifest）、twin 表面高度、沿 grblHAL 軌跡檢查碰撞 |
| `demo_setup_case01.py` | case01 的相容入口：`--tag v7s` = `run_setup.py --case case01_v7s` |
| `fc_twin.py` / `fc_render.py` | FreeCAD 版：同一個 grblHAL 軌跡在 v14 FreeCAD 實體上檢查干涉；FreeCAD GUI 出圖（xvfb） |

## FreeCAD 版（`fc_twin.py`）：同一個 grblHAL 軌跡，直接在 v14 的 FreeCAD 實體上檢查

不用 MuJoCo、不用匯出網格：`freecadcmd` 直接開 CNC-DESIGN 的 `CNC_v14_base.FCStd`，零件依 `12_toolhead_check_v14.py` 的分類跟著軸移動。
API 和報告格式與 `CNCTwin` 相同（`set_tools` / `set_stock` / `add_fixture` / `run_gcode`），沒有相機／探棒（量測用 MuJoCo 版的 `SetupSession`）。

```bash
LANG=C.UTF-8 QT_QPA_PLATFORM=offscreen /opt/freecad11/bin/freecadcmd twin/fc_twin.py
```

```bash
FC_FAULT=stickout LANG=C.UTF-8 QT_QPA_PLATFORM=offscreen /opt/freecad11/bin/freecadcmd twin/fc_twin.py
```

```bash
FC_AXES="9.765,-62.265,-24.35" FC_ZOOM=160 xvfb-run -a -s "-screen 0 1600x1200x24" /opt/freecad11/bin/freecad twin/fc_render.py
```

- 第一個：縮小版 case01（v7sarc）完美對位試機，輸出 `twin/out/fc_case01_v7s/`（`report.json`、`final.npz`、grblHAL 軌跡快取 `grbl.pkl`，再跑只要檢查那段）。
- 第二個：故障注入，T1 實際伸出 41.27、程式用名目 40 → 第 15609 行（T1_08 外框粗切）刀刃切進工作台，停下回報 `crash`。
- 第三個：FreeCAD GUI 在虛擬螢幕上畫機台在某個姿勢 + 切削後毛坯（`FC_AXES` = 軸 X,Y,Z；`FC_ZOOM` = 拉近到刀尖的視野高度 mm）。

干涉做法：每個姿勢先用 numpy 一次比完所有主軸頭 × 工作台零件的包圍盒（含 0.5 mm margin），只有重疊的零件對才做 B-rep `distToShape`；
毛坯（一直在變）不轉實體，主軸頭零件表面取樣成 ≤ 0.5 mm 點雲和切削高度場比。凹形零件照 CAD 形狀算，不需要 `MIRROR_BRACKET_BOXES` 這種手補。

同一支程式（case01 v7sarc，毛坯 82 × 82 × 25，四個壓板，Ø6 刀伸出 40）兩個版本的比較：

| | MuJoCo 版 | FreeCAD 版 |
| :--- | :--- | :--- |
| 結果 | ok，38.82 min，0 撞機 | ok，38.81 min，0 撞機 |
| 最近距離警告 | T1 刀刃 vs 台面 0.15 mm（第 15609 行） | 同（第 15609 行） |
| 切除體積 | 121680.4 mm³ | 121680.4 mm³ |
| grblHAL 模擬 | 371 s | 426 s（同一個模擬器，CPU 負載不同） |
| 檢查（6 萬個姿勢） | 75 s | 240 s（B-rep 精確檢查只有 866 次、10.5 s；毛坯點雲 67 s） |
| 幾何 | 網格凸包（凹形零件要手補方塊） | CAD 實體原樣 |
| 相機／探棒／分割影像 | 有 | 沒有 |

結論：碰撞判定兩者一致，FreeCAD 版約慢 3 倍但用的就是設計檔本身（設計改了不用重新匯出網格、不會有凸包誤判）；
量測（校刀、探棒、全景）只有 MuJoCo 版能做。建議：上機流程用 MuJoCo 版，設計變更後或 MuJoCo 版報出貼邊／撞機時用 FreeCAD 版確認。

## 安裝（Linux / WSL；雲端容器已驗證）

```bash
sudo apt-get install -y cmake gcc make libegl1 libgl1 libosmesa6
```

```bash
pip install mujoco numpy pillow imageio imageio-ffmpeg
```

grblHAL 模擬器（https://github.com/grblHAL/Simulator，已測 commit c788429，核心 20250518）：

```bash
git clone --recursive https://github.com/grblHAL/Simulator.git grblhal-sim && cd grblhal-sim && mkdir -p build && cd build && cmake .. -DCMAKE_BUILD_TYPE=Release && make -j4
```

量測補丁（`patches/grblhal_sim_measure.patch`，改 `src/driver.c`、`src/grbl_interface.c`）：
- **4 個數位輸出**（Aux 0–3，`M62`–`M65 P0..3`）：每次變化寫進 step 檔（`# dout 埠 0|1 時間 X, Y, Z 步數`）→ 飛拍觸發、探棒放下。
- **探棒接觸**：環境變數 `GRBLSIM_PROBE_MAP` = 接觸高度圖（機械座標），Z 低於該點高度時 probe 腳位 ON；`GRBLSIM_PROBE_GATE`（預設 1）=
  只有 Aux 1 ON（探棒放下）時才會觸發。`G38.2` 因此和真機一樣停在接觸點並回報 `[PRB:...]`。
- 不打補丁也能跑加工模擬，只是 `M62`/`M64` 會被拒收、探測會失敗。

```bash
cd grblhal-sim && git apply /path/to/CNC_WORKFLOW/twin/patches/grblhal_sim_measure.patch && cd build && make -j4
```

機台模型（CNC-DESIGN repo，v14）：匯出網格並建 MJCF（**網格含廠商模型，僅限內部使用，不要提交或公開**）：

```bash
cd cnc-design && CNC_ROOT=$PWD /opt/freecad/bin/freecadcmd freecad/v14/26_export_mujoco_v14.py && python3 sandbox/build_mjcf.py
```

環境變數：

| 變數 | 預設 | 用途 |
| :--- | :--- | :--- |
| `GRBLHAL_SIM` | `/home/user/grblsim/grblhal-sim/build/grblHAL_sim` | 模擬器執行檔 |
| `CNC_DESIGN_ROOT` | `/home/user/arco651749/cnc-design` | CNC-DESIGN checkout |
| `MUJOCO_GL` | Linux `egl`、Windows `glfw` | 無頭渲染；互動檢視由 `twin_paths.use_gl()` 依平台與有無顯示器自動選（見「互動檢視」） |

## 使用（agent API）

```python
import sys; sys.path.insert(0, "twin")
from cnc_twin import CNCTwin

tw = CNCTwin()                                   # 載入 v14 機台；settings 預設 V14_SETTINGS
tw.set_tools({1: dict(kind="flat", d=6, flute=22, stickout=40),
              2: dict(kind="ball", d=6, flute=22, stickout=40)})       # stickout = 伸出 ER11 螺帽的長度
tw.set_stock(size=(82, 82, 36), work_min=(-1, -1, 0),                 # 工件座標下的毛坯
             work_origin_table=(-40, -40, 110))                       # G54 原點在工作台座標的位置（台面 z 110）
tw.add_fixture("jaw_left", size=(12, 100, 8), centre_work=(-7, 40))   # 方塊夾具，底面預設 = 毛坯底
rep = tw.run_gcode("job.nc", video="run.mp4", stop_on_crash=True)
```

報告欄位：

| 欄位 | 意義 |
| :--- | :--- |
| `ok` | 沒有撞機、切到夾具、超行程、控制器拒收、警報 |
| `stopped` | 第一次出事就停時的原因：`crash` / `fixture_hit` / `out_of_travel` |
| `controller.errors` | `[(行號, 原始行, 'error:N')]` grblHAL 拒收的行（例如 error:93 註解括號、error:33 圓弧） |
| `crashes` / `fixture_hits` | 時間、G-code 行號、工序、刀號、工件座標、機台軸、碰到的零件對 |
| `out_of_travel` | 超出 X ±182.5、Y −250..150、Z ±50 的軸 |
| `clearance_warnings` | 沒撞但距離 < 0.5 mm 的零件對（最小距離） |
| `duration_min` | grblHAL 算的真實機台時間（含加減速，不含人工換刀） |
| `manual_tool_changes` | M6 次數（每次另計 60 s） |
| `removed_mm3` | 切除體積（0.5 mm 高度場） |

碰撞分類：刀刃 vs 毛坯 = 切削（正常）；刀刃 vs 夾具 = `fixture_hit`；其他工具頭零件 vs 毛坯／夾具／工作台 = `crash`。

其他可用：`tw.axes_for(x, y, z, tool)`（工件座標 → 機台軸）、`tw.work_of_axes(axes, tool)`、`tw.render("shot.png")`、
`tw.sb`（CNC-DESIGN `CNCSandbox`：`tool_at`、`probe_at`、`camera_over`、`capture`…）。

## 上機流程（`SetupSession`）

v14 有相機（遠心鏡頭，俯視）、稜鏡（台面左後角，把相機視線折 90° 看刀子側面）、探棒（MXH 滑台伸出 60 mm）。
twin 保管「真相」（毛坯實際位置、歪斜、刀具實際伸出長、會不會斷刀），agent 只知道名目值，要自己量：

| 步驟 | 方法 | 輸出 |
| :--- | :--- | :--- |
| 1. 校刀 | 開稜鏡蓋，刀尖移到稜鏡前，相機拍刀子側面；看不到刀尖就搜尋 | 伸出長（= `G43.1 Z`）、直徑、靜態偏心 |
| 2. 量工件高度 | `probe_points`：一支 G-code 連續探多點（G38.2 快探 + 慢探，`probe_grid.py`） | 頂面 z（平面度）→ G54 Z |
| 3. 拍全景 | `panorama_fly`：飛拍 60 mm/s（M62/M63 觸發，`fly_capture.py`），依觸發位置拼接、顏色分類、最小外接矩形 | 毛坯中心、尺寸、歪斜角；夾具位置 |
| 4. 修 G-code | 開頭 `G10 L2 P1`（G54）、每個 M6 後 `G43.1 Z`、歪斜時旋轉 XY 與 I/J | 上機用 `.nc` |
| 5. 加工 | grblHAL 模擬器 + 機台（`run_gcode(setup="program")`：控制器狀態全由 G-code 決定） | 碰撞、工時、切削結果 |
| 6. 刀具檢查 | 回稜鏡再拍一次，和校刀值比較 | `ok` / `broken_or_chipped` / `pulled_out` / `diameter_changed` |

```python
from setup_session import SetupSession
ses = SetupSession(tw, "out_dir")
ts = {n: ses.tool_setting(n, stickout_guess=40) for n in (1, 2)}
top = ses.probe_z(x, y, z_above=170)
pano = ses.panorama(x0, y0, x1, y1, z_focus=top)
(ox, oy), yaw = ses.origin_from_rect(pano["stock"], stock_min_design=(-1, -1, 0))
nc = ses.adjust_gcode("job.nc", "job_setup.nc", (ox, oy, top - 36), {n: t["stickout"] for n, t in ts.items()}, yaw=yaw)
rep = ses.run(nc)
chk = ses.tool_check(2)
```

所有量測移動都經 sandbox 每 0.5 mm 檢查碰撞（量測時撞到也會停下並回報）。

機台座標約定：grblHAL 機械座標（MPos）= 軸 X、−Y、Z（Y 軸動的是工作台）；`G10 L2 P1` 的值 = `CNCTwin.g54_for(設計原點的工作台座標)`；
刀長補正 = 伸出 ER11 螺帽的長度（`G43.1 Z+伸出長`）。

量測時發現的機台限制：
- **相機焦平面最高只到台面上 30 mm**（Z +50）。原版 case01 毛坯 36 mm 高，全景只能離焦 6~11 mm 拍（`defocus_mm`）；遠心鏡頭倍率不變，邊緣位置仍準但會模糊。
  所以 `demo_setup_case01.py` 預設用縮小版 case01（`--tag v7s`，毛坯 82 × 82 × 25，和 v14 設計工件同高）：頂面 z 137（墊 2 mm），全景對焦。
- **校刀位置刀尖離稜鏡座底板約 2 mm**。刀比猜的長超過約 2 mm 就會撞到稜鏡座，所以第一次先讓刀尖偏高 5 mm 再找。
- 探棒伸出時球心只比刀尖低約 3.5 mm（伸出 40 的刀）；刀子在探針右後方 (43.5, 53) mm，探測點要選在刀子不會壓到工件的位置。
- MuJoCo 對網格用凸包：稜鏡座（凹形）的凸包在校刀位置高出約 3 mm，twin 改用 CAD 尺寸的方塊（`MIRROR_BRACKET_BOXES`）。

## 飛拍（相機不停車拍照）

單張視野只有 16.8 × 14 mm，停下來拍（移動 → 停穩 → 拍）一張就要 1～2 秒。改成掃描時不停車（**上限 60 mm/s**，實測再快人眼可見模糊），在拍照點用 grblHAL 的
**同步輸出** `M62 P0`（下一段移動開始時輸出 ON）／`M63 P0`（OFF）送一個脈衝觸發相機。同一支 G-code 真機也能跑（需要接一個 Aux 輸出到相機觸發）。

```
G1 X20.120 F3000      (移動到拍照點)
M62 P0                (下一段開始 → 觸發 ON)
G1 X20.170            (0.05 mm = 脈衝寬度)
M63 P0                (觸發 OFF)
G1 X35.240            (下一個拍照點 ...)
```

共線的短段不會讓 planner 減速。`grblhal_runner.run_gcode()` 回傳 `triggers`：`[{port, t, pos(機械或工件座標), pulse_ms}]`。

```bash
python3 twin/fly_capture.py --region=-51,-51,51,51 --focus 137 --speed 60 -o pano.nc
```

```bash
python3 twin/probe_grid.py --points="-30,-30 -10,-32 -32,-10" --top 137 -o probe.nc
```

兩支都輸出 G53（機械座標）的 G-code，不動使用者的 G54。`SetupSession.panorama_fly()` / `probe_points()` 在 twin 上跑同樣的程式。

縮小版 case01（毛坯 82 × 82 × 25，102 × 102 mm 範圍）：

| | 飛拍 60 mm/s | 停車拍（舊） |
| :--- | :--- | :--- |
| 張數 | 56 | 56 |
| 機台時間 | 16.9 s（grblHAL，含加減速、換排） | 移動 11.2 s + 每張停穩／曝光 |
| 原點誤差 | −0.025 / −0.019 mm | −0.019 / −0.019 mm |
| 動態模糊（曝光 0.1 ms） | 6 µm（0.88 像素） | 0 |

探棒連續探 3 點：13 s（含放下／收回各 0.6 s），讀值 137.0000（真值 137；模擬的接觸沒有探頭重複性誤差）。

模擬器實測（一排 95 mm、7 張，v14 設定 200 步/mm）：

| 速度 | 觸發位置誤差 | 脈寬 | 一排時間 |
| :--- | :--- | :--- | :--- |
| 25 mm/s | 0–5 µm | 2 ms | 4.5 s |
| 50 mm/s | 5 µm（1 步） | 1 ms | 2.3 s |
| 100 mm/s | 5–10 µm | 0.5 ms | 1.3 s |

真機要注意：
- **動態模糊**：曝光期間相機在動。50 mm/s 下要模糊 < 1 像素（6.85 µm）曝光要 ≤ 0.14 ms → 同軸光要用頻閃（strobe），不能靠快門。
- 相機要有硬體觸發輸入（確認 daA2448 的 I/O 與觸發延遲），觸發延遲 × 速度 = 固定位置偏移，可校正。
- grblHAL 的同步輸出在主迴圈以 immediate task 執行，有微秒級延遲；模擬器裡量到 0–2 步。

## 互動檢視（MuJoCo 視窗）與顯示範圍

- 三支檢視都用 `--case <工件>` 選工件設定檔（預設 `case01_v7s`）；播放資料存在 `out/cases/<工件>/`。
- OpenGL 後端（`twin_paths.use_gl()`）：Windows、有顯示器的 Linux 用 glfw；沒有顯示器的 Linux（雲端、SSH）只能 `view_setup.py --record-only` 錄播放資料（用 egl，`run_case.py` 第 4 步就是這個），開視窗會說明後結束。
- `view_twin.py`：播放加工（G-code 軌跡，毛坯邊播邊切）。
- `view_setup.py`：播放上機量測（稜鏡校刀 → 探棒整面網格 → 飛拍）。時間軸用 grblHAL 回報的機台時間（G0 快、量測段照進給）。
  `--probe` 只播探棒、`--fly` 只播飛拍、`--warp 0.3` 讓毛坯頂面翹曲、`--grid 5` 網格點數。畫面文字用英文（MuJoCo 字型沒有中文）。
- **顯示只畫 CNC 本體**：底座框架、立柱與橫樑、X/Y/Z 組件、工作台、主軸頭、探棒。機殼外牆、下方支架、電箱不畫。
  v14 的底座網格依顏色合併（機殼、支架、框架在同一網格），所以 `view_common.hide_stand()` 依空間範圍
  `BODY_BOX_MM` 裁掉範圍外的三角面。`CNCTwin._build()` 預設套用（`tw.body_only = False` 可關閉），只影響顯示，不影響碰撞。
- **描邊（E 鍵開關）**：畫零件真實的邊（FCStd 的 BREP 邊），不是 STL 三角形邊。資料由 `fc_edges.py`
  產生（約 10 s，`out/edges/v14_edges.npz`，不進 git）：開檢視時若沒有資料、或 v14 FCStd 比較新，`view_common.ensure_edges()`
  會自動呼叫 freecadcmd 重產；Windows 一鍵設定（`setup_windows.ps1`）匯出 v14 網格後也會產生。平滑邊（圓角交界、圓柱接縫）、
  小五金、機殼範圍外不畫。每條邊做成細三稜柱、每個 body 合成一個網格，所以跟著 X/Y/Z 動、會被零件擋住。
  兩個檢視預設開啟（`tw.edges = True`）；twin 自己加的毛坯、刀、夾具沒有描邊。相機取像不開。
- **手動寸動（J 鍵）**：播放中按 J 暫停並從目前位置接手：←→ X、↑↓ Y、PageUp/PageDown Z（機械座標方向）、`[ ]` 寸動量
  0.1 / 1 / 10 mm、Home 回 0；也可以拉右邊 Control 的 aX/aY/aZ 滑桿（m，aY 是工作台方向 = −MPos Y）。左上顯示 MPos 與刀尖工件座標，
  碰撞列在左下。再按 J 回到播放。`view_jog.py` 是只有寸動的版本（`view_common.Jog`）。

## grblHAL 模擬器注意事項

- **註解裡不能有巢狀括號**：`(… (a,b) …)` → error:93，而且**之後每一行都被拒收**（case01 v6 的 T2 整段因此沒跑）。
  已修：`dome_spiral` / `surface_spiral` 註解改方括號；Stage 5 `gcode_postprocess.optimize()` 會自動修；`grblhal_runner` 也做靜態檢查（`comment_issues`）。
- `M6` 在 grblHAL 會停下等 Cycle Start，模擬器會一直等 → 模擬時改成註解加一段 0.9 s 暫停（`G4`）。模擬器暫停時不輸出取樣，
  時間軸跳一段 → 準確知道換刀時刻（第一次移動前的換刀當成開始時的刀）。真機用原檔。
- 模擬器從自己的原點出發：機械座標模式下 runner 會把 `G10 L2` / `G53` 的值減掉開始位置。`G28` / `G30` 用的儲存位置沒有處理。
- 模擬器以 `-t 0` 執行約 5 倍實際時間；CPU 很忙時偶爾卡住，runner 有看門狗自動重試（最多 3 次）。**不要同時跑多個**。
- `V14_SETTINGS` 的加速度 `$120–122 = 500`、`$11 = 0.01` 尚未實測，拿到真機 `$$` 後替換。

## 限制

- 運動學：不算慣性、切削力、刀具偏擺。
- 毛坯高度場 0.5 mm 只用於碰撞與可視化；過切／殘料的正式判定仍是 Stage 3（0.1 mm 高度場）。
- 夾具用方塊；凹的夾具請拆成多個方塊（MuJoCo 網格碰撞用凸包）。
- 校刀的刀子輪廓用 MuJoCo 分割影像代替真機的背光/對焦邊緣偵測（像素 0.0125 mm）；主軸不轉，只量得到靜態偏心。
- 刀具檢查目前在整支程式跑完後做；真機應在每次換刀前做（斷刀後的刀路都白做）。
- `rotate_xy` 假設 G90，第一個移動要同時有 X、Y。

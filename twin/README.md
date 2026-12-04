# twin：v14 CNC 虛擬機台（grblHAL 模擬器 + MuJoCo）

讓 AI agent（或人）在電腦裡把整個加工過程先跑一遍：**真正的 grblHAL 韌體**決定控制器收不收、實際怎麼走、要多久；
**MuJoCo 裡的 v14 機台**（CNC-DESIGN 的模型）照著軌跡移動，逐點檢查刀桿、ER11 螺帽、主軸、相機、探針有沒有撞到毛坯、夾具、工作台，
同時用高度場把毛坯切掉，輸出報告與影片。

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
| `demo_case01.py` | case01 整支程式試機（`--setup vise|clamps`，完美對位） |
| `demo_setup_case01.py` | 完整上機流程演練：毛坯位置、歪斜、墊板、刀長都未知，agent 自己量（含斷刀故障注入）；預設縮小版 case01（`--tag v7s`） |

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

機台模型（CNC-DESIGN repo，v14）：匯出網格並建 MJCF（**網格含廠商模型，僅限內部使用，不要提交或公開**）：

```bash
cd cnc-design && CNC_ROOT=$PWD /opt/freecad/bin/freecadcmd freecad/v14/26_export_mujoco_v14.py && python3 sandbox/build_mjcf.py
```

環境變數：

| 變數 | 預設 | 用途 |
| :--- | :--- | :--- |
| `GRBLHAL_SIM` | `/home/user/grblsim/grblhal-sim/build/grblHAL_sim` | 模擬器執行檔 |
| `CNC_DESIGN_ROOT` | `/home/user/arco651749/cnc-design` | CNC-DESIGN checkout |
| `MUJOCO_GL` | `egl` | 無頭渲染 |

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
| 2. 量工件高度 | 探棒 G38.2 往下探毛坯頂面（多點 → 平面度） | 頂面 z → G54 Z |
| 3. 拍全景 | 俯視相機蛇行掃描、依機台座標拼接、顏色分類、最小外接矩形 | 毛坯中心、尺寸、歪斜角；夾具位置 |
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

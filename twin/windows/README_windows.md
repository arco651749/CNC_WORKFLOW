# twin 在 Windows 上執行（原生，不需要 WSL）

這份說明讓 twin 在 Windows 原生環境執行：grblHAL 模擬器、MuJoCo v14 機台與 FreeCAD 版干涉檢查都不需要 WSL。

## 需要的東西

| 項目 | 用途 | 取得方式 |
| :--- | :--- | :--- |
| Python 3.12 | twin（MuJoCo 版）、TOOLS | python.org |
| FreeCAD 1.1 | 產生 G-code、匯出 v14 網格、`fc_twin.py` | freecad.org |
| w64devkit（MinGW-w64 GCC） | 編譯 grblHAL 模擬器 | github.com/skeeto/w64devkit releases：`w64devkit-x64-*.7z.exe`，執行時加 `-oD:\Claude\tools -y` 解壓即可，不必安裝、不需系統管理員權限 |
| CMake | 同上 | `pip install --user cmake` |
| CNC-DESIGN repo | v14 機台模型 | 放在 CNC_WORKFLOW 的同層目錄（`CNC DESIGN` 或 `cnc-design`），或設定環境變數 `CNC_DESIGN_ROOT` |

> **MSVC（Visual Studio）不能編譯 grblHAL 模擬器**：它的 Windows 版是為 GCC 寫的，用到 `unistd.h`、`dirent.h` 和 GNU 屬性。

## 一鍵設定

```powershell
powershell -ExecutionPolicy Bypass -File twin\windows\setup_windows.ps1
```

已經做過的步驟會自動略過。腳本依序執行：
1. 安裝 pip 套件。
2. clone grblHAL Simulator（commit `c788429`）。
3. 套用兩個補丁。
4. 用 GCC 編譯。
5. 用 FreeCAD 匯出 v14 網格並建立 MJCF。
6. 印出路徑檢查結果。

只想確認目前環境：

```powershell
C:\Python312\python.exe twin\twin_paths.py
```

## 和 Linux 版的差異

| 項目 | Linux | Windows |
| :--- | :--- | :--- |
| grblHAL 模擬器 | `grblHAL_sim` | `grblHAL_sim.exe`。多一個補丁 `patches/grblhal_sim_windows_stdin.patch`：原版 Windows 只用 `_kbhit/getch` 讀鍵盤，**讀不到重新導向的 stdin**，twin 餵檔案時模擬器會一直等到逾時 |
| MuJoCo 渲染 | `MUJOCO_GL=egl` | `MUJOCO_GL=glfw`（隱藏視窗，走顯示卡），由 `twin_paths.py` 自動設定 |
| 路徑預設 | `/home/user/...` | 同層目錄：`..\CNC DESIGN`、`..\grblhal-sim\build\grblHAL_sim.exe`（見 `twin_paths.py`） |
| FreeCAD GUI 出圖 | `xvfb-run ... freecad twin/fc_render.py` | 直接執行 `"C:\Program Files\FreeCAD 1.1\bin\freecad.exe" twin\fc_render.py`。會短暫開出一個視窗，存檔後自動關閉 |
| 終端機編碼 | `LANG=C.UTF-8 PYTHONIOENCODING=utf-8` | `$env:PYTHONIOENCODING="utf-8"`（freecadcmd 預設 cp950，中文輸出可能中止，見 Gotcha 14） |

## 常用指令

```powershell
$env:PYTHONIOENCODING="utf-8"; C:\Python312\python.exe twin\demo_case01.py claude_case01\out\case01_v6arc.nc --setup clamps --video twin\out\run.mp4
```

```powershell
$env:CASE_TAG="v7s"; $env:PYTHONIOENCODING="utf-8"; & "C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe" twin\fc_twin.py
```

G-code（`case01_v6arc.nc`、`case01_v7sarc.nc`）由 `claude_case01` 的 01 → 05 產生（`out\` 不進 git）：

```powershell
$env:CASE_CFG="claude_case01\cfg_v6.json"; & "C:\Program Files\FreeCAD 1.1\bin\freecadcmd.exe" claude_case01\01_generate_toolpath.py; C:\Python312\python.exe claude_case01\05_postprocess.py claude_case01\out\case01_v6.nc claude_case01\out\case01_v6arc.nc v6
```

## 注意

- 匯出 v14 網格時，CNC DESIGN 會改寫 `manifest.json` 和匯出 log，但兩者只差在三角形數量（Windows 三角化比較細），幾何完全相同。`setup_windows.ps1` 會自動還原這兩個檔，保持 CNC DESIGN repo 乾淨。
- v14 網格含廠商模型，**只限內部使用**，不要提交或公開（CNC DESIGN 的 `.gitignore` 已排除）。
- `.bat` 必須維持 ASCII + CRLF，`.patch` 必須維持 LF：CNC_WORKFLOW 的 `.gitattributes` 已設定。

## Windows 實測（2026-12-07，Ryzen + Radeon 890M，FreeCAD 1.1.4、Python 3.12、MuJoCo 3.16、GCC 16.2）

| 項目 | 雲端 Linux | Windows 原生 |
| :--- | :--- | :--- |
| case01 v6arc（`demo_case01.py --setup clamps`） | 0 拒收，51.7 min | 0 拒收、0 撞機，**51.66 min**，最近 T1 刀刃 vs 台面 0.15 mm；grblHAL 515 s、檢查 61 s，mp4 正常 |
| case01 v7sarc（`fc_twin.py`，FreeCAD 版） | ok，38.81 min，0.15 mm（第 15609 行），121680.4 mm3 | ok，**38.79 min**，0.15 mm（第 15593 行），121680.5 mm3；grblHAL 379 s、檢查 194 s |
| 上機流程（`demo_setup_case01.py --tag v7s`） | 伸出長 ±0.005、原點 0.019、歪斜 −0.0001° | 伸出長 41.275 / 33.595（±0.005）、探棒 3 點、全景 56 張（M62 飛拍）、原點誤差 (−0.029, −0.019)、歪斜 0.598°（−0.002°）、斷刀 1.8 mm 偵測到 |
| FreeCAD GUI 出圖（`fc_render.py`） | xvfb | 直接開視窗存圖，約 20 s |
| Stage 2/3（v6arc） | ALL PASS，0.0166 / 0.0060 | ALL PASS，**0.0166 / 0.0060**，51.6 min |

行號差 16 行是因為兩邊各自重新產生 G-code，Adaptive 每次輸出略有不同（Gotcha 15）；同一段外框粗切。
量測補丁（M62–M65 數位輸出、`G38.2` 探棒接觸）在 Windows 上可用。

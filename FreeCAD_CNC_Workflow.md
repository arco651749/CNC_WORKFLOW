# FreeCAD 1.1 CNC CAM 閉環加工與刀路選擇指南

本指南整理了在 **FreeCAD 1.1（CAM 工作台 + OpenCamLib）** 中，以 **全 Headless Python 模組化閉環（`freecadcmd.exe`）** 規劃刀路、執行模擬切削、量化檢查餘料與過切、依診斷結果自動重規劃修正，確認 **OK** 後才透過 **FreeCAD GUI（Desktop Cockpit）** 視覺化展示的標準作業流程，以及各類**粗銑**與**精銑**刀路策略的適用曲面說明。

---

## 一、三階段模組化 Headless Python 閉環架構

> **核心架構原則**：將流程拆分為三個獨立可重複執行的 Python 腳本階段，全部在無頭模式（`freecadcmd.exe`）背景計算與驗證；**只有當餘料與過切診斷全部通過（OK）後，才開啟 FreeCAD GUI 秀出成品與並排比對**。

```mermaid
flowchart TD
    subgraph HL["Headless Python 自動化閉環 (freecadcmd.exe)"]
        S1["Stage 1: 01_generate_toolpath.py<br/>規劃模型、夾持安全、粗銑 (T1)<br/>平面/側壁精修 (T1) 與曲面精銑 (T2)<br/>輸出 project.FCStd"] --> S2["Stage 2: 02_simulate_cut.py<br/>PathSimulator.PathSim() 體素切削<br/>(刀尖對齊 Z=0 + G2/G3 圓弧插補)<br/>輸出 CutMaterial_Solid"]
        S2 --> S3["Stage 3: 03_check_residual.py<br/>三層驗證閘門：<br/>1. 刀路覆蓋 (minZ / maxR)<br/>2. 獨立過切檢測<br/>3. 分區殘料與外牆檢測"]
        S3 --> D{"診斷報告判定？"}
        D -- "NG（標註具體殘料座標與區域）" --> F["依據 03 診斷結果<br/>重新規劃 01_generate_toolpath.py<br/>修正策略、深度或補刀工序"]
        F --> S1
    end
    D -- "OK（零過切、殘料達標）" --> P2["Post-Process 刀路最佳化<br/>優化提刀高度 (Clearance/Safe Z) 與提刀次數<br/>冗餘 G0 合併 + 防撞覆核"]
    P2 --> G["匯出最終最佳化 G-code (.nc)<br/>啟動 FreeCAD GUI (Desktop Cockpit)<br/>並排秀出 CutMaterial_Solid vs 目標工件"]
```

### 各階段執行規範與驗證閘門

#### Stage 0：規劃前必問（寫 01 之前先問使用者，答案寫進案例的 cfg）

| # | 要問的事 | 為什麼 | 沒講時的預設 | case01 cfg |
| :-: | :--- | :--- | :--- | :--- |
| 1 | **外框（與頂面）需要銑嗎？** | 叫來的料常常已經是成品外形，或已經銑過；不需要就不要排工序 | 要銑 | `perimeter.enabled` |
| 2 | **外框底部要留肉厚嗎？留多少？** | 銑空的話，最後一刀工件會飛出去 | 要留，`0.1 ~ 0.2 mm`（下機後再去除） | `perimeter.skin` |
| 3 | **曲面精修用什麼走法？** | 螺旋銑零提刀、無換向接痕，最常用 | **螺旋銑**：解析曲面用 `dome_spiral`；自由曲面用 `3D Surface` `Spiral` | `dome.enabled` |
| 4 | **螺旋最後一刀要不要等高繞一圈？** | 消除螺旋終點的楔形殘料，底緣高度一致 | **要** | `dome.final_rev` |

- **外框排在整支程式最後**（球刀精修之後再換回 T1），所以有外框時程式是 `T1 → M6 T2 → M6 T1`，多一次換刀。精修期間工件與料框仍連成一體，剛性最好。
- 外框最後銑時，**其他工序都不得切到底座頂面以下**（毛坯每邊常只多 1 mm，粗銑若到 Z0 會在粗銑時就把工件切離料框，見 Gotcha 17）。Tier 1 要檢查：外框 `minZ == skin`、其他工序 `minZ >= 底座頂`、最後一道工序是外框。

#### Stage 1：`01_generate_toolpath.py`（Python 規劃與生成刀具路徑）
- **工序分組原則（減少換刀）**：T1 平底端銑刀工序（頂面掃平 → 3D 粗銑 → 底座平面精修 → 球根清角）做完，換 **T2 球刀** 做 3D 曲面精銑，最後換回 T1 銑外框（Stage 0 第 1、2 條）。
- **夾持與斷開安全**：外框底部預設留肉厚（`skin = 0.1 ~ 0.2 mm`），不切穿；真的要切穿到 `Z = 0` 時，必須搭配 **連接橋（`Path.Dressup.Tag` / Holding Tabs）** 或保留底部夾持台階（`ExtZneg` 供二次翻面夾持），避免切斷瞬間工件飛出打刀。
- **無頭多刀避坑**：FreeCAD 1.1 無頭模式下若 Job 已有兩把刀，呼叫 `Create()` 會觸發 `PathUtils.findToolController` 的 `UnboundLocalError`。腳本應先在**單把刀狀態**下建立所有工序，再以 `job.Proxy.addToolController(tc_finish)` 加入 T2 並指派給精銑工序。
- **防卡死與效能規範**：
  - 避免對高密度 `Spiral`（`BoundaryEnforcement = False`）與多層 `OCL Dropcutter` `Waterline` 同時觸發整份 `doc.recompute()`（實測曾卡死超過 13 分鐘）。
  - 調整單一工序參數時，優先針對單一物件呼叫 `op.recompute()`，並為無頭腳本設定超時保護與合理的 `SampleInterval`（粗測 `1.0 mm`、定案 `0.5 mm`）。

#### Stage 2：`02_simulate_cut.py`（Python 執行無頭模擬切削）
- **OpenGL 模擬器（`New CAM Simulator` / `CAM_SimulatorGL`）**僅供 GUI 視覺預覽，不支援無頭運算與匯出實體。
- 無頭提取實體一律呼叫 **`PathSimulator.PathSim()`**：
  - `SetToolShape()` 必須傳入**刀尖原點精確對齊 `Z = 0`** 的標準切削幾何（平底圓柱或球頭＋圓柱），不可直接餵入含夾頭/刀柄的原始 `ToolBit` 以防過切假象。
  - 所有 `G2 / G3` 圓弧指令必須先做線性插補為 `G1` 線段再送入 `voxSim.ApplyCommand()`。
  - 透過 `m_out, m_in = voxSim.GetResultMesh()` 取得剩餘工件網格 `m_in` 與外圍未切殼體 `m_out`，並將 `m_in` 轉為 **`CutMaterial_Solid`** 寫入 `*_compare.FCStd`。

#### Stage 3：`03_check_residual.py`（Python 三層餘料與過切診斷）
> **嚴禁只看「總體積差」判定 OK/NG！** 若頂部過切 `-500 mm³` 同時下半部少切 `+800 mm³`，總體積差 `+300 mm³` 會掩蓋報廢風險。必須執行以下三層獨立檢查：

1. **第一層 — 刀路覆蓋快篩（G-code 級，0.1 秒）**：
   - 直接掃描每道精銑工序的實際 `G1` 座標，驗證 `min_Z`、`max_Z`、`max_R` 是否真的到達目標幾何邊界。
   - *實測案例*：曾設 `BoundaryAdjustment = 3.5 mm`，但一掃 `G1` 座標立刻抓出 `min_Z = 18.571 mm`（目標 `10.0 mm`），直接證明半球下半部完全沒精修到。
2. **第二層 — 獨立過切檢測（Overcut Check）**：
   - 沿設計表面採樣法向偏差或計算目標實體被切削掉的負偏差區間，確認**無任何設計本體區域出現超出公差的負偏差（過切）**。
3. **第三層 — 分區殘料檢測（Regional Residual Check）**：
   - 將工件拆分為獨立區域各自檢核殘料高度與體積：
     - **外圍毛坯區（`m_out`）**：確認無外框圍牆與四角針狀毛邊柱。
     - **底座平面區（`Z = 10.0 mm`）**：確認平面精銑後高度誤差在公差內。
     - **曲面平緩區（頂部 $0^\circ \sim 45^\circ$）與陡峭區（下半部 $45^\circ \sim 90^\circ$）**：分別按半徑環採樣實際切深與理想曲面的差距，精準輸出「哪個半徑/高度仍少切多少 mm」。

#### Stage 4：依診斷報告重新規劃 → OK 後 GUI 展示
- **NG**：根據 `03_check_residual.py` 輸出的區域誤差，回頭修改 `01_generate_toolpath.py` 的策略、深度或補刀工序，重跑 `01 → 02 → 03`。
- **OK**：執行 `PostProcessorFactory.get_post_processor(job, "grbl").export()` 產出最終 `.nc` G-code，最後啟動 **FreeCAD GUI（Desktop Cockpit 虛擬螢幕）** 開啟 `*_compare.FCStd`，並排顯示 `CutMaterial_Solid` 與 `Target_SideBySide` 供人工覆核。

---

## 二、刀路選用指南：總覽與粗銑

> 本節與第三節是「要用哪一種刀路、什麼時候用、怎麼設定」的完整清單，包含 FreeCAD 內建工序與本專案自製的刀路（`TOOLS/`）。
> 每一列都標註驗證狀態：**已驗證**＝有案例跑過完整 01 → 02 → 03 閉環；**未驗證**＝只有原理或文獻，用之前先跑閉環。

### 0. 自製刀路名稱總表

文件、GUI 巨集、程式碼一律用下表的名稱（中文名＋英文代號）。

| 中文名 | 英文代號 | 一句話 | GUI 巨集 | 無頭函式（建立工序） | 工序預設名稱 | 刀具 |
| :--- | :--- | :--- | :--- | :--- | :--- | :-: |
| **整顆球面螺旋** | dome spiral | 球面從頂點一條螺旋到底（解析解） | `DomeSpiral.FCMacro` | `fc_dome_spiral.add_dome_spiral_op` | `DomeSpiral` | 球刀 |
| **曲面螺旋** | surface spiral | 單一凸起的自由曲面，從最高點一條 3D 等步距螺旋到底 | `SurfaceSpiral.FCMacro` | `fc_surface_spiral.add_surface_spiral_op` | `SurfaceSpiral` | 球刀 |
| **等殘料精修** | scallop | 曲面上等間距的環狀刀路，多峰自動分岔合併 | `CLPaths.FCMacro`（方法：等殘料精修） | `fc_cl_paths.add_scallop_op` | `Scallop` | 球刀 |
| **精確等高線** | exact waterline | 一層一層的等高線，交點精修，沒有 OCL 外偏 | `CLPaths.FCMacro`（方法：精確等高線） | `fc_cl_paths.add_waterline_op` | `ExactWaterline` | 球刀 |
| **殘料加工** | rest | 模擬目前工序得到在製毛坯，小球刀只在大刀碰不到的殘料區做等殘料精修 | `CLPaths.FCMacro`（方法：殘料加工） | `fc_cl_paths.add_rest_op` | `Rest` | 小球刀 |
| **球根清角** | root contour | 平底刀在凸台根部逐層相切，清掉球刀做不出的直角 | （只有無頭） | `analytic_paths.sphere_root_flat_contours` | （案例自訂） | 平底刀 |

> FreeCAD 內建工序照 FreeCAD 原名（`MillFace`、`Adaptive`、`Profile`、`3D Surface`、`Waterline`…）。內建的 `Waterline` 與自製的「精確等高線 exact waterline」是不同的東西。

### 1. 決策流程

```mermaid
flowchart TD
    Q0["Stage 0 必問：外框/頂面要不要銑？留肉厚？精修走法？最後等高圈？"] --> R
    R["粗銑"] --> R1{"毛坯頂面要掃平？"}
    R1 -- 要 --> RF["MillFace 掃平（T1）"]
    R1 -- 不要 --> R2
    RF --> R2["3D/2.5D 開粗：Adaptive（預設，T1）<br/>外框最後銑時 FinalDepth 只到底座頂"]
    R2 --> F["精銑"]
    F --> F1["平面：MillFace 精修（T1）"]
    F1 --> F2{"凸台根部是直角？"}
    F2 -- 是 --> FR["球根清角 root contour：平底刀逐層相切（T1）"]
    F2 -- 否 --> F3
    FR --> F3{"曲面類型？"}
    F3 -- 球面/球冠 --> FD["整顆球面螺旋 dome spiral（T2）"]
    F3 -- 單一凸起的自由曲面 --> FS["曲面螺旋 surface spiral（T2）"]
    F3 -- 多峰/不規則外框 --> FM["等殘料精修 scallop（T2）"]
    F3 -- 凹槽/碗狀 --> FP["3D Surface ZigZag 交叉（未驗證）"]
    F3 -- 陡壁 > 45° --> FW["精確等高線 exact waterline（T2）<br/>平緩頂部配等殘料精修"]
    F3 -- 細長形 --> FZ["3D Surface ZigZag 沿長邊（未驗證）"]
    FD --> P["外框：Profile 粗 + 精到留肉厚（換回 T1，整支程式最後）"]
    FS --> P
    FM --> P
    FZ --> P
    FP --> P
    FW --> P
```

### 2. 標準加工順序（case01 v6 定案）

| 順序 | 工序 | 刀具 | 說明 |
| :-: | :--- | :-: | :--- |
| 1 | 頂面掃平 | T1 平底 | Stage 0 第 1 條：料已銑過就省略 |
| 2 | 3D 粗銑（Adaptive） | T1 | 外框最後銑時只粗到底座頂（Gotcha 17） |
| 3 | 底座平面精修 | T1 | 留 0.3 → 0 |
| 4 | 根部清角 | T1 | 球刀做不出直角根部（Gotcha 7） |
| 5 | 曲面精修（螺旋） | T2 球刀 | 預設螺旋，最後等高繞一圈 |
| 5b | 殘料加工（選用） | 小球刀 | 曲面精修後 `unreachable_pct` > 0 時：只補大刀碰不到的凹角、窄谷 |
| 6 | 外框粗銑 + 精銑 | T1（換回） | 整支程式最後，底部留肉厚 0.1~0.2 mm |

### 3. 粗銑刀路

| 刀路 | 何時選 | 怎麼用（關鍵設定，括號為 case01 實測值） | 不要用在 | 狀態 |
| :--- | :--- | :--- | :--- | :-: |
| **`MillFace` 掃平**<br>`Path.Op.MillFace` | 毛坯頂面不平、有表皮，第一道工序 | `BoundaryShape = "Stock"`、`ClearEdges = True`（不開會留四角毛邊柱）、**一定要給 `Base`**（無頭模式沒有 Base 刀路為空）、`StepOver 50%`、`StepDown = 頂面餘量`（36 → 35） | 料已經銑過時（Stage 0 第 1 條） | 已驗證 |
| **`Adaptive` 開粗（預設）**<br>`Path.Op.Adaptive` | 3D 曲面加周圍平面一次粗完；深切、難切材料；要恆定切削負載 | `OperationType = "Clearing"`、`Side = "Outside"`、`ModelAwareExperiment = True`、`StepDown 3`、`StepOver 25%`、`StockToLeave = ZStockToLeave = 0.3`、**`KeepToolDownRatio = 0`**（預設 3 會用 G0 穿料，Gotcha 8）；外框最後銑時 `FinalDepth = 底座頂`（Gotcha 17） | 毛坯外擴很小又要切穿時（會在粗銑就切斷工件） | 已驗證（case01：29.9 min） |
| **`Waterline` 等高開粗**<br>`Path.Op.Waterline` | 不用 Adaptive 時的 3D 凸曲面分層剝料；或陡壁半精 | `Algorithm = "OCL Dropcutter"`、`LayerMode = "Multi-pass"`、`StepDown 3`、`BoundaryAdjustment` 留 0.5；建立後先清 `ExpressionEngine` 公式（否則鎖成單層） | 最終精修（OCL 往外偏 0.04~0.35 mm，Gotcha 6） | 已驗證（Antigravity V4） |
| **`Pocket` 挖槽**<br>`Path.Op.Pocket` | 2.5D 平底凹槽、階梯平台 | `ClearingPattern = "ZigZagOffset"`、`FinalDepth = 目標 Z + 0.3` 留平面精修餘量 | 3D 曲面 | 未在本專案驗證 |
| **`Profile` 外框粗銑**<br>`Path.Op.Profile` | 外框需要銑（Stage 0 第 1 條），排在整支程式最後 | `Side = "Outside"`、`StartDepth = 底座頂`（或毛坯頂，Gotcha 1）、`FinalDepth = 留肉厚`（0.15）、`StepDown 2.5`、`OffsetExtra 0.2`；Job 已有兩把刀時用 `cam_helpers.using_tc(tc1)` 建立 | 料已是成品外形時 | 已驗證（case01 v6） |
| **`Drilling` / `Helix`** | 孔、預鑽下刀孔 | `PeckEnabled` 啄鑽；Helix 螺旋下刀 | 曲面 | 未驗證 |

---

## 三、精銑刀路：何時選、怎麼用

### 1. 平面、側壁、根部（T1 平底刀）

| 刀路 | 何時選 | 怎麼用（case01 實測值） | 狀態 |
| :--- | :--- | :--- | :-: |
| **`MillFace` 平面精修** | 底座肩部、平台、槽底 | `ExcludeRaisedAreas = True`（避開凸台）、`StartDepth = 目標 + 0.3`、`FinalDepth = 目標`、`StepOver 30%`；換球刀之前做完 | 已驗證（Z10.000） |
| **`Profile` 外框精修** | 外框要尺寸 | `OffsetExtra = 0`、一刀到 `FinalDepth = 留肉厚`，排在外框粗銑之後、整支程式最後；Tier 1 檢查 `minZ == 留肉厚`、`minX/maxX` 剛好偏一個刀具半徑 | 已驗證（case01 v6） |
| **垂直壁精修（自製，圓柱凸台側壁）**<br>`Path.Op.Custom` 整圈 G2 | 凸台、台階的垂直側壁：球刀碰不到壁腳，`MillFace` 不做側壁，`Profile` 文件只驗證過外框 | 刀心半徑 = 壁半徑 + 刀具半徑，從壁上緣（圓角下緣附近）每層 `dz` 往下到底面，順銑；Tier 1 檢查 `minZ == 底面`、刀心半徑；範例 `claude_test01/01_generate_toolpath.py` 的 `T1_05_BossWall_Contour`（D30 凸台，刀心 r18，Z8.5 → Z6） | 已驗證（test01 壁腳殘料 0） |
| **根部清角（自製）**<br>`analytic_paths.sphere_root_flat_contours` | 球刀做不出的凸台根部直角（球刀最後一圈接觸點在 `z_floor + R·sin(asin(r/(R+r)))` 以上） | `z_top` = 接觸極限以上一點（R25 + 球刀 R3：接觸極限 12.68 → 取 13）、`dz = 0.2`、刀心半徑 = 球面半徑 + 刀具半徑、G2 順銑；放進 Custom 時 `feed_units="mm/s"`（Gotcha 16） | 已驗證（根部殘料 0） |

### 2. 曲面精修：選哪一個

| 曲面 | 首選 | 次選 / 備註 |
| :--- | :--- | :--- |
| **凸球面、半球、球冠** | **`dome_spiral`**（解析，0.2 s，殘料最準） | `surface_spiral` 也可以（結果相當，慢 400 倍）。⚠️ 球面上或附近有孔、溝、文字、牆等其他特徵時**必須**用 `surface_spiral`（`dome_spiral` 不看其他幾何） |
| **單一凸起的自由曲面**（不對稱凸台、鼓包、殼件頂面） | **`surface_spiral`**（連續螺旋，符合 Stage 0 預設） | `scallop`：快約 25%（case02 15.0 vs 19.9 min），但每圈之間有一小段沿曲面的連接；FreeCAD 內建 Spiral 同條件 > 30 分鐘算不完 |
| **多峰（多個凸起，相連或分離）** | **`scallop`**（等殘料精修） | 已驗證 case03：surface_spiral 在這裡殘料 0.30、6.8% 沒切到 |
| **C 形、L 形等不規則外框；中間有孔或島嶼** | `scallop`（演算法本身支援：距離從所有邊界往內算） | 未驗證：用之前先跑閉環 |
| **凹槽、碗狀**（中間低於底面） | `3D Surface` ZigZag 0° + 90° 交叉 | `scallop` / `surface_spiral` 目前都只做「高於底面」的凸起 |
| **細長形** | `3D Surface` ZigZag 沿長邊 | 螺旋可用但繞圈浪費 |
| **陡壁（> 45°）** | **精確等高線（exact waterline，`waterline_paths`）**（`CLPaths.FCMacro` 選「精確等高線」） | 已驗證：球心偏差中位數 −0.0003（OCL Waterline +0.13）；平緩頂部另配 scallop |
| **倒勾** | 3 軸任何刀路都做不到 | 翻面夾持或 4/5 軸 |

> Stage 0 第 3、4 條：沒有特別指定時一律用螺旋，最後在底面等高繞一圈。不管用哪一種，最後都由 Stage 3 的全場高度場判定。

### 3. 自製螺旋刀路怎麼用

兩者都輸出 `Path.Op.Custom` 工序（照常 grbl 後處理、Stage 2/3 驗證），共通功能：**切向進刀／退刀**（1/4 圓弧著陸，不垂直插入頂點）、**頂點降速**（`F·clamp(sin β / sin β_ref, min, 1)`，β = 刀軸與接觸點法向夾角）、**最後等高繞一圈**、**F 自動換成 mm/s**（Gotcha 16）。

#### `dome_spiral`：整顆球面螺旋（dome spiral）

- **GUI**：在 Job 模型上點選球面 → 執行 `TOOLS/macros/DomeSpiral.FCMacro` → 對話框（球刀、殘料、降速、進退刀半徑、最後等高圈）→ OK。
- **無頭**：
  ```python
  from fc_dome_spiral import add_dome_spiral_op
  op, info = add_dome_spiral_op(job, tc2, base=model, face="Face7", scallop=0.005, name="T2_07_DomeSpiral")
  ```
- **參數**（預設值）：`scallop 0.003`（case01 用 0.005 → 3D 步距 0.327）、`theta_start_deg`（自動 = 球面最高點；只做一段球帶時改小）、`apex_slowdown True` / `beta_ref_deg 20` / `min_feed_ratio 0.5`、`lead_radius = max(r, 2)`、`final_rev True`、`climb True`。
- **限制**：只接受凸、向上、球面下緣不低於球心（無倒勾）的球面；**不看模型其他幾何**。完整清單見本節第 5 小節。
- **驗證**：case01 v5/v6 ALL PASS，殘料 0.0054 mm，T2 精修 20.7 → 14.0 min。

#### `surface_spiral`：曲面螺旋（surface spiral）

- **GUI**：在 Job 模型上點選曲面（Ctrl 可多選）→ 執行 `TOOLS/macros/SurfaceSpiral.FCMacro` → 對話框（球刀、殘料、底面高度、最後等高圈、解析度 0 = 自動）→ OK（約 1 分鐘，期間 FreeCAD 沒有回應）。
- **無頭**：
  ```python
  from fc_surface_spiral import add_surface_spiral_op
  op, info = add_surface_spiral_op(job, tc2, model, ["Face3"], scallop=0.005, name="T2_SurfaceSpiral")
  ```
- **自動決定**：中心 = 選取面最高點（最高處是平面時 = 平頂面形心）；`z_floor` = 選取面最低 Z（刀尖降到此即停，那圈就是最後等高圈）；邊界 = 選取面外框的**聯集**（可多選相鄰面，例如平頂 + 圓角，Gotcha 22）；設計高度場用**整個模型**（不會撞進選取面以外的幾何）。
- **球刀精修貼著垂直壁**（例如圓柱凸台：平頂 + 圓角，圓角下面是垂直側壁）：
  - `z_floor="auto"` 會停在圓角下緣，但球刀在那裡已經碰到側壁，tip(ρ) 在相切處不連續，刀尖可能掉到底面（test01 修正前一點掉到 Z6）。現在 `surface_spiral` 會把低於 `z_floor` 的點拉回（只會少切），數量記在 `info["floor_clamped"]`（test01：12 點）。
  - 給數值 `z_floor` = 圓角下緣 − 球刀半徑 + 0.5（test01：11 − 3 + 0.5 = 8.5），側壁本身交給 T1 垂直壁精修（第 1 小節）。
  - Tier 1 加一條 `T2 minZ` 範圍（`ge` / `le` 同時給），抓刀尖掉太深的點。
- **參數**（預設值）：`scallop 0.005`（3D 步距 = √(8·h·r)，平面公式，凸面偏保守、凹面略大）、`res "auto"`（0.1 mm；選取面有 > 70° 陡壁時改 0.05 mm）、`deflection 0.002`（過切精度約等於此值）、`n_rays 180`、`center` / `z_floor` 可手動指定。
- **限制**：中心要在凸起頂部，從中心往外每個方向都是「先高後低」；分離的多個凸起、凹槽、射線會穿出又穿回的外框要分區。完整清單見本節第 5 小節。
- **驗證**：`claude_case02/README.md`：自由曲面零過切、殘料 ≤ 0.009 mm、周圍底面未被切低；半球結果與 `dome_spiral` 相當。

#### 等殘料精修（`scallop`）與精確等高線（exact waterline）：`cl_paths`

- **原理**：先在選取範圍算出 CL 高度格點（預設 0.2 mm，對齊設計高度場格中心）。
  - `scallop`：從底緣（刀尖碰到底面的那一圈）往內算「零件表面上的測地距離」（距離量在球刀與工件的接觸點上，凹面不會被拉寬），取每隔 3D 步距的等距線當刀路。每個峰各自往內收、峰與峰之間自動分岔／合併；排序是每個峰由頂往下、分岔處先各自做完、合併後再往下，最後一圈是底緣等高圈。相鄰迴圈沿曲面連接（每點重新投影，不入料），只有跨到遠處的分支才抬刀。
  - `waterline`：每一層 CL 格點取等高線，交點用精確刀尖查詢精修（regula falsi），由上往下一層一層。
- **GUI**：選曲面（可 Ctrl 多選）→ 執行 `TOOLS/macros/CLPaths.FCMacro` → 選方法「等殘料精修」或「精確等高線」→ 參數 → OK（100 × 80 的件約 20~60 秒，陡壁多時較久；記憶體峰值 < 1 GB）。完成後報告視窗會顯示圈數、時間、抬刀次數與**球刀碰不到的比例**；超過 0.5% 會跳提示（需要更小的刀或平底刀清角）。
- **無頭**：
  ```python
  from fc_cl_paths import add_scallop_op, add_waterline_op
  op, info = add_scallop_op(job, tc2, model, ["Face3"], scallop=0.005, name="T2_Scallop")
  op, info = add_waterline_op(job, tc2, model, ["Face7"], dz=0.25, z_top=30.0, z_bottom=12.7, name="T2_ExactWaterline")
  ```
- **參數**（預設值）：`scallop 0.005`、`z_floor "auto"`（選取面最低 Z）、`g 0.2`（CL 格點）、`res "auto"`、`deflection 0.002`；等高線 `dz 0.25`、`z_top`（預設 = 最高點 − dz）、`z_bottom "auto"`。共用 `apex_slowdown`、`lead_radius`、`climb`。
- **回傳** `info["unreachable_pct"]`：球刀走遍所有位置後仍高於設計面 0.01 mm 以上的面積比例（凹面曲率半徑 < 刀具半徑、根部直角）＝殘料加工的偵測依據。
- **驗證**（`claude_case02/README.md`）：多峰 case03 殘料 p99 0.006、15.6 min（surface_spiral 28.1 min 且 6.8% 沒切到）；自由曲面 case02 p99 0.0056、15.0 min；半球 p99 0.0053、12.8 min；精確等高線球心偏差 p99 +0.0006（OCL +0.31），45~75° 殘料 0.003~0.004（OCL 0.15~0.20）。

#### 殘料加工（rest）：`fc_cl_paths.add_rest_op`

- **什麼時候用**：大刀精修後，`info["unreachable_pct"]`（或巨集的提示）> 0，表示有凹面半徑小於刀具半徑的地方、窄谷、凸起與底面的凹形過渡，大刀物理上碰不到。
- **原理**：(1) 在製毛坯 = 把 Job 目前所有工序後處理並做高度場模擬（`stock_heightmap(job)`）；(2) 殘料區 = 在製毛坯高於設計面 `rest_tol` 以上的地方；先閉運算把同一條帶的碎片接起來，再丟掉面積 < `min_area` 且很淺的斑點（大刀的殘料峰）；(3) 小球刀只在殘料區（外擴半個刀具半徑）跑等殘料精修。
- **GUI**：Job 裡先加入小球刀的 ToolController → 選曲面 → `CLPaths.FCMacro` 選「殘料加工」→ 選小球刀 → OK。要排在大刀精修之後。
- **無頭**：
  ```python
  from fc_cl_paths import add_rest_op
  op, info = add_rest_op(job, tc3_ball_d2, model, ["Face3"], rest_tol=0.01, scallop=0.003, name="T3_Rest")
  ```
- **參數**（預設值）：`rest_tol 0.01`、`min_area 0.3` mm²、`close_mm`（= 刀具半徑）、`margin`（= 刀具半徑的一半）、`scallop 0.003`、`g`（小刀 0.1 mm）。`stock_hm` 可直接給在製毛坯高度場（不給就模擬 Job）。
- **驗證**（case03 多峰，R3 等殘料精修後加 R1 殘料加工）：R3 碰不到的區域殘料 0.0161 → **0.0078**、> 0.01 的面積 3.7 % → **0 %**；殘料加工 4.4 min、抬刀 30 次；過切 −0.0048、底面未切低。

#### 參數怎麼選

| 參數 | 怎麼決定 |
| :--- | :--- |
| `scallop`（殘料高） | 公差的 1/5 左右；0.005 mm 是 case01/02 的值。步距越小時間越長（scallop 0.003 → 0.005，球面精修 17.9 → 14.0 min） |
| `beta_ref` / `min_feed_ratio` | 頂點附近有效切速趨近 0，刀尖只是在磨擦。預設 20° / 0.5；材料黏刀或頂點有刀痕就降 `min_feed_ratio` |
| `lead_radius` | 要大於前工序留量（0.3），預設 = 刀具半徑 |
| `final_rev` | 預設開；只有底緣不在同一高度（例如曲面接斜面）才關 |

### 4. FreeCAD 內建曲面精修工序（參考）

| 刀路 | 特性 | 何時用 | 注意 |
| :--- | :--- | :--- | :--- |
| **`3D Surface` `ZigZag`** | 指定角度往復掃描，計算快 | 平緩面、大面積緩坡；凹槽；細長形 | > 45° 陡壁步距被拉寬，可 0° + 90° 交叉；只選曲面時邊界提早停（Gotcha 2）。Drop-Cutter 本身精準（case01 上半球殘料 ≤ 0.008） |
| **`3D Surface` `Spiral`** | XY 平面等距螺旋再投影 | — | 被 `surface_spiral` 取代：陡坡步距拉寬、邊界提早停、沒有最後等高圈、同條件 > 30 分鐘算不完 |
| **`3D Surface` `Circular` / `CircularZigZag`** | 同心圓 | 圓形碟面、圓錐 | 每圈換徑有接痕；`CircularZigZag` 在球頂 r = 0 會留殘尖（Antigravity 實測） |
| **`3D Surface` `Offset`** | 沿邊界等距內偏 | 矩形倒圓角凸台、不規則外框 | 未驗證 |
| **`3D Surface` `Line`** | 單向掃描，每趟提刀 | 紋路方向性要求嚴格 | 工時長 |
| **`3D Surface` `Rotational`** | 四軸繞旋轉軸 | 圓柱浮雕、凸輪 | 需要第四軸與後處理支援 |
| **`Waterline` 精修** | 細層厚等高 | 陡壁、公差 ≥ 0.15 mm | OCL 往外偏 0.04~0.35 mm（Gotcha 6）；縮小 SampleInterval 只改善一半、時間 6 倍 |

### 5. 自製刀路不適用的情況

> 用之前先對照這張表。最需要注意的兩條：**`dome_spiral` 不看模型其他幾何**（球面上有任何特徵就不能用），以及**所有刀路都沒有檢查刀柄／夾頭碰撞**。

#### `dome_spiral` 不適用

| 情況 | 原因 | 改用 |
| :--- | :--- | :--- |
| ⚠️ **球面上或附近有其他特徵**（孔、溝槽、文字、肋條，底部附近有牆） | 純公式計算，**完全不看模型其他幾何**，會直接切過去 | `surface_spiral`（以整個模型為準） |
| 不是真正的球面（橢球、圓環、近似球的自由曲面） | 公式只對球面成立 | `surface_spiral` |
| 凹球面（碗狀） | 程式拒絕 | 3D Surface ZigZag 交叉 |
| 球面延伸到球心以下（倒勾） | 3 軸做不到，程式拒絕 | 翻面夾持或 4/5 軸 |
| 球面下面接的不是水平面（例如斜面上的球冠） | 最後一圈以水平底面為準 | `surface_spiral`（`z_floor = None`，只看外框；未驗證） |

#### `surface_spiral` 不適用

| 情況 | 原因 | 改用 |
| :--- | :--- | :--- |
| 多個凸起（相連或分離） | 螺旋從一個頂點往外，越過鞍部再爬上另一座山，步距亂掉（case03 實測 6.8% 沒切到） | **`scallop`** |
| 凹槽、碗狀 | 目前只做「從高處往外」 | 3D Surface ZigZag 交叉 |
| C 形、L 形外框；中間有孔或島嶼 | 射線從中心出去會穿出又穿回 | `scallop`（未驗證），或分區 |
| 小於約 0.3 mm 的細節（刻字、紋路、極小圓角） | 高度場解析度 0.1／0.05 mm，細節被抹平 | 另用小刀 |
| 尖銳稜線、折角 | 步距公式假設曲面平滑，稜線處殘料偏大 | 稜線兩側分區 |
| 凹面曲率大的區域 | 平面步距公式在凹面偏寬，殘料超過目標（case02 緩坡凹區 0.009 對目標 0.005） | 把 `scallop` 設小，由 Stage 3 確認 |
| 選取面下緣接著垂直壁 | `z_floor="auto"` 停在選取面下緣，球刀其實碰到壁，刀尖可能掉到底面 | 數值 `z_floor`（見 3. 「球刀精修貼著垂直壁」），側壁另用 T1 |
| 大部分是平面、只有小凸起 | 螺旋繞大圈浪費時間 | 平面用 MillFace，凸起單獨做螺旋 |
| 很大的零件（例如 300 × 300 mm） | 高度場隨面積成長（80 × 80 約 0.8 GB；300 × 300 約 10 倍） | 分區 |
| 過切公差要求 < 約 0.005 mm | 精度上限受三角化弦高 0.002 限制 | 球面用 `dome_spiral`，其他另外驗證 |
| 當粗銑用 | 進刀弧從曲面上方約 3 mm 的空中著陸，假設前工序只留薄薄一層（0.3 mm） | 先用 Adaptive 粗銑 |

#### `scallop` / 精確等高線不適用

| 情況 | 原因 | 改用 |
| :--- | :--- | :--- |
| 凹槽、碗狀（中間低於底面） | 範圍定義為「刀尖高於 z_floor」，目前只做凸起 | 3D Surface ZigZag 交叉 |
| 需要「完全連續、零連接」的刀路 | `scallop` 是一圈一圈的封閉迴圈，圈與圈之間有一小段沿曲面的連接（會留極淺的接痕） | 單一凸起用 `surface_spiral` |
| 球刀碰不到的區域（凹面半徑 < 刀具半徑、根部直角） | 物理限制，任何球刀路徑都一樣；`info["unreachable_pct"]` 會標出比例 | 更小的刀，或平底刀清角 |
| 很大的零件 | CL 格點與高度場隨面積成長（100 × 80 約 0.8 GB、20~60 s；面積加倍約加倍） | 分區、加大 `g`，或分批 |
| `waterline` 用在平緩區 | 等高線在平緩處層距在曲面上被拉很寬 | 平緩區用 `scallop`（Steep & Shallow 組合尚未自動化） |

#### 殘料加工（rest）不適用 / 注意

| 情況 | 說明 |
| :--- | :--- |
| 小刀也碰不到 | 凹面半徑仍小於小刀半徑的地方一樣碰不到；看回傳的 `unreachable_pct`（以小刀計）再決定是否換更小的刀或改平底刀清角 |
| 在製毛坯不準 | 模擬只建切削刃、不建刀柄；粗銑留量、前工序要都在 Job 裡，否則殘料區會判錯 |
| 小刀很長 | 小刀伸出長、剛性差，進給要降（巨集用該 ToolController 的進給）；刀柄碰撞仍未檢查 |

#### 兩者共通的限制

| 限制 | 說明 |
| :--- | :--- |
| ⚠️ **沒有檢查刀柄／夾頭碰撞** | 只模擬切削刃；深腔、高牆旁邊要自己確認刀長與夾頭間隙 |
| 只能用球刀 | 平底刀、圓鼻刀不支援 |
| 只能 3 軸、刀軸垂直 | 倒勾一律做不到 |
| 頂點降速是經驗公式 | 不是材料切削模型；主軸轉速固定不跟著調 |
| 實際工時可能比估算長 | 刀路是大量 0.4 mm 短線段，GRBL 等控制器可能來不及前瞻而降速；估算也沒有算加減速 |
| G-code 很大 | 一條螺旋 2~5 萬行，舊型控制器或傳輸方式可能吃不消 |
| 根部清角只支援球面根部 | 其他形狀凸台的根部直角要另寫清角刀路 |
| **只在模擬中驗證過** | 尚未實際上機切削；雲端測的是 FreeCAD 1.1.3，本機 1.1.4 請先跑 `selftest.py` |

---

## 四、實測驗證防雷清單 (Gotchas)

1. **外框 `Profile` 的 `StartDepth` 必須從毛坯頂面起算**：若底座高 `10 mm`、毛坯高 `36 mm`，外框只切 `10 → 0 mm` 會在上方留下一整圈未切圍牆。
2. **`3D Surface` 單選曲面時，`BoundaryAdjustment > R_tool` 不保證能滾到底部**：實測在 FreeCAD 1.1 中僅選 `hemi_faces` 搭配 `BoundaryEnforcement = True` 時，即便設 `BoundaryAdjustment = 3.5 mm`，球刀最低仍停在 `Z = 18.571 mm`（`R = 25.5 mm`），整個下半部漏切。解法是**改掃整個模型（含底座面）或對下半部補一道細步距球刀 `Waterline`**，並用 `03_check_residual.py` 實測驗證 `min_Z == FinalDepth`。
3. **平面與側壁必須獨立做精修**：粗銑留 `0.2~0.3 mm` 餘量，由 T1 平底刀完成底座平面與外框精修後，再換 T2 球刀精修 3D 曲面。
4. **切忌把 `Spiral`＋多層 `Waterline` 一起整份 `doc.recompute()`**：無頭腳本應分步計算並設超時保護，避免單一複雜曲面演算法卡死整條管線。
5. **驗證必須三層並用**：`G-code 覆蓋範圍 (minZ/maxR)` ＋ `獨立過切檢測` ＋ `分區殘料檢測`，絕不單靠總體積差做 OK/NG 判定。

> 以下 6~13 條來自 `cnc_cases/case_01b_hemisphere_boss_claude.md` 的實測（2026-12-01）。

6. **OCL `Waterline` 在球面上有系統性外偏，不能當高精度陡壁精修**：
   - 實測球刀 `Waterline`（`SampleInterval = 0.25`）的球心比理論位置外偏 `+0.04 ~ +0.35 mm`，對角方位（±135°）最大，下半球殘料 `0.24 mm`。
   - 調到 `SampleInterval = 0.1`、`LinearDeflection = 0.005` 後只降到 `0.11 mm`，計算時間卻從 `20 s` 增加到 `123 s`。
   - `Experimental` 演算法產出 0 條刀路。
   - **偏差方向是往外（少切），不是過切**：用 Waterline 不會報廢工件，但會留殘料。所以 Waterline 仍可當**粗銑／半精銑**，問題只在最終精修。
   - **處理方式（依曲面類型與公差選擇）**：

     | 情況 | 處理方式 | 驗證狀態 |
     | :--- | :--- | :--- |
     | 公差 `≥ 0.15 mm`（一般外觀件） | 照用 Waterline，由 Stage 3 確認殘料在公差內即可 | 已實測（殘料 0.11~0.24 mm） |
     | 解析曲面（球、圓柱、圓錐、圓環），公差 `< 0.05 mm` | 改用 `Path.Op.Custom` 解析刀路，例如球面：球心走半徑 `R + r_tool` 的球面螺旋，`θ` 每圈遞減 `Δθ = s / R`，其中 `s = √(8h / (1/r_tool + 1/R))`（h 為目標殘料高）。可參考 `claude_case01/analytic_paths.py` | **已實測**：殘料 `0.016 mm`、零過切 |
     | 自由曲面（無公式），公差 `< 0.05 mm` | 候選 A：`3D Surface` 兩道交叉（`CutPatternAngle` `0°` + `90°`），步距縮到 `3~4%`。Drop-Cutter 實測精準（上半球殘料 `≤ 0.008 mm`），但陡壁處步距會拉寬，殘料需由 Stage 3 確認<br>候選 B：Waterline 精修後，再用 Stage 3 找出殘料超標的區域，只在那些區域補一道 `3D Surface` | **未實測**：用之前先跑 01 → 02 → 03 確認 |
     | 不確定是哪一種 | 先跑一次 Waterline，用 Stage 3 的半徑環／分區報告看實際殘料，再決定 | — |
     | **任何曲面、要用等高線**（2026-12 新增） | 改用 `cl_paths.waterline_paths`（`CLPaths.FCMacro`「精確等高線」）：交點以精確刀尖查詢精修，沒有 OCL 外偏 | **已實測**：半球球心偏差 p99 +0.0006（OCL +0.31） |

   - **不要靠縮小 `SampleInterval` 硬壓**：`0.25 → 0.1` 只改善約一半，計算時間卻變 6 倍。
7. **球刀做不出凸台根部直角**：
   - 最後一層球刀刀尖到 `Z = 10` 時，與球面的接觸點在 `z = 10 + R·sin(asin(r/(R+r)))`（R25 + 球刀 R3 時為 `12.68`），以下會留一圈殘料（實測 `0.08 mm`）。
   - 解法：由 T1 平底刀在根部逐層等高相切清角，刀心半徑 `r_s(z) + r_tool`、層距 `0.2 mm`。層間必須先在本層高度徑向外移，再下刀，否則平底面會掃進曲面。
   - 驗證必須涵蓋 `r → R` 的球根帶，不能只抽樣到 `r = R − 0.5`。
8. **`Adaptive` 的 `KeepToolDownRatio` 預設 `3 mm` 會產生穿料 G0**：
   - log 出現 `Unable to resolve tool down linking path` 時，Adaptive 可能輸出在切削深度、穿過未切材料的 `G0`（實測穿料 `2.0 mm`，實機直接撞刀）。
   - 解法：設 `KeepToolDownRatio = 0`，並在 Stage 2 對每個 `G0` 做「以當下殘留材料」為準的撞刀檢查。
9. **無頭模式後處理四個坑**：
   - **ToolController 要個別 `tc.recompute()`**：沒有 recompute 的 TC 路徑是空的，G-code 會缺 `M6` / `M3`。
   - **進給要給帶單位的字串**：`tc.HorizFeed = "1200 mm/min"`。直接給數字會被當成 mm/s，輸出 `F72000`。
   - **`grbl_post` 預設不輸出 `M6`**：需設 `job.PostProcessorArgs = "--tool-change"`（是連字號，不是底線）。部分版本會輸出成註解 `( M6 T2 )`，解析器要能辨識。
   - **`MillFace` 沒有 `Base` 時刀路為空**：即使 `BoundaryShape = "Stock"`，也要給一個參考面（例如肩部平面）。
10. **大型體素網格不可直接 `makeShapeFromMesh`**：
    - PathSim 結果約 `19 萬`面，直接轉實體會讓 `freecadcmd` 崩潰（`0xC0000005`）。
    - 解法：先 `mesh.decimate()`，並把轉實體放在所有主要輸出存檔之後，崩潰也不影響閉環。
11. **PathSim 只能當粗篩，精確判定要用高度場**：
    - 體素網格頂點有約 `±√3·res` 的量化雜訊（`res = 0.12` 時實測 `±0.27 mm`），無法判定 `0.01 ~ 0.03 mm` 等級的過切或殘料。
    - PathSim 成品體積比設計少 `3,100 mm³`（約 3%），實際上卻零過切。
    - 3 軸垂直刀具的成品必定是高度場，可以用 numpy dexel 高度場（`0.1 mm`）逐格計算刀具下包絡，對解析設計曲面算全場法向誤差，作為 Tier 2/3 的主要判定依據。
12. **Stage 2 要模擬上機的那份 `.nc`，不是 FreeCAD 內部的 `Path`**：
    - 先解析 G-code，`G2/G3` 以 `≤ 0.0005 mm` 弦高插補。弦高 `0.005 mm` 會人為製造約 `0.005 mm` 的假過切。
    - 這樣後處理錯誤（缺 `M6`、`F72000`）與 Post-Process 最佳化造成的變化都會被同一套驗證抓到。
13. **`freecadcmd.exe` 會把 `.json` 參數當成要匯入的檔案**：傳 `.json` 會觸發 FEM 匯入器報錯。腳本設定請改用環境變數（例如 `CASE_CFG=cfg.json`）傳入。

---

## 五、多 Subagent 並行分區優化架構（Surface Decomposition）

由於 FreeCAD / OpenCamLib 在單一進程內主要為單執行緒運算，當工件同時包含「2.5D 平面/外框」、「3D 平緩曲面」與「3D 陡峭側壁」時，把所有工序塞在同一個腳本裡重算非常耗時。更高效的做法是**依曲面幾何特性拆分，派發多個獨立 Subagent 並行各自閉環迭代，最後由主控合併驗證**：

```mermaid
flowchart TD
    M["主控 Agent (Coordinator)<br/>切分工件區域與定義各區公差閘門"] --> A["Subagent A：2.5D 外框與底座平面<br/>MillFace + Profile (粗/精) + Pocket (粗/精)<br/>獨立驗證：外牆 = 0、平面 Z = 10.00 mm"]
    M --> B["Subagent B：3D 頂部平緩曲面 (0°~45°)<br/>3D Surface (Spiral / Circular / 交叉)<br/>獨立驗證：頂部 Scallop 達標、零過切"]
    M --> C["Subagent C：3D 下半部陡峭曲面 (45°~90°)<br/>細步距球刀 Waterline / 整模投影掃描<br/>獨立驗證：min_Z = 10.000 mm、無根部階梯"]
    A --> J["主控合併 (04_merge_and_verify.py)<br/>整併 T1 -> T2 單次換刀 Job<br/>全工件體素模擬 + 交界處重疊檢查"]
    B --> J
    C --> J
    J --> D{"全工件整合驗證 OK？"}
    D -- "NG（交界處接痕或過切）" --> M
    D -- "OK" --> P2["Post-Process 提刀高度與次數最佳化<br/>+ 防撞覆核"]
    P2 --> G["匯出最終 .nc 並由 FreeCAD GUI (Desktop Cockpit) 秀出成品"]
```

### 並行防衝突與合併原則
1. **檔案隔離（嚴禁共寫同一 `.FCStd`）**：每個 Subagent 必須在獨立檔名（例如 `zone_a_flat.py` / `zone_b_top.py` / `zone_c_steep.py` 與各自暫存 `.FCStd`）中呼叫獨立的 `freecadcmd.exe`，彼此互不鎖檔、真正吃滿多核 CPU。
2. **各自閉環達標才回報**：每個 Subagent 只負責把自己的目標區域修到 `03_check_residual.py` 通過，回傳已驗證的工序建構函式與參數。
3. **主控最終整合驗證（Inter-Zone Check）**：
   - 按刀具分組重排（全部 `T1` 平底刀工序 → `M6 T2` → 全部 `T2` 球刀工序），避免多餘換刀。
   - 重點檢查**區域交界處**（例如平緩區與陡峭區在 $45^\circ$ 處是否有適度重疊 `1~2 mm` 避免接痕、陡峭區底緣與 `Z = 10.0 mm` 底座平面是否無縫銜接且不互相過切）。

---

## 六、Post-Process 階段：刀具路徑與提刀最佳化（Retract & Rapid Optimization）

在全工件幾何比對確認 **OK** 之後、正式輸出上機 G-code 之前，應於 **Post-Process 階段** 針對空跑時間與機台動作平順度執行最佳化，重點聚焦於**提刀高度**與**提刀次數**：

### 1. 提刀高度最佳化（Retract Height Optimization）
- **雙層安全高分離（`ClearanceHeight` vs `SafeHeight`）**：
  - **`ClearanceHeight`（全場安全高，如 `Stock ZMax + 5 mm`）**：僅用於換刀（`M6`）、跨越夾具／壓板或跨區長距離移刀。
  - **`SafeHeight`（局部移刀高，如 `當前切削層 Z + 1.5 ~ 2.0 mm`）**：用於同一道工序內相鄰刀路間的快速跳刀，避免每次小移刀都拉回最高點（如 `Z = 45 mm`）浪費大量 Z 軸空跑時間。
- **依區域動態降高**：例如加工底座周圍且路徑不經過中央凸台時，移刀高度無須抬高超過半球頂點；僅當跨距線段與中央凸台包絡干涉時才自動抬升至 `ClearanceHeight`。

### 2. 提刀次數最小化（Retract Count Minimization）
- **FreeCAD CAM 內建最佳化參數**：
  - 2.5D 型腔／面銑（`Pocket` / `MillFace`）：啟用 `KeepToolDown = True`、`MinTravel = True`，讓刀具維持在槽內連續移動而非每換一圈就提刀。
  - 3D 曲面（`3D Surface`）：啟用 `OptimizeLinearPaths = True`、`OptimizeStepOverTransitions = True`，並優先選用連續走刀（`ZigZag`、`Spiral` 或等高螺旋斜進）。
- **Post-Process G-code 後處理管線最佳化（Python 腳本）**：
  1. **合併冗餘提刀指令**：刪除連續重複的 `G0 Z` 抬刀、原地無位移的空提刀，以及相鄰兩道同刀具工序之間多餘的「回全場高 → 立刻又下刀」動作。
  2. **短距安全連接（Short-Link Stay-Down）**：當前後兩段切削終點與起點距離小於閾值（如 `< 2 × D_tool`）且中間路徑無幾何干涉時，將「`G0 提刀 → G0 移位 → G1 下刀`」改為低空微提刀（`+1.0 mm`）或直接貼面切削連接。
  3. **圓弧擬合（G2/G3）**：連續 `G1` 點若都落在同一個「XY 圓弧 + Z 線性」（螺旋圓弧）的容差內（預設 `0.002 mm`），換成一行 `G2/G3 X Y Z I J`。已實作於 `TOOLS/gcode_postprocess.fit_arcs`（`optimize()` 預設開啟，`--no-arcs` 關閉）。
     - 實測：case01 v6 整支 42,147 → **18,846 行**（−55%），重跑 Stage 2/3 仍 ALL PASS（過切 0、殘料 0.0166 / 0.0060）；精確等高線 38,525 → **298 行**（每層就是一圈圓）；等殘料精修、曲面螺旋約 −22%（3D 曲線，Z 不隨角度線性變化的段落不擬合）。
     - 控制器：GRBL、Fanuc、三菱、Siemens 都支援 G17 平面的 G2/G3 與螺旋圓弧（I/J 為相對起點的增量，GRBL 預設 G91.1）。若控制器不支援，用 `--no-arcs`。
  4. **共線微段壓縮**：對 3D 曲面大量微小 `G1` 線段進行容差共線簡化（如 `0.002 mm`），降低 G-code 行數並避免 GRBL 等控制板因指令過密而卡頓。

### 3. 最佳化後強制防撞覆核（Post-Optimization Safety Gate）
- 任何修改過提刀高度、提刀次數或移刀路徑的 `.nc` 檔案，**必須重跑一次 `02_simulate_cut.py`（含 `G0` 快速移動碰撞檢查）與 `03_check_residual.py`**，確認**零快速移動撞刀（Rapid Gouge）、零過切**後，才正式交付上機。

### 4. 虛擬試機（Stage 6：grblHAL 模擬器 + MuJoCo v14 機台，`twin/`）
Stage 2/3 只看「刀尖包絡 vs 工件」；上機前還要問三件事，交給 `twin/`（說明見 `twin/README.md`）：
- **控制器收不收**：用真正的 grblHAL 韌體（編譯成電腦程式，0.005 mm/step）跑 `.nc`，列出拒收行（`error:N`）與警報。
- **整台機器會不會撞**：v14 機台（CNC-DESIGN 模型）照 grblHAL 的實際軌跡移動，檢查刀桿、ER11 螺帽、主軸、相機、探針 vs 毛坯／夾具／工作台；刀刃切到夾具（虎鉗、壓板）另報 `fixture_hit`；軸超行程報 `out_of_travel`。
- **真實工時**：含加減速、轉角降速（長度 ÷ 進給的估算會偏短）。

**新工件一律用工件設定檔 + 一鍵流程**（程式一覽與步驟表見 `twin/PROGRAMS.md`）：

1. `python twin/run_case.py --new <工件>` 產生 `twin/cases/<工件>.json`，再填：
   - `toolpath`：上機用 G-code 路徑；重產它的指令（本案例的 01 → 05）；驗證指令（02 / 03）。
   - `design`：設計形狀，FCStd 的 `Target` 物件或 STEP。
   - `stock`：毛坯。
   - `tools`：刀具。
   - `fixtures`：夾具，`clamps` / `vise` 或自己列。
   - `nominal`：名目擺放位置與刀具伸出。
   - `scenario`：模擬用的擺放誤差、真實伸出、斷刀。
   - `measure`：探棒網格、全景外擴。

   欄位說明在 `twin/workpiece.py` 開頭；範例是 `twin/cases/case01_v7s.json`。
2. `python twin/run_case.py <工件> --regen --verify` 依序執行：
   1. 編程；
   2. Stage 2 / 3 驗證；
   3. 對刀；
   4. 探棒 N × N 量頂面；
   5. 飛拍校正工件；
   6. 修 G-code（G10 L2、G43.1、XY 旋轉）；
   7. grblHAL 虛擬加工；
   8. 刀具檢查；
   9. 比對設計；
   10. 錄播放資料。

   結果在 `twin/out/cases/<工件>/summary.json`，上機用程式是 `setup/<工件>_setup.nc`。
3. 看畫面用 `view_setup.py` / `view_twin.py` / `view_jog.py`，都加 `--case <工件>`。要有顯示器（Windows 或 Linux 桌面）；沒有顯示器的 Linux 只能錄播放資料（`view_setup.py --record-only`），之後拿到有桌面的電腦播放。

對刀、校正、虛擬加工對任何工件通用，**不要為新工件改 twin 的程式**；工件差異都寫進設定檔。

只想用完美對位試跑整支程式（不量測）：

```bash
python3 twin/demo_case01.py --case case01_v6 --setup clamps --video run.mp4
```

**Windows 原生**（不需 WSL）：`powershell -ExecutionPolicy Bypass -File twin\windows\setup_windows.ps1` 一次設定好（w64devkit GCC 編譯 grblHAL 模擬器並套用 Windows stdin 補丁、FreeCAD 匯出 v14 網格、MuJoCo 用 glfw 渲染），說明與實測結果見 `twin/windows/README_windows.md`；路徑預設由 `twin/twin_paths.py` 依平台決定。

case01 v6 實測：
- 原本的 `.nc` 在 grblHAL 上**整段 T2 半球螺旋被拒收**：`dome_spiral` 的註解有巢狀括號，FreeCAD 後處理又吃掉內層 `(`，變成 `(… c40,40,10) zf 10 …)`，第一個 `)` 就結束註解，後面的字被當成 G-code（error:2 / error:93）。Stage 2/3 解析器會忽略註解，所以 ALL PASS 也抓不到。已修：產生器改方括號、Stage 5 `sanitize_comments`、twin 靜態檢查。
- 修好後 0 拒收，grblHAL 工時 51.7 min（另 3 次人工換刀）；用 8 mm 高虎鉗鉗口夾毛坯底部 → `T1_08_PerimeterRough` 切到 z 8 時切到鉗口（外框切到 z 0.15，夾持必須在毛坯外側或底下墊高）。

**上機流程（`twin/setup_session.py`，v14 的相機 + 稜鏡 + 探棒）**：先校刀 → 探棒量工件高度 → 相機拍全景 → 修 G-code → grblHAL 加工 → 刀具檢查。
twin 保管真相（毛坯實際位置、歪斜、墊板、刀具實際伸出長、會不會斷刀），agent 只知道名目值。`twin/run_setup.py`（舊名 `demo_setup_case01.py`；以下是最早用 3 點探棒的 case01 v6 紀錄）實測：

| | 真相 | 量到 | 誤差 |
| :--- | :--- | :--- | :--- |
| 刀具伸出長 T1 / T2（名目 40） | 41.27 / 33.60 | 41.275 / 33.595 | ±0.005 |
| 毛坯頂面（下面墊 5 mm） | 151.000 | 150.999（3 點） | −0.001 |
| 設計原點 XY | (−37.63, −41.84) | (−37.649, −41.859) | 0.019 |
| 歪斜 | 0.6° | 0.5999°（G-code 旋轉 XY、I/J） | −0.0001° |

- 照量測值修好的程式：0 拒收、0 碰撞，底座平面誤差 +0.005（就是刀長量測誤差）。T2 在半球螺旋中途斷 1.8 mm（故障注入）→ 刀具檢查判定 `broken_or_chipped`，半球過切最深 1.25 mm（斷掉的球刀變平頭，外角切進斜面）。
- 不量測、直接用名目值：跑了 51 分鐘後在 `T1_08_PerimeterRough` 切進台面（墊板 5 mm + 刀長差）。
- 機台限制：相機焦平面最高只到台面上 30 mm，36 mm 高的毛坯只能離焦 11 mm 拍全景；校刀位置刀尖離稜鏡座底板約 2 mm，刀比猜的長 2 mm 以上就會撞（先偏高 5 mm 再找）。
- **工件高度要配合機台**：v14 的設計工件是 25 mm 高（CNC-DESIGN sandbox 120 × 80 × 25）。case01 因此加了縮小版 `cfg_v7s.json`
  （`"model": {"size": 80, "base": 5, "R": 19}`，毛坯 82 × 82 × 25；尺寸參數在 `claude_case01/case_geom.py`，01 / 02 / 03 / 05 共用）：
  Stage 3 ALL PASS（過切 0、殘料 0.0187 / 0.0058），grblHAL 工時 38.8 min。上機流程演練（墊板 2 mm → 頂面 z 137）：全景對焦（離焦 0），
  量測誤差與原版相同（原點 0.019、頂面 −0.001、刀長 ±0.005、歪斜 −0.0001°），加工 0 碰撞、底座平面誤差 +0.005；
  斷刀被刀具檢查抓到；不量測直接跑 → `T1_08_PerimeterRough` 切進台面。
- 改用工件設定檔後（2026-12-08，`run_case.py case01_v7s`，探棒 5 × 5 網格）：
  - 對刀誤差 ±0.005；
  - 原點誤差 (−0.029, −0.019)，歪斜誤差 −0.0004°；
  - 加工 0 碰撞，38.79 min；
  - 斷刀抓到，殘料中位數 0.005；
  - 結果與改前相同，全流程約 6 min。

---

## 七、案例歸檔規範與 AI Agent 按需讀取守則

每次完成一個 CNC 範例後，必須在 `cnc_cases/` 目錄下建立獨立的 Markdown 案例檔（如 `cnc_cases/case_01_hemisphere_boss.md`），作為後續相似曲面的設計參考庫：

1. **單檔自包含歸檔**：每個案例 `.md` 檔除記錄「工件規格、曲面分區與對應刀路策略、迭代排錯過程、三層驗證數據」外，**必須在文件末尾以折疊區塊（`<details>`）完整附錄純文字的 3D 模型 `STEP` 檔與最終驗證通過的 `G-code` 檔**，確保單一 Markdown 即可完整還原模型與刀路。
2. **頂部行號索引（`AI_AGENT_READING_DIRECTIVE`）**：案例檔開頭必須標註精確的行號區間（`SUMMARY_LINES`、`RAW_STEP_LINES`、`RAW_GCODE_LINES`）。
3. **AI Agent 按需讀取守則（強制執行）**：
   - **一般設計參考、查詢曲面刀路策略或比對參數時**：AI Agent **僅讀取 `SUMMARY_LINES`（前半段設計摘要）**，**嚴禁**把末尾數千至數萬行的 `STEP` 與 `G-code` 原始碼全部讀入 Context，避免耗盡 Token 視窗與稀釋注意力。
   - **僅在必要時才局部讀取**：只有當任務明確需要**還原 3D CAD 模型（STEP）**、**查核特定行段 G-code**、或**執行 Post-Process G-code 逐行最佳化**時，AI Agent 才可依頂部標註的行號區間（`StartLine` / `EndLine`）精準讀取 `STEP` 或 `G-code` 區塊。

---

## 八、通用工具庫 `TOOLS/`（可跨案例複用）

每個新案例的 `01~06` 腳本只放**案例專屬**的東西（幾何、工序參數、Tier 1 規則、分區與公差），通用邏輯一律 `import` 自 `TOOLS/`。
範本：STEP 輸入的一般工件用 `claude_test01/`，球面用 `claude_case01/`；範本的 03（目標、規則、分區）是那個工件專屬的，新工件要重寫，不是只改參數。

```python
sys.path.insert(0, os.path.join(HERE, "..", "TOOLS"))
```

參考實作：`claude_case01/`（01~06 皆已改為呼叫 TOOLS，重跑結果與改寫前逐項相同）。

### 模組一覽

| 模組 | 需要 FreeCAD | 用在哪個 Stage | 功能 |
| :--- | :-: | :-: | :--- |
| `gcode_parser.py` | 否 | 2 / 3 / 5 | `parse_nc(path)` 解析實際上機的 `.nc`。<br>支援 G0~G3、G90/G91、整圈與螺旋圓弧，弦高預設 0.0005 mm。<br>工序名取自 `(Begin operation: ...)`，刀號同時認 `M6 Tn` 與被註解的 `( M6 Tn )`。 |
| `heightmap_sim.py` | 否 | 2 / 5 | `simulate(moves, tools, stock, res, feeds)`：3 軸高度場（dexel）切削模擬，**Tier 2/3 的主判定依據**。<br>同時做 G0 撞刀檢查（以當下殘留材料判斷）、每工序 G1 範圍與實際進給（`minF/maxF`）統計、工時估算（用檔案中的實際 F，沒有 F 才用 `feeds`）。<br>刀型 `Tool("flat"/"ball"/"bull", r, corner_r)`。 |
| `pathsim_runner.py` | 是 | 2 | `run_pathsim()`：PathSim 體素模擬（刀尖對齊 Z=0）。<br>`save_compare_doc()`：輸出 `Target` / `Target_SideBySide` / `CutMaterial_Mesh` 比對檔。<br>`add_solid_from_mesh()`：先 decimate 再轉 `CutMaterial_Solid`，務必最後才呼叫。 |
| `residual_check.py` | 否 | 3 | 三層閘門的通用部分：<br>`Gate`（收集 PASS/NG）、`check_coverage`（Tier 1 規則表）、`full_field_errors`（全場法向誤差）、`overcut_check`、`regional_report`、`slope_regions`（依坡度預設分區）、`ring_profile`、`save_error_map`（PNG）、`write_result`。 |
| `target_heightmap.py` | 是 | 1 / 3 | `heightmap_from_shape(shape, xs, ys)`：從任意實體算出設計目標高度場，**讓自由曲面也能做全場檢查**。`with_grad=True` 另回傳每格三角面斜率（給 `CLField`）。<br>`mesh_from_shape`：低記憶體細網格（粗三角化 + 參數空間細分，Gotcha 19），預設使用；法向弦高約 0.001 mm。 |
| `analytic_paths.py` | 否 | 1 | 解析刀路，產生的 G-code 塞進 `Path.Op.Custom`（務必 `feed_units="mm/s"`，見 Gotcha 16）：<br>`sphere_spiral`（球面螺旋，等 3D 步距、零提刀；只做部分球帶時用）<br>`sphere_root_flat_contours`（平底刀球根清角）<br>`scallop_stepover`（殘料高度反推步距）<br>`sphere_center_deviation`（診斷球刀刀位偏差，例如 OCL Waterline）。 |
| `dome_spiral.py` | 否 | 1 | `dome_spiral(sphere, tool_r, scallop, ...)`：**整顆凸球面一條螺旋**（頂點 → 底面），含：<br>切向進刀（在切線／法向平面走 1/4 圓弧著陸，不垂直插入頂點）與切向退刀<br>頂點降速：`F·clamp(sin β / sin β_ref, min_feed_ratio, 1)`，β = 刀軸與接觸點法向夾角（越近頂點有效切速越接近 0）<br>`info` 回傳步距、圈數、G1 長度、含降速的工時估算。也可當 CLI 直接輸出 `.nc`。 |
| `fc_dome_spiral.py` | 是 | 1 | `add_dome_spiral_op(job, tc, base=model, face="FaceN", scallop=...)`：從球面自動讀球心／半徑／底面，在 Job 中建立 Custom 工序（F 自動 ÷60、自動處理無頭雙刀問題）。<br>`sphere_from_face(face)`：只接受凸、向上、無倒勾的球面。 |
| `surface_spiral.py` | 否 | 1 | `CLField`：設計高度場上的球刀 drop-cutter（向量化；每格帶三角面斜率做平面片接觸，陡壁不低估）。<br>`surface_spiral(field, center, scallop, z_floor=, boundary=)`：曲面螺旋（surface spiral）（CL 弧長等距、u 正規化讓所有方向同時到底、最後等高圈、切向進退刀、頂點降速）。 |
| `cl_paths.py` | 否 | 1 | CL 高度格點上的精修刀路：`cl_grid`、`contours`（marching squares + 交點精修 + 串成迴圈）、`waterline_paths`（精確等高線）、`scallop_paths`（接觸點等殘料精修，多峰自動分岔合併）、`geodesic_distance`（16 鄰域 Dijkstra）、`ball_envelope`（球刀可達性 / 殘料區偵測）。 |
| `fc_cl_paths.py` | 是 | 1 | `add_scallop_op(...)`、`add_waterline_op(...)`：從選取面建 Custom 工序；回傳 `unreachable_pct`（球刀碰不到的比例）。<br>`stock_heightmap(job)`：在製毛坯（後處理 + 高度場模擬）。`add_rest_op(...)`：殘料加工（殘料區整理：閉運算 + 去小斑點）。 |
| `macros/CLPaths.FCMacro` | 是（GUI） | 1 | GUI 巨集：選曲面 → 方法（等殘料精修 / 精確等高線 / 殘料加工）→ 參數 → 新增工序；球刀碰不到 > 0.5% 時提示。 |
| `fc_surface_spiral.py` | 是 | 1 | `add_surface_spiral_op(job, tc, base, faces, scallop=...)`：自動取選取面的最高點當中心、最低 Z 當底面、外框當邊界；用整個模型建高度場（不撞選取面以外的幾何），建立 Custom 工序。 |
| `macros/SurfaceSpiral.FCMacro` | 是（GUI） | 1 | GUI 巨集：選一個或多個曲面 → 對話框（球刀、殘料、底面高度、最後等高圈、解析度）→ 新增工序。 |
| `macros/DomeSpiral.FCMacro` | 是（GUI） | 1 | GUI 巨集：在 Job 模型上點選球面 → 執行 → 對話框選球刀與參數 → 新增工序。可直接從 repo 執行；複製到使用者巨集資料夾時，請把檔頭 `TOOLS_DIR` 改成 repo 的 `TOOLS` 路徑。 |
| `cam_helpers.py` | 是 | 1 | 無頭 CAM 避坑函式：<br>`setup_tc`（進給帶 mm/min 單位）、`add_tool_controller`（最後才加第二把刀）、`clear_expr`、`timed_recompute`（單工序計時，空刀路自動重算並警告）、`recompute_tcs`、`post_grbl`（自動加 `--tool-change`）、`using_tc`（Job 已有兩把刀時建立工序，例如最後銑的外框）。 |
| `gcode_postprocess.py` | 否 | 5 | `optimize(src, dst, tools, stock)`，也可用 CLI 執行：<br>依當下材料高度場降低工序內提刀、刪零長度 G1、**圓弧擬合 G2/G3**（`fit_arcs`，容差 0.002，`--no-arcs` 關閉）、共線壓縮（以模態進給判斷 F 是否真的改變）。 |
| `archive_case.py` | 否 | 歸檔 | CLI：組裝「摘要 + STEP + G-code」的自包含案例 `.md`，回填 `AI_AGENT_READING_DIRECTIVE` 行號，並以 assert 自檢。 |
| `selftest.py` | 是 | — | 以半球為基準測試上述模組（含 dome spiral 與雙刀 Job 中建立工序、F 單位）。**修改 TOOLS 後先跑一次**：`freecadcmd.exe TOOLS\selftest.py` 要得到 `SELFTEST: OK`。 |

### 新案例最小骨架

```python
# 02_simulate_cut.py
from gcode_parser import parse_nc
from heightmap_sim import Tool, simulate
moves, ops = parse_nc(nc)
sim = simulate(moves, {1: Tool("flat", 3), 2: Tool("ball", 3)}, STOCK, res=0.1, feeds={1: 1200, 2: 900})
# sim.hm.H 存 .npy；sim.gouges 必須為空；sim.op_stats 給 Tier 1

# 03_check_residual.py
import residual_check as RC
gate = RC.Gate()
RC.check_coverage(op_stats, RULES, gate)                       # 案例專屬規則
F = RC.full_field_errors(H, xs, ys, target)                    # target: 解析函數，或 target_heightmap 陣列
RC.overcut_check(F, gate, tol=0.010)
RC.regional_report(F, REGIONS, TOLS, gate)                     # 或 RC.slope_regions(F, part_mask, floor_z)
RC.write_result("stage3.json", gate)
```

### 使用限制（TOOLS 目前**不**檢查的項目）

- **刀柄 / 夾頭碰撞**：只模擬切削刃形狀，深腔或高凸台要另外確認刀長、刃長與夾頭間隙。
- **只適用 3 軸垂直刀具、無倒勾的工件**：高度場模型的前提。
- **切削負載與機台動態**：工時以「長度 ÷ 實際 F」估算，未含加減速。
- **Tier 1 規則與分區公差由各案例自訂**，TOOLS 不預設數值。

### 工具相關補充 Gotchas

14. **`freecadcmd` 在 Windows 的 stdout 是 cp950，在 Linux（conda-forge 版）預設是 ASCII**：`print` 出現 `³`、`²`、`√` 等字元會丟出 `UnicodeEncodeError`，而且**被靜默吞掉**，腳本中途停止卻沒有錯誤訊息，下游還可能讀到上一輪的舊 `stage3_*.json`。
    - `residual_check.py` 已內建安全 print。
    - 自寫腳本輸出請避免這些字元，並在每輪開始前刪掉舊的結果檔。
    - Linux 上連中文都會中止（`'ascii' codec can't encode`），執行前先設：`LANG=C.UTF-8 LC_ALL=C.UTF-8 PYTHONIOENCODING=utf-8 QT_QPA_PLATFORM=offscreen`。
15. **`Adaptive` 每次執行的輸出不完全相同**：同一組參數兩次 recompute 的指令數不同（例如 19,809 對 19,812）。比對重構前後的 G-code 時要逐工序比較，最終以 Stage 3 判定為準，不能直接 diff 整份 `.nc`。
16. **`Path.Op.Custom` 文字裡的 `F` 會被當成 mm/s，後處理再 ×60**：
    - 寫 `F900` 會輸出 `F54000`、`F1200` 會輸出 `F72000`。case01（v4 以前）的球根清角與下半球螺旋都中了這個坑，歸檔的 G-code 也是；舊的工時估算只用「每把刀的額定進給」，所以沒有抓到。
    - 解法：寫進 Custom 的 F 要先 ÷60。`analytic_paths` 的函式與 `dome_spiral` 都有 `feed_units="mm/s"` 參數，`fc_dome_spiral` 會自動使用。
    - 驗證：`gcode_parser` 現在會記錄每段的實際 F，`heightmap_sim` 的 `op_stats` 有 `minF / maxF`，工時也改用實際 F 估算。Tier 1 要加「每道工序 `maxF` ≤ 該刀額定進給」的規則（case01 的 03 已加）。
17. **毛坯外擴量小時，粗銑到 Z0 會在粗銑階段就把工件切離料框**：
    - case01 毛坯每邊只多 1 mm，`Adaptive` `FinalDepth = 0` 會把外圍整圈清到 Z0，後面所有精修都在一個已經分離的工件上做（實機會飛出去）。
    - 解法：外框最後銑時，粗銑 `FinalDepth` 只到底座頂面（case01 為 Z10），外框再由 `Profile` 分層側銑到留肉厚（`T1_08` 粗 OffsetExtra 0.2、每層 2.5 mm → `T1_09` 精 0）。
    - Tier 1 以「非外框工序 `minZ >= 底座頂`」檢查。
18. **FreeCAD 內附的 OpenCamLib 不適合拿來做大量自訂 drop-cutter 查詢**：
    - `BatchDropCutter` 預設 4 執行緒，在 freecadcmd 裡直接 `SIGSEGV`；`setThreads(1)` 才能跑。
    - 單執行緒很慢：半球三角化 deflection 0.002（18 萬面）時只有約 100 點/s（`PathDropCutter` 約 500 點/s），一條螺旋要幾萬點。
    - 解法：`surface_spiral.CLField` 改在設計高度場上做球刀包絡（向量化 + 由近到遠剪枝），每格帶三角面斜率做平面片接觸；約 8,000 點/s，半球解析場刀尖誤差 < 0.0001 mm。
    - 解析度 `res="auto"`：先用 0.1 mm，選取面有 > 70° 的陡壁時改 0.05 mm（陡壁上單一三角面的平面外插會高估刀尖、留殘料：半球 75~90° 帶 0.1 mm → +0.034、0.05 mm → +0.006）。
19. **OCC 細三角化（deflection 0.002）記憶體爆量，8 GB 電腦會當掉** → 已改用 `target_heightmap.mesh_from_shape`：
    - 實測 `shape.tessellate(0.002)`：case03 多峰 68 萬面要 **9.9 GB、144 s**；case02 約 3 GB；有極點的 B-spline（中心一列控制點收斂成一點）更糟。設計高度場之後的步驟全部加起來只要約 300 MB。
    - 解法：OCC 只做**粗**三角化（deflection 0.02，快、省記憶體、正確處理修剪邊界與孔），再把每個曲面三角形在 (u, v) 參數空間細分 4×4，新點直接在曲面上精確求值（弦高約 0.02 / 16 ≈ 0.0013，比原本 0.002 更準）。平面不細分；只處理和範圍相交的面。
    - 兩個細節：(1) 點的 (u, v) 用 `Face.getUVNodes()` 求值後依 3D 座標對回 `tessellate()` 的點（`surf.parameter()` 逐點投影在 B-spline 上約 5 ms/點，多峰要 91 s）；(2) **極點在參數空間是一段線**：接到極點的三角形，細分點的 u 只用非極點頂點的權重內插，否則扇形之間留洞（實測半球頂點半徑 1.3 mm 的洞）。
    - 結果（`compare_spiral.py` 全流程峰值記憶體）：多峰 **10 GB → 757 MB**、自由曲面 → 825 MB、半球 → 882 MB；多峰等殘料精修計算 166 s → 24 s、自由曲面曲面螺旋 52 s → 16 s。
    - 設計高度場會快取重用（`fc_surface_spiral.build_field`，同模型、同範圍、同解析度，最多 2 份）。
20. **自訂刀路的直線段一定要限長並重新投影**：
    - `surface_spiral` 在多峰曲面上，相鄰射線一條越過鞍部、一條沒有，內插出的刀位跳很遠，直線 G1 切穿中間的地形（實測過切 0.051 mm）。
    - 解法：任何相鄰刀位 XY 距離 > 0.4 mm 就插點並以 `CLField.tip` 重新投影（已加入 `surface_spiral`；`cl_paths` 的迴圈與連接段本來就 ≤ 0.4 mm 且逐點投影）。
21. **比較兩個高度場時，取樣點必須是同一點**：
    - 可達性判定曾把 0.2 mm 格點的包絡拿去和「最近的 0.1 mm 格中心」比；兩點最多差 0.07 mm，60° 坡上高度就差 0.12 mm，結果把 36% 的面誤判成球刀碰不到。
    - 解法：CL 格點對齊設計高度場的格中心、間距取整數倍（`fc_cl_paths` 已改）。
22. **`surface_spiral` 多選相鄰面時，螺旋只走到內側那個面的邊（已修，2026-12-08）**：
    - test01：凸台平頂 r12 + R3 圓角 r12→15 一起選。射線外框以前取「最近的外框」→ 停在 r12 + 刀半徑，圓角下半部沒精修，而且不報錯。
    - 已修：`surface_spiral._ray_boundary` 改成「離開所有選取面外框的聯集」才算出界（共用邊不算）。舊結果若用過多選面，要重跑 Stage 3 確認。
23. **平頂凸台的螺旋中心（已修）**：「選取面最高點」在平頂時只是三角化的任意頂點（常在邊緣）。已改成平頂面的形心；仍建議平頂或環形頂直接給 `center=(x, y)`。
24. **`residual_check.check_coverage` 同時給 `ge` 和 `le` 時，`le` 被忽略（已修）**：現在可同時給（= 範圍），兩個都要過；規則沒有 eq / ge / le 會直接報錯。
25. **兩個看起來像錯誤、其實無害的訊息**：
    - `freecadcmd 02_simulate_cut.py out/x.nc tag` 印 `File format not supported`：freecadcmd 想把 `.nc` 參數當檔案開，腳本自己會讀參數，不影響結果。
    - Adaptive 粗銑遇到圓角（環面）印 `face Toroid not handled, assuming not vertical`：只影響它判斷陡壁，粗銑結果正常（test01 Stage 3 殘料 0）。
26. **twin 的「比對設計」不能取代 Stage 3**：twin 高度場格點 0.5 mm，垂直壁、台階旁的格子差一整個壁高。`workpiece.compare` 已排除陡壁（坡度 > 60° 和旁邊一格，報告裡 `wall_cells_skipped`），只當加工後的大致確認；過切／殘料判定以 Stage 3（0.1 mm、法向誤差）為準。

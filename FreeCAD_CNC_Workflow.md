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

## 二、粗銑（Roughing）刀路生成方式與適用曲面

| 刀路類型（FreeCAD 模組） | 核心參數 / 走刀模式 | 刀路特徵 | 最合適的曲面與幾何類型 |
| :--- | :--- | :--- | :--- |
| **`MillFace`**<br>(`Path.Op.MillFace`) | `BoundaryShape`: `Stock` / `Boundbox` / `Perimeter` / `Face Region`<br>`ClearingPattern`: `ZigZag` / `Offset` / `ZigZagOffset` / `Line` / `Grid` | 針對毛坯頂面做平面掃平，快速去除毛坯表皮不平整與頂部餘量。 | **毛坯頂面開粗（Facing）**：用於第一道工序，將毛坯頂面（如 `Z = 36 → 35 mm`）削平。 |
| **`Profile`**<br>(`Path.Op.Profile`) | `Side`: `Outside` / `Inside`<br>`StepDown` 分層下刀<br>`OffsetExtra` 預留側壁精修餘量 | 沿零件投影輪廓內側或外側垂直分層切槽。 | **零件外輪廓開粗與毛坯外圍去料**：`StartDepth` 須從毛坯頂面起算以消除外圍圍牆，並留 `0.2~0.3 mm` 給側壁精修。 |
| **`Pocket Shape`**<br>(`Path.Op.Pocket`) | `ClearingPattern`: `ZigZagOffset`、`Offset`、`ZigZag`、`Line`、`Grid`<br>`CutMode`: `Climb` / `Conventional` | 對指定平面或型腔邊界進行分層挖除。 | **2.5D 平底凹槽、階梯平台、底座肩部開粗**：開粗時可將 `FinalDepth` 設為 `目標 Z + 0.3 mm` 預留平面精銑餘量。 |
| **`Adaptive`**<br>(`Path.Op.Adaptive`) | `OperationType`: `Clearing` / `Profiling`<br>恆定吃刀角與擺線路徑 | 維持刀具包角與切削負載恆定，避免轉角突然滿刀斷刀，適合大深切。 | **深型腔、難切削材料（不鏽鋼、硬鋁）、高效率高速開粗**。 |
| **`Waterline`**<br>(`Path.Op.Waterline`) | `Algorithm`: `OCL Dropcutter` / `Experimental`<br>`LayerMode`: `Multi-pass`<br>`BoundaryAdjustment` 留餘量 | 依 Z 軸高度一層層沿 3D 曲面輪廓等高切削，產出階梯狀開粗造型。 | **3D 凸曲面 / 自由曲面 / 凸半球面粗銑**：安全地由上往下分層剝除曲面周圍大量毛坯，並留 `0.5 mm` 精修餘量。 |
| **`Drilling` / `Helix`**<br>(`Path.Op.Drilling` / `Helix`) | `PeckEnabled`、`PeckDepth` / 螺旋漸進下刀 | 垂直啄鑽或螺旋切入孔位。 | **貫穿孔、盲孔、深槽預鑽落刀孔**。 |

---

## 三、精銑（Finishing）刀路生成方式與適用曲面

| 刀路類型 / 走刀模式 | 技術特性 | 優缺點 | 最合適的曲面與幾何類型 |
| :--- | :--- | :--- | :--- |
| **`Pocket Shape` / `MillFace`（平面精修）** | 平底端銑刀對預留 `0.2~0.3 mm` 餘量的平面執行單層光面切削（`StepOver 25%~35%`）。 | 底面平整光亮、Z 軸尺寸精確，必須在換球刀前由平底刀完成。 | **底座肩部平面、2.5D 平底槽底面、階梯基準面**。 |
| **`Profile`（側壁零餘量精修）** | 平底端銑刀以 `OffsetExtra = 0` 沿外框或內壁做全高/分層光順切削。 | 消除粗銑接痕、保證外徑/內孔尺寸公差。 | **2.5D 垂直側壁、底座外輪廓精修**。 |
| **`3D Surface` — `Spiral`**<br>(`CutPattern = Spiral`) | FreeCAD 內建：在 **XY 平面**畫等距螺旋（間距 = StepOver），再以 Drop-Cutter 投影到曲面。 | 幾乎不提刀、無急停換向、進給平滑；但 XY 等距 → **陡坡處 3D 步距被拉寬**（70° 坡約 2.9 倍），只選曲面時會在邊界提早停（Gotcha 2），**沒有「最後等高繞一圈」選項**（要另補一道單層等高圈），計算較耗時。解析球面請改用 `dome_spiral`。 | **凸/凹半球面、圓形凸台、軸對稱曲面的頂部平緩區（$0^\circ \sim 45^\circ$）**。 |
| **`3D Surface` — `Circular` / `CircularZigZag`** | 同心圓單向或往復繞圈切削。 | 貼合圓形對稱曲面，計算比 `Spiral` 穩定，但每圈換徑處有微小接痕。 | **圓形碟面、圓錐面、球面平緩區**。 |
| **`3D Surface` — `Offset`** | 沿著目標曲面邊界形狀逐圈向內等距偏置。 | 邊緣貼合度佳，適合非圓形輪廓。 | **矩形倒圓角凸台、不規則外框的 3D 自由曲面與島嶼型腔**。 |
| **`3D Surface` — `ZigZag`** | 沿指定角度（`CutPatternAngle`）平行往復直線掃描。 | 運算快、總行程短；但**在 $> 45^\circ$ 陡峭側壁處步距會被拉寬**。 | **平緩斜面、波浪面、大面積緩坡模具**；可採 `0°` + `90°` 兩道交叉掃描補足兩側步距。 |
| **`3D Surface` — `Line`** | 平行單向掃描（每次回程提刀空跑回起點）。 | 全程維持一致的順銑/逆銑切削力，表面一致性高，但工時長。 | **高精度模具表面、表面紋路方向性要求嚴格的曲面**。 |
| **`3D Surface` (`ScanType = Rotational`)** | 四軸旋轉掃描模式（繞旋轉軸進給）。 | 需具備第四軸（A/B 軸）硬體與後處理器支援。 | **圓柱浮雕、凸輪、葉片、360° 包覆圓周曲面**。 |
| **`Waterline`（細步距陡壁精銑）**<br>(`StepDown = 0.2 ~ 0.5 mm`) | 以極小 Z 軸層厚沿曲面等高線精修。 | 解決 3D Surface 在陡峭處步距拉寬及邊界提早截斷的問題；但在頂部平坦處層距會過寬。⚠️ **FreeCAD 1.1 的 OCL Waterline 實測會往外偏 0.04~0.35 mm（少切）**，公差 `< 0.15 mm` 時不可單獨當最終精修，處理方式見第四節第 6 條。 | **陡峭側壁（坡度 $> 45^\circ$）的粗銑、半精銑，或公差寬鬆的精修**。 |
| **`Custom` 解析刀路**<br>(`Path.Op.Custom`) | 以 Python 依曲面公式直接算出刀心軌跡（例如球面螺旋），寫入 Custom 工序的 `Gcode`。⚠️ Custom 文字裡的 `F` 會被當成 mm/s（見第四節第 16 條）。 | 精度只受弦高控制，計算幾乎不花時間（實測 0.1 s），可做連續螺旋、零提刀；但只適用於能寫出公式的曲面。 | **公差嚴格的解析曲面陡壁區**：半球下半部、圓柱、圓錐側壁、凸台根部清角（平底刀逐層相切）。 |
| **任意曲面 3D 等步距螺旋**<br>(`TOOLS/fc_surface_spiral.py` / `SurfaceSpiral.FCMacro`) | 選一個或多個曲面（含自由曲面）。以 0.1 mm 設計高度場做球刀 drop-cutter，從最高點出發，沿刀心曲面的**弧長**等距排螺旋；刀尖降到底面那圈為止，最後等高繞一圈；切向進／退刀、頂點降速。 | 內建 Spiral 的骨架加上 dome spiral 的優點；陡坡不會拉寬步距、不會在邊界提早停。計算約 1 分鐘（內建 Spiral 同條件 > 30 分鐘仍算不完）。驗證數據見 `claude_case02/README.md`。 | **自由曲面凸起、無解析式的曲面**（中心要選在凸起頂部；分離的多個凸起請分開做）。球面請用 dome spiral（更快更準）。 |
| **整顆球面一條螺旋**<br>(`TOOLS/fc_dome_spiral.py` / `DomeSpiral.FCMacro`) | 選一個凸球面，自動讀出球心、半徑、底面，從頂點一路螺旋到底（等 3D 步距）。含切向進／退刀、頂點附近降低進給，產生一道 `Custom` 工序。 | 一道工序取代「上半球 3D Surface + 下半球螺旋」，零提刀、無接痕。case01 實測 T2 精修 20.7 → 14.0 min，上半球殘料 0.008 → 0.0054 mm。 | **凸半球、球冠**（球面下緣不可低於球心，否則有倒勾）。 |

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
  3. **共線微段壓縮**：對 3D 曲面大量微小 `G1` 線段進行容差共線簡化（如 `0.005 mm`），降低 G-code 行數並避免 GRBL 等控制板因指令過密而卡頓。

### 3. 最佳化後強制防撞覆核（Post-Optimization Safety Gate）
- 任何修改過提刀高度、提刀次數或移刀路徑的 `.nc` 檔案，**必須重跑一次 `02_simulate_cut.py`（含 `G0` 快速移動碰撞檢查）與 `03_check_residual.py`**，確認**零快速移動撞刀（Rapid Gouge）、零過切**後，才正式交付上機。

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

每個新案例的 `01~06` 腳本只放**案例專屬**的東西（幾何、工序參數、Tier 1 規則、分區與公差），通用邏輯一律 `import` 自 `TOOLS/`：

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
| `target_heightmap.py` | 是 | 1 / 3 | `heightmap_from_shape(shape, xs, ys)`：從任意實體算出設計目標高度場，**讓自由曲面也能做全場檢查**。<br>deflection 0.002 時實測最大低估 0.0033 mm。`with_grad=True` 另回傳每格三角面斜率（給 `CLField`）。 |
| `analytic_paths.py` | 否 | 1 | 解析刀路，產生的 G-code 塞進 `Path.Op.Custom`（務必 `feed_units="mm/s"`，見 Gotcha 16）：<br>`sphere_spiral`（球面螺旋，等 3D 步距、零提刀；只做部分球帶時用）<br>`sphere_root_flat_contours`（平底刀球根清角）<br>`scallop_stepover`（殘料高度反推步距）<br>`sphere_center_deviation`（診斷球刀刀位偏差，例如 OCL Waterline）。 |
| `dome_spiral.py` | 否 | 1 | `dome_spiral(sphere, tool_r, scallop, ...)`：**整顆凸球面一條螺旋**（頂點 → 底面），含：<br>切向進刀（在切線／法向平面走 1/4 圓弧著陸，不垂直插入頂點）與切向退刀<br>頂點降速：`F·clamp(sin β / sin β_ref, min_feed_ratio, 1)`，β = 刀軸與接觸點法向夾角（越近頂點有效切速越接近 0）<br>`info` 回傳步距、圈數、G1 長度、含降速的工時估算。也可當 CLI 直接輸出 `.nc`。 |
| `fc_dome_spiral.py` | 是 | 1 | `add_dome_spiral_op(job, tc, base=model, face="FaceN", scallop=...)`：從球面自動讀球心／半徑／底面，在 Job 中建立 Custom 工序（F 自動 ÷60、自動處理無頭雙刀問題）。<br>`sphere_from_face(face)`：只接受凸、向上、無倒勾的球面。 |
| `surface_spiral.py` | 否 | 1 | `CLField`：設計高度場上的球刀 drop-cutter（向量化；每格帶三角面斜率做平面片接觸，陡壁不低估）。<br>`surface_spiral(field, center, scallop, z_floor=, boundary=)`：任意曲面 3D 等步距螺旋（CL 弧長等距、u 正規化讓所有方向同時到底、最後等高圈、切向進退刀、頂點降速）。 |
| `fc_surface_spiral.py` | 是 | 1 | `add_surface_spiral_op(job, tc, base, faces, scallop=...)`：自動取選取面的最高點當中心、最低 Z 當底面、外框當邊界；用整個模型建高度場（不撞選取面以外的幾何），建立 Custom 工序。 |
| `macros/SurfaceSpiral.FCMacro` | 是（GUI） | 1 | GUI 巨集：選一個或多個曲面 → 對話框（球刀、殘料、底面高度、最後等高圈、解析度）→ 新增工序。 |
| `macros/DomeSpiral.FCMacro` | 是（GUI） | 1 | GUI 巨集：在 Job 模型上點選球面 → 執行 → 對話框選球刀與參數 → 新增工序。可直接從 repo 執行；複製到使用者巨集資料夾時，請把檔頭 `TOOLS_DIR` 改成 repo 的 `TOOLS` 路徑。 |
| `cam_helpers.py` | 是 | 1 | 無頭 CAM 避坑函式：<br>`setup_tc`（進給帶 mm/min 單位）、`add_tool_controller`（最後才加第二把刀）、`clear_expr`、`timed_recompute`（單工序計時，空刀路自動重算並警告）、`recompute_tcs`、`post_grbl`（自動加 `--tool-change`）、`using_tc`（Job 已有兩把刀時建立工序，例如最後銑的外框）。 |
| `gcode_postprocess.py` | 否 | 5 | `optimize(src, dst, tools, stock)`，也可用 CLI 執行：<br>依當下材料高度場降低工序內提刀、刪零長度 G1、共線壓縮（以模態進給判斷 F 是否真的改變）。 |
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
19. **OCC 三角化遇到「極點」的 B-spline 會吃光記憶體**：
    - 以極座標建的 B-spline（中心一整列控制點收斂成一點），`tessellate(0.005)` 就用掉 3 GB、0.002 記憶體不足。
    - 自由曲面請用矩形參數域、無退化邊的 B-spline（見 `claude_case02/freeform_model.py`）；同樣大小 0.002 只要 33 s、22 萬面。
    - deflection 0.002 的三角化仍需約 3 GB，**不要同時跑兩個這種流程**。

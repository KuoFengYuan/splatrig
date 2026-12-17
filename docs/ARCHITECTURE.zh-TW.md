# SplatRig 系統架構

[English](ARCHITECTURE.md) | **繁體中文** · [首頁](../README.zh-TW.md) · [使用說明](USAGE.zh-TW.md)

SplatRig 分成**錄製、組裝工作階段、重建與訓練**四個階段。手邊的檔案決定可以從哪裡接續。
錄製資料保留原始感測器資訊。工作階段（session）加上重播所需的軌跡、座標轉換和時鐘。
資料集（dataset）進一步提供已定位的影像和訓練用的初始 3D 地圖。

## 從感測器到工作階段

```mermaid
flowchart TD
    A["匯入介面"] --> R
    L["Mid-360S · 點雲與 IMU"] --> R["錄製資料"]
    R --> G["離線 GLIM · IMU 軌跡"]
    R --> B["帶時間戳記的 LiDAR 回波"]
    G --> K
    R --> K
    C["MAX2 · 影片與遙測"] --> V["相機原始媒體"]
    V --> K["時鐘擬合與選幀"]
    K --> S["全景圖與 PINHOLE 視圖"]
    B --> T["工作階段 · 同一版本的位姿"]
    G --> T
    S --> T
    M["設備校正"] --> T
    L --> P["GLIM 即時預覽"]
    P -.-> UI["瀏覽器 · 移動與覆蓋提示"]
    C -.-> UI
    classDef file fill:#dcf5ea,stroke:#18745a,color:#0c483b
    class R,V,T file
```

- [`cli.py`](../src/splatrig/cli.py) 分派各項指令。`start` 透過
  [`startup.py`](../src/splatrig/startup.py) 在需要時啟動驅動，預設開啟即時 GLIM。
  `live` 可以連到已啟動的驅動，加上 `--slam` 才會啟用 GLIM。
- [`live.py`](../src/splatrig/live.py) 提供[瀏覽器控制台](../src/splatrig/assets/live.html)。
  `liveslam.py`、`scanguide.py` 和 `calcoach.py` 分別提供地圖、移動建議與校正提示。
  現場依即時地圖調整掃描方式，離線處理時會從錄製資料重新計算軌跡。
- [`processing.py`](../src/splatrig/processing.py) 一次執行一項控制台工作。
  `library.py` 管理掃描庫，`sources.py` 銜接其他錄製來源，
  `livox.py` 和 `datagrams.py` 還原帶時間戳記的點與 IMU 資料。
- [`pipeline.py`](../src/splatrig/pipeline.py) 統籌 `process-capture`。
  它以獨立程序執行 GLIM，透過 `glim.py` 匯入 `traj_imu.txt`，
  並從相機或 `--video` 取得 MAX2 原檔。`gpmf.py` 和 `gyrocal.py` 對齊兩組陀螺儀訊號，
  `keyframes.py` 依軌跡移動和曝光選幀，`max2.py` 和 `panorama.py` 負責解碼與視圖投影。
  詳見[硬體整合](HARDWARE.zh-TW.md)。

只有 LiDAR 時，只要已備妥帶時間戳記的二進位點檔、軌跡、工作階段描述、設備設定和時鐘，
就能直接進入下一階段。只有原始點檔與 IMU 時仍須先估計位姿。
[合成示範](USAGE.zh-TW.md#驗證示範資料)自帶位姿和影像，無需設備或 GLIM。

## 重建與訓練

```mermaid
flowchart TD
    S["工作階段"] -->|points.bin| B["build-surface"]
    B -->|可選 --optimize| M["獨立網格與報告"]
    S -->|有影像| R["重播與關聯位姿"]
    R --> P["本機預覽"]
    R --> D["匯出 COLMAP 資料集"]
    D --> F["選用 COLMAP 精修"]
    D --> I["已定位的影像與地圖"]
    F --> I
    I --> Z["選用相機 Z 深度"]
    I --> H["訓練資料切分"]
    Z --> H
    H --> T["LichtFeld Studio"]
    T --> E["已儲存的場景"]
    E --> Q["選用逐張影像評分"]
    I --> Q
    classDef file fill:#dcf5ea,stroke:#18745a,color:#0c483b
    class S,M,P,D,E,Q file
```

| 階段 | 實作與資料交接 |
| --- | --- |
| 重播 | [`session.py`](../src/splatrig/session.py) 檢查輸入並為回波與照片關聯位姿。`clock.py`、`geometry.py` 和 `pointlog.py` 處理時鐘、位姿與二進位點檔。`preview.py` 將地圖取樣後嵌入預覽頁。 |
| 匯出 | [`export.py`](../src/splatrig/export.py) 寫出初始 COLMAP 模型。處理掃描時，`colorize.py` 從全景圖取色，`selfmask.py` 估計設備遮擋，`personmask.py` 可加入人物遮罩。 |
| 相機精修 | [`refine.py`](../src/splatrig/refine.py) 可將 COLMAP 結果對齊 LiDAR 世界座標。產生深度前先檢查 `pose_source` 和已定位視圖。`alignment.py` 可獨立投影實測檢查點。 |
| 幾何 | [`depthmaps.py`](../src/splatrig/depthmaps.py) 投影點雲，或呼叫選用的 [`meshdepth.py`](../src/splatrig/meshdepth.py) CPU 程序。`visibility.py` 檢查光束，`surfaces.py` 重建與修補網格，`beamfit.py` 負責獨立網格的選用精修。 |
| 訓練 | [`train.py`](../src/splatrig/train.py) 為外部訓練程式準備輸入。`subsets.py` 把同一留出位置的所有視圖分在一起。[`evaluate.py`](../src/splatrig/evaluate.py) 渲染符合條件的照片並寫出 HTML、CSV 和 JSON 報告。 |

### 網格的兩種用途

- **獨立幾何模型** — `build-surface --optimize` 用帶時間戳記的光束檢查遮擋、
  擬合頂點和驗證補面，全程固定位姿。結果是 `surface.ply` 和 `surface-report.json`，
  流程在建面後結束。
- **深度監督** — `add-depth --mesh-depth`、`process-capture --mesh-depth` 和
  `train --depth-mode mesh` 會針對已定位的相機視圖重建。可使用配對的工作階段，
  若沒有則使用已匯出的地圖。指定的工作階段不匹配會驗證失敗。
  程序會篩選光線交點，寫出相機 Z 深度及可信度遮罩。`--depth-mode dataset`
  可重用既有深度圖。訓練預設關閉深度監督。

門檻、單位和共用地圖對評估的影響見[深度與留出視圖](DEPTH.zh-TW.md)。
建面無需為個別場景設定地板或牆面模型。

## 時間、位姿與軌跡修正

`T_A_B` 將 B 座標轉到 A。在參考時間 `t`，兩個感測器的座標轉換如下。

```text
T_world_lidar(t)  = T_world_rig(t) × T_rig_lidar
T_world_camera(t) = T_world_rig(t) × T_rig_camera
```

軌跡追蹤的座標系可以是 IMU。每個點使用自己的時間戳記，照片則由相機時鐘轉到參考時間。
時間採整數奈秒，先減去錨點再做浮點運算，並保留來源時間和時鐘狀態。
世界座標以公尺為單位、+Z 朝上，相機採 OpenCV 軸向，四元數順序為 wxyz。
詳見[資料格式](FORMAT.zh-TW.md)。

重播拒絕時間外插與跨度過大的位姿插值。修正軌跡時要建立新版本，
**同時重建地圖與照片位姿**，再重算相依的深度圖和訓練輸入。
`deskew.imu_intervals` 是可選用的 Python 函式，可在錨點間用 IMU 插值，
標準 CLI 不會自動執行。即使 GLIM 軌跡已定稿，相機時鐘與安裝外參仍可能待驗證。
`--allow-provisional` 允許輸出診斷結果，並保留暫定警示。

## 程序與儲存位置

離線核心無需匯入 ROS、CUDA 或 SLAM 套件。[ROS 啟動器](../tools/splatrig-ros)
載入設備設定。GLIM、媒體解碼、COLMAP 和訓練由外部程序執行。
可用 `SPLATRIG_MESH_PYTHON` 為網格程序指定獨立 Python 環境。

保留原始錄製資料。控制台預設在專案的 `runs/` 下為每次工作建立獨立目錄。
`process-capture` 成功後才會發佈結果目錄，失敗時保留 `.<name>-failed`。
訓練會先儲存場景，再執行選用的評分，因此可以單獨重跑評估。
另見[輸出位置](USAGE.zh-TW.md#找到輸出檔案)、[測試紀錄](LOCAL_TESTS.zh-TW.md)
與[待驗證項目](ROADMAP.zh-TW.md)。

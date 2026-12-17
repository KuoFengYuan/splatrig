# SplatRig 系統架構

[English](ARCHITECTURE.md) | **繁體中文** · [首頁](../README.zh-TW.md) · [使用說明](USAGE.zh-TW.md)

## 從感測器到工作階段

即時 GLIM 地圖供現場導引。`process-capture` 會離線重算軌跡，
將 MAX2 影片與軌跡對時，再沿途選幀。

```mermaid
---
config:
  flowchart: {curve: linear, padding: 8, nodeSpacing: 20}
---
flowchart TD
    lidar["Mid-360S"] -->|匯入點雲| points["points.bin"]
    lidar -->|離線 GLIM| poses["trajectory.jsonl"]
    camera["MAX2"] -->|選幀與投影| views["images/"]
    points --> session["session/"]
    poses --> session
    views --> session
    classDef default fill:none,stroke:#8c959f
```

`session/` 也保存設備外參、時鐘參數與影像時間戳記。

## 重建與訓練

[二進位 LiDAR 工作階段](USAGE.zh-TW.md#建立-lidar-網格)無需照片就能建面。
有照片時，預覽和匯出可分開執行。

```mermaid
---
config:
  flowchart: {curve: linear, padding: 8, nodeSpacing: 20}
---
flowchart TD
    session["session/"] -->|build-surface| mesh["surface.ply"]
    session -->|export| dataset["dataset/"]
    session -->|replay| preview["preview.html"]
    dataset -->|train| scene["splat.ply"]
    scene -->|evaluate| report["evaluation/"]
    classDef default fill:none,stroke:#8c959f
```

`train` 先儲存場景，再評分。要[重新評分](USAGE.zh-TW.md#訓練與評估)，請保留原資料集。

### 網格的兩種用途

- `build-surface --optimize` 固定位姿，用逐筆回波精修網格。
- [網格深度](DEPTH.zh-TW.md)從已定位的相機投射光線，產生深度圖和有效遮罩。訓練預設關閉深度監督。

## 時間、位姿與軌跡修正

`T_A_B` 將 B 座標轉到 A。軌跡追蹤的設備座標系可以是 IMU。

```text
T_world_lidar(t)  = T_world_rig(t) × T_rig_lidar
T_world_camera(t) = T_world_rig(t) × T_rig_camera
```

時間用整數奈秒，先減錨點再做浮點運算。不允許時間外插，位姿間隔過大時也不插值。
修正軌跡後，用**同一版本**重建地圖與照片位姿，再重算深度。
詳見[座標與校正](FORMAT.zh-TW.md#座標與校正)。

## 程序與儲存位置

離線核心無需 ROS 或 CUDA。GLIM、COLMAP 和 LichtFeld Studio 由外部程序執行。
每次工作使用[獨立輸出目錄](USAGE.zh-TW.md#找到輸出檔案)。

<details>
<summary>按功能查原始碼</summary>

| 功能 | 模組 |
| --- | --- |
| 控制台與工作排程 | [startup.py](../src/splatrig/startup.py), [live.py](../src/splatrig/live.py), [processing.py](../src/splatrig/processing.py) |
| 錄製與匯入 | [sources.py](../src/splatrig/sources.py), [pipeline.py](../src/splatrig/pipeline.py), [glim.py](../src/splatrig/glim.py) |
| 對時與視圖 | [gyrocal.py](../src/splatrig/gyrocal.py), [keyframes.py](../src/splatrig/keyframes.py), [panorama.py](../src/splatrig/panorama.py) |
| 重播與匯出 | [session.py](../src/splatrig/session.py), [export.py](../src/splatrig/export.py), [refine.py](../src/splatrig/refine.py) |
| 幾何處理 | [depthmaps.py](../src/splatrig/depthmaps.py), [meshdepth.py](../src/splatrig/meshdepth.py), [beamfit.py](../src/splatrig/beamfit.py) |
| 訓練與評分 | [subsets.py](../src/splatrig/subsets.py), [train.py](../src/splatrig/train.py), [evaluate.py](../src/splatrig/evaluate.py) |

</details>

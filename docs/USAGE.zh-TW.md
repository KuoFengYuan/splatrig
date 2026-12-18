# SplatRig 使用說明

[English](USAGE.md) | **繁體中文** · [首頁](../README.zh-TW.md) · [系統架構](ARCHITECTURE.zh-TW.md)

[示範](#驗證示範資料) · [建面](#建立-lidar-網格) · [錄製](#錄製與處理掃描) · [深度](#為資料集加入深度) · [訓練](#訓練與評估) · [輸出](#找到輸出檔案) · [排錯](#排除問題)

## 準備執行環境

在專案根目錄用 Bash 和 Python 3.10 以上版本執行。已有 `.venv` 時跳過第一行。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
```

把 `scan` 和 `rotation` 換成自己的錄製名稱。**每次執行請用新的輸出路徑。**

## 驗證示範資料

跑完[快速開始](../README.zh-TW.md#快速開始)，在 `runs/quickstart/dataset/report.json`
確認影像共 8 張且 `synthetic: true`。

<details>
<summary>驗證已知檢查點或產生網格深度</summary>

```sh
printf 'image,x_m,y_m,z_m,u_px,v_px\n00000001.png,0,0,1.52,80,60\n' > runs/quickstart/landmarks.csv
splatrig check-alignment runs/quickstart/dataset runs/quickstart/landmarks.csv \
  --output runs/quickstart/check
```

合成檢查點在 `check/alignment.json` 的 RMSE 應小於 0.001 像素。
實際掃描請用[獨立量測的檢查點](DEPTH.zh-TW.md#量測投影誤差)。

```sh
python -m pip install -e '.[mesh]'
splatrig add-depth runs/quickstart/dataset --mesh-depth \
  --output runs/quickstart/mesh-depth
```

示範使用 `points.jsonl`，這裡從匯出的點雲產生 `mesh-depth/surface.ply` 和 `depths/`。

</details>

## 建立 LiDAR 網格

[二進位工作階段](FORMAT.zh-TW.md#掃描檔案)需有 `points.bin`、`trajectory.jsonl`、
`capture-meta.json`、`rig.json` 和 `clock.json`。軌跡須涵蓋所有回波時間。
照片可有可無，只用來為網格上色。

```sh
python -m pip install -e '.[mesh]'
splatrig build-surface runs/scan/session --voxel 0.03 --optimize \
  --output runs/scan/surface
```

用 `surface.ply` 看網格，`points.ply` 看取樣點。在 `surface-report.json` 核對
`provisional` 和 `optimization`。要[比較精修前後](DEPTH.zh-TW.md#精修獨立網格)，
移除 `--optimize` 並換一個輸出目錄。

工作階段有照片時，網格會帶頂點顏色。`process-capture` 產生的工作階段會使用旁邊的
`dataset/`。可用 `--dataset` 指定另一個資料集，或用 `--no-colors` 輸出不上色的網格。

- 每個頂點取所有看得到它的照片的加權平均，距離近、正對的照片權重最高。
- 遮罩像素、被擋住的頂點和表面的背面不會取色。
- 沒有照片看到的頂點是中灰色，報告的 `colors` 會列出數量。
- 位姿版本不同的資料集會被拒絕。

<details>
<summary>用合成房間試跑獨立建面</summary>

完成[快速開始](../README.zh-TW.md#快速開始)後，將逐筆回波另存成不含相機的工作階段。

```sh
python -m pip install -e '.[mesh]'
python - <<'PY'
from pathlib import Path
from shutil import copyfile
from splatrig.export import new_output
from splatrig.pointlog import PointLogWriter
from splatrig.session import read_json, read_jsonl, write_json

src = Path("runs/quickstart/session")
with new_output(Path("runs/quickstart/beams"), src) as dst:
    for name in ("capture-meta.json", "clock.json", "trajectory.jsonl"):
        copyfile(src / name, dst / name)
    rig = read_json(src / "rig.json")
    write_json(dst / "rig.json", {**rig, "cameras": []})
    with PointLogWriter(dst / "points.bin", {"frame": "lidar", "units": "meters"}) as log:
        for row in read_jsonl(src / "points.jsonl"):
            log.write(row["timestamp_ns"], *row["xyz"])
PY
splatrig build-surface runs/quickstart/beams --voxel 0.03 --optimize \
  --output runs/quickstart/surface
```

在 `runs/quickstart/surface/surface-report.json` 確認 `raw_points: 17280` 和
`optimization.fixed_poses: true`。合成資料較稀疏，網格會有缺口。

</details>

## 錄製與處理掃描

### 使用即時控制台

完成[設備安裝](HARDWARE.zh-TW.md#設備安裝)後，用乙太網路連接 Mid-360S，USB 連接 MAX2。

```sh
tools/splatrig-ros doctor
tools/splatrig-ros start
```

1. 開啟[控制台](http://127.0.0.1:8090/)，靜止到地圖出現，檢查 **Devices**。
2. 首次使用或更動支架後，選 **Calibrate the rig → Start calibration**，[依提示校正](HARDWARE.zh-TW.md#介面引導式校正)。
3. 按錄製鍵，緩步繞一圈，用 **Coverage** 檢查覆蓋範圍。起點和終點各靜止三秒。
4. 在 **Scans** 選 **Make 3DGS dataset**。保持相機連線供下載。
5. 用 **Preview dataset** 檢查點雲與影像是否對齊。工作完成後按 Ctrl+C 關閉啟動器。

[其他錄製來源](HARDWARE.zh-TW.md#其他錄製程式的掃描)可從 **Scans** 匯入。製作影像資料集仍須配對的影片。

### 處理既有錄製

校正和場景要分開錄製。支架沒變動時，可沿用校正檔。

```sh
tools/splatrig-ros calibrate-gyro "$HOME/captures/rotation" \
  --output runs/calibration
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json --output runs/scan
```

<details>
<summary>指定本機影片或手動輸入安裝位置</summary>

錄製目錄仍需提供 LiDAR 資料和相機起錄時間。

```sh
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json \
  --video "$HOME/videos/scan.360" --gopro none --output runs/scan-local
```

校正檔缺少相機中心時，用 `--camera-offset X Y Z` 輸入 LiDAR 座標下的公尺數。
手動指定旋轉時，把 `--calibration` 和路徑換成 `--camera-ypr YAW PITCH ROLL`（度），
並提供位移量。詳見[安裝軸向](HARDWARE.zh-TW.md#處理錄製資料)。

</details>

在 `process.json` 查看時鐘擬合與位姿來源。MAX2 結果維持 `provisional`。
僅在診斷時為 `validate`、`replay` 或 `export` 加上 `--allow-provisional`。

## 為資料集加入深度

先完成位姿微調，使用尚無 `depths/` 的資料集。第一行投影點雲，第二行從相機向網格投射光線，需安裝 `.[mesh]`。

```sh
splatrig add-depth runs/scan/dataset --output runs/scan/projected
splatrig add-depth runs/scan/dataset --mesh-depth --output runs/scan/with-depth
```

深度圖儲存相機 Z 深度，單位為公釐，0 表示無效。資料集搬移後請見[配對工作階段](DEPTH.zh-TW.md#以逐筆計時的回波重建)。

## 訓練與評估

在目前的 shell 設定 [LichtFeld Studio](HARDWARE.zh-TW.md#選用工具) 或指定 `--trainer`。
控制台操作順序為 **Scans → Training settings → Train 3DGS scene → Quality report**。

下例每五個拍攝位置留出一個位置的全部視角。資料集需有至少五個不同的正整數 `capture_id`，
**Origin** 維持 **as scanned**。

```sh
splatrig train runs/scan/dataset --holdout-every 5 --output runs/scan/splat
```

開啟 `runs/scan/splat/evaluation/index.html`。未留出位置時，以訓練照片評分。
深度預設關閉，可[比較不同深度模式](DEPTH.zh-TW.md#比較兩次訓練)。

<details>
<summary>訓練設定與重新評分</summary>

- 預設訓練 15,000 步，上限 500 萬個高斯點，啟動前需有 5 GB 可用空間。
- `--depth-mode dataset` 使用已有深度圖，`--depth-mode mesh` 為本次訓練產生網格深度圖。
- `--score-every 0` 跳過評分。保留場景和資料集，之後可單獨評分。

```sh
splatrig evaluate runs/scan/splat --dataset runs/scan/dataset
```

要在成功後取代已有報告，請加上 `--replace`。

</details>

## 為網格貼圖

預設輸出是頂點顏色，不需要額外工具。貼圖是選用步驟，用在需要比頂點更細的顏色時。
需要 `.[mesh]` 以及 [mvs-texturing](HARDWARE.zh-TW.md#選用工具) 的 `texrecon`。請先完成位姿精修。

```sh
splatrig texture-mesh runs/scan/dataset --surface runs/scan/mesh \
  --output runs/scan/textured
```

`texrecon` 為每個面挑一張照片，並修勻接縫兩側的顏色。它會寫出許多張貼圖頁，
SplatRig 再把它們排進同一張圖，所以資料夾裡是 `mesh.obj`、`mesh.mtl` 和一張 `mesh.jpg`。

- 照片中被遮罩的像素不會用來貼圖。
- 貼圖頁合起來超過 `--max-texture`（預設 16384）像素時會一起縮小，
  `texture.json` 的 `page_scale` 記錄縮放比例。
- 沒有照片拍到的面仍留在網格裡，但沒有顏色。
- `--keep-pages` 會把原本的貼圖頁和對應的 OBJ 保留在 `pages/`。

顏色和資料集的位姿、時間一樣屬於暫定結果。網格本身有錯的地方（例如玻璃），
照片會貼到錯的表面上。

## 找到輸出檔案

控制台預設將原始錄製存到 `~/captures/`，結果放在專案的 `runs/`。
可用 `--captures` 和 `--output-root` 更改。CLI 工作依 `--output` 指定的路徑輸出。

```text
runs/
├── console.json
├── calibration-rotation/calibration.json
└── scan/
    ├── process.json
    ├── session/
    ├── dataset/          images/  sparse/0/  points.ply  report.json
    └── splat/            splat.ply  train.json  train.log  evaluation/
```

重跑時控制台會另取 `splat-2` 等新名稱。刪除掃描會把錄製和結果移入 **Recently Deleted**
保留 30 天。另見[輸出報告](FORMAT.zh-TW.md#輸出報告)。

## 排除問題

| 狀況 | 處理方式 |
| --- | --- |
| PTP 未同步 | 執行 `tools/splatrig-ros doctor`，核對 LiDAR 網卡，確認只有一個 `ptp4l` 程序 |
| 追蹤中斷 | 先靜止，再緩慢回到已建圖區域 |
| 缺少影片 | 檢查 MAX2 原檔或用 `--video` 指定副本 |
| 位姿空檔或版本不符 | 檢查時間範圍，同步重建地圖和照片位姿 |
| 找不到建面套件 | 在建面環境安裝 `.[mesh]`，檢查 `SPLATRIG_MESH_PYTHON` |
| 體素超出預算 | 先核對單位。建面時加大 `--voxel`，重播時加大 `--voxel-size` |
| 沒有分數 | 檢查訓練器、`--score-every` 和 `train.log` |

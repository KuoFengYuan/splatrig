# SplatRig 使用說明

[English](USAGE.md) | **繁體中文** · [首頁](../README.zh-TW.md) · [系統架構](ARCHITECTURE.zh-TW.md)

依照**手邊的輸入資料**選擇起點，已有檔案的步驟可以跳過。

| 輸入 | 操作 | 先看哪個檔案 |
| --- | --- | --- |
| 沒有錄製資料 | [驗證示範資料](#驗證示範資料) | `replay/preview.html` |
| 帶時間資訊的 LiDAR 工作階段，可無照片 | [建立 LiDAR 網格](#建立-lidar-網格) | `surface/surface-report.json` |
| 實體設備或原始錄製資料夾 | [錄製與處理掃描](#錄製與處理掃描) | `process.json` |
| 已匯出的 SplatRig 資料集 | [加入深度](#為資料集加入深度)或[訓練](#訓練與評估) | 網格深度看 `depth-report.json`，訓練看 `train.json` |
| 已訓練場景和原資料集 | [評估](#訓練與評估) | `evaluation/index.html` |

## 準備執行環境

在專案根目錄開啟 Bash，使用 Python 3.10 以上版本。已建好 `.venv` 時可跳過第一行。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
splatrig --help
```

離線核心不需 ROS 或 CUDA。網格指令會用到選裝的 CPU 套件。
實機請先完成[設備安裝](HARDWARE.zh-TW.md#設備安裝)，再使用 `tools/splatrig-ros`。
這支腳本會載入 ROS 環境、Livox 工作區及 `~/.config/splatrig/env` 的本機設定。
直接執行 `splatrig` 時則使用目前的 shell，請先匯出需要的環境變數，或改用啟動腳本。

每次執行請選用**新的輸出目錄**。範例中的 `scan` 和 `rotation` 代表兩次不同錄製，
請換成自己的名稱。各節可獨立操作，若已經產生相同輸出就不必重跑。

## 驗證示範資料

```sh
splatrig demo --output runs/quickstart/session
splatrig validate runs/quickstart/session
splatrig replay runs/quickstart/session --output runs/quickstart/replay
splatrig export runs/quickstart/session --output runs/quickstart/dataset
```

用瀏覽器開啟 `runs/quickstart/replay/preview.html`，試著旋轉、縮放和切換相機顯示。
`runs/quickstart/dataset/report.json` 應有 `synthetic: true` 和八張影像。
`dataset/sparse/0/` 同時提供 COLMAP 文字與二進位模型。

示範資料的第一台相機朝向房間中心。可用這個已知點核對投影座標。

```sh
printf 'image,x_m,y_m,z_m,u_px,v_px\n00000001.png,0,0,1.52,80,60\n' > runs/quickstart/landmarks.csv
splatrig check-alignment runs/quickstart/dataset runs/quickstart/landmarks.csv \
  --output runs/quickstart/check
```

`runs/quickstart/check/alignment.json` 中的 RMSE 應小於 0.001 像素。
這是合成資料的數學檢查。實際掃描請使用[獨立量測的檢查點](DEPTH.zh-TW.md#量測投影誤差)。

沒有設備也可以用已匯出的點雲試跑 CPU 建面。

```sh
python -m pip install -e '.[mesh]'
splatrig add-depth runs/quickstart/dataset --mesh-depth \
  --output runs/quickstart/mesh-depth
```

在 `mesh-depth/` 查看 `surface.ply`、`depths/`、`depth-confidence/` 和 `depth-report.json`。
示範資料使用 `points.jsonl`，這個範例以匯出的點雲和相機中心建面。
下一節的獨立建面指令需要二進位回波。

## 建立 LiDAR 網格

已處理的掃描請選 `runs/scan/session/`。只有 LiDAR 時，同一個目錄中需有下列五個檔案。

| 檔案 | 執行前確認 |
| --- | --- |
| `capture-meta.json` | 格式第 1 版、+Z 向上、公尺、LiDAR 點座標系與位姿版本 |
| `trajectory.jsonl` | 設備位姿時間遞增，涵蓋回波時間，版本一致 |
| `rig.json` | 設備校正狀態與 `T_rig_lidar` |
| `clock.json` | 時鐘錨點、速率與狀態 |
| `points.bin` | 每筆回波的時間及 LiDAR 座標系下的 XYZ |

若[匯入錄製資料](FORMAT.zh-TW.md#lidar-錄製資料)後只有點雲和 IMU，仍需取得軌跡並組成工作階段。
保留原始錄製，組裝時檢查時間涵蓋範圍與插值空檔。獨立建面不需要 MAX2 影片或相機項目。

```sh
python -m pip install -e '.[mesh]'
splatrig build-surface runs/scan/session --voxel 0.03 --optimize \
  --output runs/scan/surface
```

- 在 `surface.ply` 檢視三角面，在 `points.ply` 查看保留的取樣點。兩者沿用原本的世界座標。
- 在 `surface-report.json` 核對 `provisional`、`pose_revision`、`visibility`、
  `filled_holes` 和 `rejected_patches`。有加 `--optimize` 時，再查看
  `optimization` 下的 `removed_faces`、`moved_vertices` 和 `max_shift_m`。
- 要建立比較基準，可移除 `--optimize` 並換一個輸出目錄。精修會檢查遮擋、
  調整有量測支持的頂點，再以穿過缺口的光線驗證小型補面。位姿保持固定，
  部分開口會保留。細節見[精修獨立網格](DEPTH.zh-TW.md#精修獨立網格)。

<details>
<summary>手邊沒有錄製資料時，用合成房間測試獨立網格精修</summary>

完成[示範資料](#驗證示範資料)後，建立一份不含相機的獨立副本，保留合成時鐘、位姿與逐點時間。
這個範例使用專案的 Python API 和示範資料中已知的軌跡。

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

在 `runs/quickstart/surface/surface-report.json` 確認 `synthetic: true`、
`raw_points: 17280` 和 `optimization.fixed_poses: true`。這組稀疏的合成資料用來測試
檔案與幾何處理流程，網格會有缺口。

</details>

## 錄製與處理掃描

### 使用即時控制台

1. 將 Mid-360S 和 MAX2 固定在同一個支架。接上 LiDAR 電源與乙太網路，再以 USB
   連接相機並開機。從應用程式選單啟動，或執行下列指令。

   ```sh
   tools/splatrig-ros doctor
   tools/splatrig-ros start
   ```

2. 開啟[本機控制台](http://127.0.0.1:8090/)，保持靜止直到地圖出現，確認 **Devices** 的狀態。
   `start` 會在需要時啟動驅動，預設執行 GLIM。想自行開啟網頁可加 `--no-browser`。
3. 首次使用或改動支架後，選 **Calibrate the rig** → **Start calibration**。
   按提示依序靜止、左右轉、上下傾、左右滾，再靜止。控制台會自動停止並執行校正。
   [Good calibration](HARDWARE.zh-TW.md#介面引導式校正) 代表轉動和偏移量檢查通過，
   產出的資料集仍採用暫定時鐘。
4. 按圓形錄製鍵，先靜止三秒，將設備舉在身前，緩步前進、平順轉彎。
   用 **Coverage** 找出需要從其他角度回訪的區域。回到起點後靜止三秒，再停止錄製。
5. 開啟 **Scans**，選擇該筆錄製，按 **Make 3DGS dataset**。
   保持相機連線並留著原始錄影供下載。按 **Preview dataset** 可選取照片查看點雲投影，
   建議多看幾個接縫、桌面和近物視角。
6. 工作結束後，在啟動終端機按 Ctrl+C 關閉控制台和由它啟動的服務。

實際選幀在處理階段進行。預設相對上次選中的位姿移動達 0.15 m 或旋轉達 10° 時，
會在 0.5 秒的範圍內尋找候選幀。轉速上限為 60°/s，預測模糊上限為 0.75 像素。
沒有曝光時間時，轉速上限降為 30°/s。即時提示只預估覆蓋情況，
實際選幀和處理結果請看 `process.json`。

若已設定[其他錄製來源](HARDWARE.zh-TW.md#其他錄製程式的掃描)，可用 **Scans** 的匯入功能
複製選定或新增的錄製。部分來源會提供自己的校正資料。若備份只有 LiDAR、遙測和中繼資料，
要做影像資料集仍需保留配對的相機原檔。

### 處理既有錄製

使用控制台錄製的資料時，以轉動序列做校正，另一次掃描建立場景。
支架未改變時可沿用有效的校正檔。

```sh
tools/splatrig-ros calibrate-gyro "$HOME/captures/rotation" \
  --output runs/calibration
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json --output runs/scan
```

若校正檔缺少相機中心，請以 `--camera-offset X Y Z` 提供在 LiDAR 座標系中量到的公尺數。
要手動指定旋轉，可搭配 `--camera-ypr YAW PITCH ROLL` 輸入角度，並移除 `--calibration`。
相機影片已在本機時可改用下列指令，錄製資料夾仍需提供 LiDAR 資料和相機起錄時間。

```sh
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json \
  --video "$HOME/videos/scan.360" --gopro none --output runs/scan-local
```

在 `process.json` 查看時鐘擬合、位姿來源、各階段與耗時。工作階段的支架、時鐘或軌跡
尚未確定時，執行診斷用的 `validate`、`replay` 或 `export` 要加 `--allow-provisional`，
輸出會保留暫定標記。

## 為資料集加入深度

從尚未含 `depths/` 的匯出資料集開始。如要執行 `refine-poses`，請先完成位姿精修。
以下兩行各自建立一份獨立輸出。

```sh
splatrig add-depth runs/scan/dataset --output runs/scan/projected
splatrig add-depth runs/scan/dataset --mesh-depth --output runs/scan/with-depth
```

第一行投影體素點，第二行用 `mesh` 套件從各個已註冊的相機投射光線。
標準處理目錄會自動找到相鄰的工作階段。資料集搬移後，可在 `--mesh-depth`
指令加上 `--session runs/scan/session` 指定相符的工作階段。沒有工作階段時會使用匯出的點雲。
兩者都儲存以**毫米為單位的相機 Z 深度**，0 為無效像素。單獨的 `surface.ply` 無法提供相機深度圖。

## 訓練與評估

在目前的 shell 設定 [LichtFeld Studio](HARDWARE.zh-TW.md#選用工具)，或傳入 `--trainer`。
在 **Scans** 確認 **Training settings**，再按 **Train 3DGS scene**。
用 **Open the scene** 檢視場景，**Quality report** 查看評分。**Train again** 會新增場景。
同一筆掃描的資料集還在製作時就能將訓練排入佇列。控制台會記住上次設定，
每次比較前請先確認留出位置和深度欄位。
預設上限為 500 萬個高斯點，啟動訓練前會檢查是否有 5 GB 可用空間。
深度圖與訓練副本需要另外預留空間。

要用同一條件比較，先安裝 `mesh` 套件，並選用至少有五個不同正整數 `capture_id` 的資料集。
**Origin** 維持 **as scanned**。比較同一批照片，並確認是否有漏評。

```sh
splatrig train runs/scan/dataset --holdout-every 5 --output runs/scan/control
splatrig train runs/scan/dataset --holdout-every 5 --depth-mode mesh \
  --output runs/scan/mesh-trial
```

| 選項 | 預設值 | 用途 |
| --- | --- | --- |
| `--iterations` / `--max-cap` | 15,000 / 5,000,000 | 訓練步數和高斯點數上限 |
| `--depth-mode` | `off` | `dataset` 使用已有深度圖，`mesh` 為這次訓練建立深度圖 |
| `--depth-weight` | 0.05 | 啟用深度時的公制深度損失權重 |
| `--holdout-every` | 0 | 設為 5 會依編號排序，留出第 5、10 個位置，依此類推，含該位置的所有視角 |
| `--score-every` | 1 | 預設要求評估所有符合條件的照片，設為 0 可跳過自動評分 |
| `--export` | `ply` | 也支援 `sog` 和 `spz` |

在各場景資料夾查看 `evaluation/index.html` 和 `evaluation/photos.csv`。
PSNR、SSIM 越高且 LPIPS 越低，代表渲染越接近原圖。未留出位置時量到的是對訓練照片的吻合程度。
即使有留出位置，共用的初始地圖與位姿估計仍可能用到整段錄製。詳見[深度與留出視角](DEPTH.zh-TW.md)。

評分在場景儲存後執行。若失敗或先前已跳過，可執行
`splatrig evaluate runs/scan/control --dataset runs/scan/dataset`。
若要重新評分，並在成功後取代已有報告，執行下列指令。

```sh
splatrig evaluate runs/scan/control --dataset runs/scan/dataset --replace
```

## 找到輸出檔案

控制台預設將原始錄製放在 `~/captures/`，設定和處理結果放在專案的 `runs/`。
可為 `start` 或 `live` 指定 `--captures` 和 `--output-root`。
若在專案目錄外單獨安裝 wheel 且沒有設定 `SPLATRIG_REPO`，預設使用工作目錄下的 `runs/`。
有 `--output` 的 CLI 指令會使用你指定的路徑。

```text
runs/
├── console.json
├── calibration-rotation/calibration.json
└── scan/
    ├── process.json
    ├── session/
    ├── dataset/
    │   ├── images/
    │   ├── sparse/0/
    │   ├── image-poses.jsonl
    │   ├── points.ply
    │   └── report.json
    └── splat/
        ├── splat.ply
        ├── train.json
        ├── train.log
        └── evaluation/
            ├── index.html
            ├── evaluation.json
            └── photos.csv
```

上例是控制台完成訓練和評分後的主要檔案。遮罩、深度圖、中間目錄和場景格式依工作而異。
重跑時控制台會用 `scan-2` 或 `splat-2` 等新名稱。刪除資料集和刪除訓練場景是分開的操作。
要再次評分，請保留資料集。刪除整筆掃描會把原始錄製與結果移入 **Recently Deleted**
保留 30 天。使用中的校正錄製受到保護。永久刪除需輸入 `DELETE`。

## 排除問題

| 狀況 | 檢查方式 |
| --- | --- |
| No PTP time sync | 執行 `tools/splatrig-ros doctor`，核對 LiDAR 網卡，確認只有一個 `ptp4l` 程序 |
| 追蹤中斷或轉向過快 | 先靜止，緩慢再出發，回到已建圖區域。轉 90° 可先試著用至少三秒 |
| 缺少 MAX2 影片 | 檢查相機錄影狀態與配對的原檔。已有本機副本時使用 `--video` |
| 位姿空檔或版本不符 | 對照來源檢查軌跡時間範圍與版本。軌跡修正後一起重建工作階段與資料集 |
| 找不到建面套件 | 在執行建面的環境安裝 `.[mesh]`。透過 ROS 腳本啟動時檢查 `SPLATRIG_MESH_PYTHON` |
| 體素數超出預算 | 確認單位和場景範圍。建面時加大 `--voxel`，重播時加大 `--voxel-size` |
| 沒有訓練按鈕或評分 | 檢查訓練器路徑、資料集和 `--score-every`。查看 `train.log` 和失敗工作的目錄 |

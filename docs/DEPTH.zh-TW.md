# LiDAR 深度與留出視角

[English](DEPTH.md) | **繁體中文**

深度監督與留出位置預設關閉。[獨立網格](ARCHITECTURE.zh-TW.md#網格的兩種用途)不會產生訓練用深度圖。

## 比較兩次訓練

使用同一份資料集，至少要有五個不同的正整數 `capture_id`。
先設定 [LichtFeld Studio 和建面環境](HARDWARE.zh-TW.md#選用工具)。

```sh
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --output runs/control
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --depth-mode mesh --output runs/mesh
```

比對兩份 `evaluation/photos.csv` 中相同的照片，檢查漏評、邊緣和反光。
PSNR、SSIM 越高且 LPIPS 越低，表示渲染越接近原圖。

依編號排序後，留出第 5、10 等位置的全部視角。這些視角不參與訓練，
初始地圖、點雲顏色和位姿仍可能用到整段掃描。

<details>
<summary>控制台設定與留出間隔</summary>

- 在 **Training settings** 將 **Origin** 保持 **as scanned**，每五個位置留出一個，評估所有符合條件的照片。
- 第一次把 **LiDAR depth** 設為 **off**，第二次選 **build mesh** 再按 **Train again**。
- `--holdout-every` 可設 0 或 2–1000，不能超過位置數。
- `--keep-project` 可保留篩選後的 `input/`。請保留原資料集以便[重新評分](USAGE.zh-TW.md#訓練與評估)。

</details>

## 只產生一次深度圖

先完成位姿微調，再用 `--depth-mode dataset` 重用深度圖。
`add-depth` 預設投影點雲，加上 `--mesh-depth` 可改用網格光線投射。

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --output runs/with-depth
tools/splatrig-ros train runs/with-depth --depth-mode dataset --holdout-every 5 --output runs/reuse
```

`process-capture --mesh-depth` 會在位姿微調後產生深度圖。
`refine-poses` 會在新副本中用更新的相機位姿重算已有深度。

## 以逐筆計時的回波重建

保留相鄰的 `dataset/`、`session/` 和 `process.json` 即可自動配對。
資料集搬移後可指定 `--session`，配對錯誤會停止。沒有工作階段時改用匯出地圖和相機中心，
報告顯示 `visibility: null`。

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --session runs/scan/session --output runs/verified
.venv/bin/splatrig build-surface runs/scan/session --voxel 0.03 --output runs/surface
```

[獨立 LiDAR 建面](USAGE.zh-TW.md#建立-lidar-網格)無需照片。網格索引最高可占 2 GB，
超過 5 億格時請加大 `--voxel`。

<details>
<summary>可見性、取樣與補洞規則</summary>

Poisson 八元樹深度預設依地圖取 5–11，細部樣本可達 12。
`--poisson-depth` 可指定 5–12。層數越多越耗記憶體。

1. 按每筆回波的時間套用內插後的設備位姿和 LiDAR 外參。以半秒為一個時段，
   分別統計每格收到回波與遭雷射穿過的時段數。格寬為 1.5 個體素，最小 4 公分。
   每束雷射在實測終點前保留至少 10 公分或 2.5 格，取兩者較大值。同一時段內回波優先。
2. 穿過時段至少三次且超過回波時段數的 70%，或只有一次回波時段卻有至少兩次穿過時段，
   就排除該格。這有助於減少短暫遮擋。不同時段可能處在相同視角，
   擦邊表面、移動物和反射仍需檢查。
3. 移除孤立樣本。測距雜訊會讓平滑表面散成好幾層格子。對四個體素範圍內的格子，
   依回波數加權擬合平面，再擬合二次曲面。曲面彎曲小於六分之一個體素、
   殘差標準差低於四分之三個體素時，把 2.5 倍標準差以內的格子移到曲面上並合併成一層，
   移動距離不超過一個體素。超出這個範圍的格子，離曲面兩個體素以內時回波數不到鄰近
   典型值的一半就剔除，更遠的則以五分之一為界。牆邊或物體旁的鄰域本身不平滑，
   那裡的格子若落在旁邊表面三個格子的平面 1.5 倍標準差以內，且不超過半個體素，
   就併入該表面。細物以及離面但有足夠回波的格子維持原位。低於這些界線的起伏會被壓平。
   報告以 `sheet_cells`、`sheet_samples` 和 `sheet_outlier_cells` 記錄數量。
4. 其餘反覆觀測到且至少有三筆回波的非平面區域，會用原始回波按一半體素尺寸重新取樣。
   法向量朝向觀測到該處的雷射原點。移除離保留樣本超過兩個體素的 Poisson 頂點，
   只有地圖時則用三個體素。
5. 只修補周長不超過十個體素、半徑不超過兩個體素且接近平面的簡單內環。
   排除折疊或中心缺乏量測支持的區域。大缺口保留，新增面不提供訓練深度。

</details>

### 精修獨立網格

```sh
.venv/bin/splatrig build-surface runs/scan/session --optimize --output runs/refined
```

精修固定位姿、外參和時鐘，並將光束保留在記憶體。比較 `surface-report.json` 的
`optimization`、`rejected_patches` 和 `filled_holes`，再目視檢查開口與反射。

<details>
<summary>刪面、頂點位移與補面條件</summary>

- 邊界三角面若有至少三束光線提早超過 1.5 個體素撞到，時間跨度至少 200 毫秒，
  且第二個交點都在量測距離的一個體素內，才考慮移除。只要有第一個交點在量測距離的
  一個體素內，就會保留該面。
- 利用點到平面的穩健擬合，沿法線移動頂點，最多移動五分之一個體素。進行五輪平滑，
  只在法線相近的鄰點間平均位移。固定邊界，遇到三角面旋轉過大或塌縮時會縮小位移。
- 擬合後，補面需要至少三筆距離差在三分之二個體素內的回波，時間跨度至少 200 毫秒。
  只要有一束光線提前超過一個體素穿過補面，就放棄該補面。同一束光線可檢查多處補面。

</details>

### 相機深度可信度

深度圖位於資料集內。訓練時才建面則在 `splat/geometry/`。
`--depth-weight` 預設為 0.05，覆蓋率計入留出視角。

| 檔案 | 內容 |
| --- | --- |
| `surface.ply` | LiDAR 世界座標下的重建曲面 |
| `depths/<影像檔名>` | 篩選後的 16 位元相機 Z 深度，單位公釐，0 代表無效 |
| `depth-confidence/<影像檔名>` | 二值有效性遮罩，採用的深度為 255，其他為 0 |
| `depth-report.json` | 位姿版本、門檻、三角形數、每個視角的命中率與有效比例，以及無深度的視角 |

訓練只轉換訓練照片對應的深度圖，存成以公尺為單位的 float32 TIFF，放在 `input/depths/`。
每像素需 4 位元組，0 仍表示無效。格式見 `train.json` 的 `training_depth`，舊場景需重新訓練才能套用。

<details>
<summary>光線交點與有效門檻</summary>

深度圖只檢查第一個交點，整個三角形都要在可信樣本的兩個體素範圍內。
有多個時段時，可信格至少要有兩個回波時段，穿過時段數不得高於回波時段數的三分之一。
入射角餘弦絕對值至少 0.15，相機 Z 大於 0.3 且不超過 40 公尺。
相鄰深度差超過兩個體素或較近深度 2% 兩者中的較大值時，兩側像素都排除。
原有的人物和設備遮罩也會套用。

</details>

## 量測投影誤差

選擇獨立量測的幾何特徵點，在匯出資料集的原尺寸 PINHOLE 照片上標記對應位置。
這批檢查點應排除在校正資料之外。CSV 欄位為 `image,x_m,y_m,z_m,u_px,v_px`。
影像填檔名，例如 `00000001.png`。XYZ 採匯出世界座標，單位公尺。像素從左上往右、往下增加，
第一個像素中心為 (0.5, 0.5)。

```sh
.venv/bin/splatrig check-alignment runs/scan/dataset landmarks.csv --output runs/alignment
```

`residuals.csv` 列出每筆投影座標減觀測座標的差值與像素歐氏距離。`alignment.json` 依整體和
各相機列出平均值、中位數、最大值、均方根誤差與帶正負號的偏差。請在相同解析度比較。
指令不會修改校正值。實機精度仍需以實際設備和獨立量測驗證。

## 重播前的 IMU 插值

`process-capture` 會在 SLAM 位姿之間，依 LiDAR 的 IMU 取樣時間加入位姿，讓點和照片
在每 0.1 秒內跟著手的實際動作，而不是走直線。SLAM 位姿本身不變。工作目錄的軌跡把
它們保留在 `anchors.jsonl`，`trajectory.jsonl` 則存放較密的位姿，版本不變。
`process.json` 的 `steps.imu_poses` 列出位姿數量，以及它們和直線插值的差距。

這一步需要 mesh 選用套件裡的 numpy 和 scipy。若沒有安裝，或 IMU 資料未涵蓋軌跡、
間隔超過 20 ms、加入的位姿偏離直線路徑超過 5 公分或 5°，就照舊使用 SLAM 位姿，
原因寫在 `steps.imu_poses.reason`。`--no-imu-poses` 可關閉這一步。

<details>
<summary>Python API、單位與軌跡條件</summary>

若軌跡追蹤的是 IMU 座標系，可用 `splatrig.deskew.imu_intervals` 在原始位姿之間，
依 IMU 時間戳加入位姿。這個函式需要 mesh 選用套件。兩組資料必須共用參考時鐘，
陀螺儀單位為 rad/s，比力單位須按記錄指定為 `g` 或 `m/s^2`。若 IMU 資料未涵蓋完整
軌跡、IMU 間隔超過預設的 20 ms，或位姿間隔超過軌跡設定上限，函式會拒絕處理。

```python
from splatrig.deskew import imu_intervals

timestamps_ns, xyz, wxyz = imu_intervals(
    track, imu_rows, acceleration_unit=recording["imu"]["linear_acceleration_unit"]
)
```

`track` 是 `Trajectory`，`imu_rows` 是[記錄格式](FORMAT.zh-TW.md)所述的 IMU 記錄。
函式會積分機體角速度與比力，將兩端的修正量分配到區間內，原有位姿保持不變。
單靠這一步無法消除重訪同一區域時的漂移。請寫入新版本，保留校正與時鐘狀態，
並使用同一新版本重算地圖及所有照片位姿後再建網格。`process-capture` 是在剛匯入軌跡、
還沒有任何步驟讀取它之前執行這一步，所以版本不變。

</details>

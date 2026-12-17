# 擷取資料格式

[English](FORMAT.md) | **繁體中文**

第 1 版格式銜接[裝置擷取與離線處理](ARCHITECTURE.zh-TW.md)。
`process-capture` 可解碼 MAX2 `.360` 錄影並產生 PINHOLE 視圖。分步處理時，
`max2-frames` 可擷取全景圖，`panorama-views` 則轉換已組裝好的全景工作階段。
重播與匯出讀取已校正的 PINHOLE PNG 影像。

## 掃描檔案

```text
capture/
├── capture-meta.json
├── rig.json
├── clock.json
├── trajectory.jsonl
├── frames.jsonl
├── points.jsonl   （或 points.bin）
└── images/
```

上圖是含影像的工作階段，`demo` 可建立完整範例。
[獨立 LiDAR 建面](USAGE.zh-TW.md#建立-lidar-網格)使用 `points.bin`、三個 JSON 檔與軌跡，
不需要 `frames.jsonl`、相機項目或影像。保留原始掃描，重播與匯出各自使用新的輸出目錄。

`capture-meta.json`：

```json
{
  "schema_version": 1,
  "source": "gopro_max2_mid360",
  "world_up": "+Z",
  "units": "meters",
  "camera_convention": "opencv",
  "point_frame": "lidar",
  "trajectory_status": "final",
  "pose_revision": 1,
  "max_pose_gap_ns": 200000000
}
```

來源可為 synthetic、gopro_max2_mid360 或 external；軌跡狀態為 live 或 final。
最終軌跡必須來自真正修正過的歷史；只改標籤不會完成 SLAM 最佳化。

## 座標與校正

`T_A_B` 將 B 的點轉成 A 座標。世界 +Z 向上，相機採 OpenCV：
+X 向右、+Y 向下、+Z 向前。平移單位公尺。四元數為單位長度 wxyz，
與 ROS／SciPy 常見的 xyzw 序列化順序不同。

`rig.json` 包含狀態（uncalibrated 或 calibrated）、T_rig_lidar 與相機清單：

```json
{
  "status": "uncalibrated",
  "T_rig_lidar": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]},
  "cameras": [{
    "id": 1,
    "model": "PINHOLE",
    "width": 1536,
    "height": 1536,
    "params": [768, 768, 768, 768],
    "T_rig_camera": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
  }]
}
```

這些單位變換是格式示意，不是 MAX2／MID-360 校正值。rig 是輸入軌跡追蹤的
座標，通常是 IMU。虛擬相機外參包含固定視角旋轉與實體位置偏移。
目前格式假設輸出影像朝向固定；隨時間變化的防震必須先移除或明確建模。

## Equirectangular 全景影像

`splatrig panorama-views` 將全景來源轉成一般的第 1 版掃描，內含固定方向的
PINHOLE 視角。來源保留一般的中繼資料、時鐘、軌跡與點雲，不含 frames.jsonl，
並在 `rig.json` 中宣告空的相機清單與 panorama 項目：

```json
{
  "status": "uncalibrated",
  "T_rig_lidar": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]},
  "cameras": [],
  "panorama": {
    "projection": "equirectangular",
    "T_rig_sphere": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
  }
}
```

`panoramas.jsonl` 每行包含正整數 id、相機時鐘的 timestamp_ns 及 image_path。
影像必須是 ffmpeg 可解碼的 2:1 equirectangular 檔案。

球面座標 S 使用 OpenCV 軸向：+Z 為影像中央欄的地平線方向，+X 為其右方 90°
（四分之三寬度處），+Y 朝下。W×H 影像的像素中心 (u+0.5, v+0.5) 對應經度
(u+0.5)/W·360° − 180° 與緯度 90° − (v+0.5)/H·180°。

```text
R_sphere_view = Ry(yaw) · Rx(pitch) · Rz(roll)
T_rig_camera  = T_rig_sphere · R_sphere_view
fx = fy = size / 2 / tan(fov / 2),  cx = cy = size / 2
```

yaw 為正時向右轉，pitch 為正時向上看，roll 為正時視角的 +X 軸轉向 +Y。
預設配置有 `cube`（前、右、後、左、上、下）與 `ring8`（每 45° 一個 yaw）；
`--views` 接受 JSON 清單，欄位為 name、yaw_deg、pitch_deg 及選填的 roll_deg。
每個視角成為一台相機。Frame ID 為 (全景 id − 1) × 視角數 + 視角序號，
capture_id 為全景 id，source_panorama_path 記錄來源。rig 狀態會沿用，
因此尚未校正的 T_rig_sphere 仍會阻擋正式匯出。

雙鏡頭相機的全景，前後兩半各由自己的鏡頭拍攝。選填的
`panorama.lens_baseline_m` 是兩顆鏡頭中心的距離，單位為公尺（GoPro MAX2 為
0.0342）。兩顆鏡頭位於球面的 Z 軸上，前鏡頭在 +Z，球面原點在兩者正中間：

```text
T_rig_camera = T_rig_sphere · (0, 0, ±lens_baseline_m / 2) · R_sphere_view
```

完全落在前半球（z > 0）的視角取 +，完全落在後半球的取 −。跨過接縫 z = 0 的視角
同時來自兩顆鏡頭，維持在原點。`panorama-views.json` 以 `lens` 標示每個視角屬於
front、back 或 both。沒有這個欄位時，所有視角都在原點。

像素重取樣由 ffmpeg 的 v360 濾鏡執行，輸入會先轉為 8-bit RGB；ffmpeg 6.1
的 16-bit 雙線性內插在全白處會溢位。全景圖的像素中心位於 +0.5：第 0 欄涵蓋最前面
的 360/寬度 度。v360 寫出全景圖時採用這個慣例，讀取時卻把第一個與最後一個像素中心
當成視野的邊緣，視角看到的內容因此最多偏移半個全景像素，在正後方與兩極附近最大，
而且正後方兩側的方向相反。SplatRig 因此把輸入視野標示為比 360×180 度少一個像素，
讓每個像素中心回到正確位置。每次轉換前，SplatRig 會重取樣一張以像素值編碼自身
光線方向的全景圖；若安裝的 ffmpeg 最大誤差超過 0.1 個輸入像素，或平均偏差超過
0.05 像素，就拒絕轉換。`panorama-views.json` 記錄 ffmpeg 版本與探測結果。同一張
全景的所有視角共用其時間戳。rolling shutter、各視角曝光時間、鏡頭遮罩及隨時間變化
的防震均未建模。`splatrig panorama-views` 不解碼原始 .360／EAC 影片；
`process-capture` 則直接從錄影的立方體面切出視角（見[硬體整合](HARDWARE.zh-TW.md)），
此時 `panorama-views.json` 記為 `"pixels_from": "cube faces of the recording"`。
拼接視差只由上述的鏡頭間距處理，且僅限完全落在單一鏡頭內的視角；
`panorama-views.json` 的 `not_modeled` 列出該次轉換實際未建模的項目。

## 時間

全部時間為非負整數奈秒。相機與參考時鐘可能使用不同起點，`clock.json` 定義：

```text
reference_ns = reference_anchor_ns
             + round((camera_ns - camera_anchor_ns) * rate)
```

欄位為 camera_anchor_ns、reference_anchor_ns、rate，以及 provisional 或
calibrated 狀態。先減去錨點再做浮點運算，保留 epoch 時間的精度。
`fit-clock` 使用至少三組遞增的成對實體事件，擬合偏移與漂移並拒絕過大殘差。
預設最大殘差為 5 ms，這是軟體驗收設定，不代表已量得的 MAX2 同步精度。
需記錄事件涵蓋時間與殘差；事件只集中在開頭，不能證明長時間漂移已解決。
目前工具尚未自動從 GPMF 擷取這些事件。

預覽到達時間及共同錄影指令不是曝光時間。PTS、曝光中點及 rolling shutter
時間仍由各裝置轉接層處理。

## 軌跡、影像與點

每行軌跡包含參考時鐘的 timestamp_ns、revision、translation 與
quaternion_wxyz，表示 T_world_rig。時間嚴格遞增，所有 revision
必須等於 capture-meta.json 的 pose_revision。

每行影像包含正整數 id 與 camera_id、相機時鐘的 timestamp_ns，以及相對掃描
資料夾的 image_path。選用的 capture_id 可將同次曝光的虛擬視角分組。
路徑必須留在掃描資料夾內；PNG 標頭尺寸須符合相機校正。
標頭檢查不等於完整影像解碼驗證。

每行點資料包含參考時鐘的 timestamp_ns、LiDAR 座標的 xyz，以及選用的
整數 rgb（0～255）。沒有顏色時使用灰色。裝置轉接層必須保存逐點擷取時間，
不能將整個移動掃描都標成封包到達時間。

掃描可改用二進位 `points.bin` 取代 points.jsonl（不可兩者並存）。檔案開頭為
8 位元組識別碼 `SRPOINT1`、little-endian uint32 標頭長度、UTF-8 JSON 標頭，
並以零補齊到 8 位元組邊界。之後是固定 24 位元組的紀錄：int64 timestamp_ns、
LiDAR 座標 float32 x/y/z（公尺）、uint8 反射率、tag、line 及一個保留位元組。
標頭列出這些欄位；讀取器拒絕其他排列方式及不完整紀錄。二進位點使用預設灰色。

```text
T_world_camera(t) = T_world_rig(t) · T_rig_camera
p_world(t)        = T_world_rig(t) · T_rig_lidar · p_lidar(t)
```

平移使用線性插值，旋轉使用最短路徑 SLERP；不允許時間外插。
跨越超過 max_pose_gap_ns 的區段會被拒絕；直接查詢已有的時間點不需要插值。
閉環修正後，照片與點雲皆依同一版軌跡重算。

## LiDAR 錄製資料

`splatrig import-livox BAG --output DIR` 將 livox_ros_driver2 的 rosbag2 錄製
（CustomMsg 點雲與 sensor_msgs/Imu）轉為 LiDAR 錄製資料；這是後續組成掃描的輸入，
不是完整掃描：

```text
recording/
├── recording.json   來源、數量、空缺、時鐘證據與限制
├── points.bin       逐點時間 = timebase + offset_time；排除無回波 (0, 0, 0)
└── imu.jsonl        timestamp_ns、angular_velocity_rad_s、linear_acceleration
```

IMU 加速度單位依平均大小記錄為 `g` 或 `m/s^2`，數值不重新縮放。排除的無回波點、
幀與 IMU 空缺、重疊幀及未遞增的 IMU 時間戳都會計數，不會默默丟棄。

CustomMsg 不帶裝置的時間戳類型，而驅動在未同步時會改用主機收包時間。
因此匯入器從時間結構判斷時鐘：同步的時間戳讓封包邊界維持固定點距，
幀間隔集中在少數離散值；收包時間則帶有抖動。`ptp_inferred` 需要封包邊界集中度
至少 0.9、雙區間幀間隔集中度至少 0.8，且沒有倒退的偏移。其他狀態
（`host_arrival_suspected`、`indeterminate`）會停止匯入，除非以
`--allow-unsynced` 寫出標記為暫定的錄製資料。這是由資料推斷，並非裝置自身回報；
PTP 設定需另外記錄。

匯入器執行時需要 ROS 2 與驅動的訊息套件，請在 source 兩個環境後以系統 Python
執行。離線核心不匯入 ROS。

### 直接從 LiDAR 的 datagram

如果錄製端原樣保存 Mid-360 系列 LiDAR 的 UDP datagram、中間沒有 ROS 驅動，可以經由
`splatrig.datagrams` 得到同樣的錄製資料。呼叫端依到達順序提供
`(kind, receive_ns, payload)`，`kind` 是 `point` 或 `imu`；手機 app 的掃描包就是由它
自己的 server 工具這樣讀進來的。這條路完全不匯入 ROS。

- 點雲 datagram 依驅動發布的方式組成 100 ms 的幀：逐點時間 = datagram 的時間戳 +
  序號 ×（時間間隔 ÷ 點數），座標由 32 位元（公釐）或 16 位元（公分）的直角座標格式
  換算成公尺。球座標的點會被拒絕。IMU 加速度維持 g，和驅動回報的一樣。
- 時鐘是讀出來的，不是推斷的：每個標頭都寫明時間類型，記錄為 `clock.status` 的
  `device_power_on`、`ptp` 或 `gps`。時間類型中途改變的錄製會被拒絕。開機時鐘對點雲
  與 IMU 而言是一致的擷取時鐘，不標記為暫定；把相機對到這個時鐘是相機時鐘的事，
  暫定標記留在那裡。
- `recording.json` 多了 `datagrams`：每一種各自列出使用的 datagram 數、依標頭計數少掉
  的數量，以及因格式錯誤、校驗碼不符或時間沒有前進而沒有使用的數量。有洞的幀就是
  比較短，不會補點。
- `receive_ns` 應該已經換到 LiDAR 的時鐘。`receive_offset()` 用等待最短的那個
  datagram 算出錄製端時鐘減 LiDAR 時鐘，這是含最短傳輸時間的初步估計。

`process_capture` 可以用這樣的錄製取代擷取資料夾（`datagrams.DatagramCapture`）；
GLIM 的輸入 bag 這時由同樣的幀寫出，這一步仍然需要 ROS 2。

已用一筆手機錄下的 Mid-360S 走動掃描檢查過（24 秒，沒有遺失 datagram）：245 幀、
390 萬個回波，IMU 為 200.0 Hz。用手機自己的里程計位姿擺放這些點，地圖在記錄的時間戳
上最銳利，往前或往後偏 50 ms 都會多佔三分之一的體素。這項時間比較只使用手機軌跡。

## 輸出與限制

`replay` 寫出 `points.ply`、`image-poses.jsonl`、`report.json` 與 `preview.html`。
`source_image_path` 相對於工作階段目錄。`export` 會複製影像，並在 `sparse/0/` 寫出
COLMAP 文字和二進位模型。位姿紀錄保留來源路徑，再加上相對於資料集的 `image_path`。
此紀錄儲存相機轉世界座標的位姿，COLMAP 儲存世界轉相機座標的位姿。世界向上軸保持不變。

LiDAR 初始模型的點觀測軌跡與影像 POINTS2D 陣列皆為空。執行 bundle adjustment
還需要特徵對應。報告記錄初始模型類型、暫定和合成資料標記。
詳見 [COLMAP 格式](https://colmap.github.io/format.html)。

重播把軌跡和影像紀錄載入記憶體，超過佔用體素預算會停止。預覽最多內嵌 20,000 個抽樣點。
`process-capture` 遇到體素預算例外時會以 0.05 m 再試一次。
若發現地圖間距改變，請檢查 `process.json` 的 `steps.voxel_fallback`。

`process-capture` 預設從全景圖取色並建立設備與操作者遮罩。`--no-colors` 保留灰色
LiDAR 點，`--no-masks` 跳過產生遮罩。`masks/<影像檔名>` 為與影像同尺寸的 8 位元灰階圖，
0 表示忽略，255 表示可用。詳見[資料集品質步驟](HARDWARE.zh-TW.md#資料集品質步驟)。

COLMAP 成功微調後，`sparse/0/` 包含已定位的視圖與合併後的 COLMAP 和 LiDAR 點。
`image-poses.jsonl` 也會排除未定位的視圖，並記錄 `pose_source: colmap_rig_sfm_aligned_to_lidar`。
結果仍在 LiDAR 世界座標中。處理時加上 `--no-refine` 可保留 LiDAR 位姿，
之後可用 `refine-poses` 另建副本進行微調。

`--depth` 把體素地圖以圓盤投影到 z-buffer，`--mesh-depth` 則從相機向重建表面投射光線。
兩者皆在 `depths/<影像檔名>` 寫出與影像同尺寸的 16 位元 PNG，存放以公釐為單位的相機
Z 深度，0 表示無效。網格深度還會寫出 `surface.ply` 和 `depth-confidence/` 二值遮罩。
有效性檢查與公尺換算見[深度指南](DEPTH.zh-TW.md)。

## 輸出報告

| 工作 | 檔案 | 檢查重點 |
| --- | --- | --- |
| `process-capture` | `process.json` | 暫定狀態與原因、`pose_source`、`steps` 和 `seconds_by_stage` |
| `build-surface` | `surface-report.json` | 位姿版本、可見性、三角形、補面和選用的 `optimization` 統計 |
| 網格深度 | `depth-report.json` | 幾何、門檻和逐張影像的有效比例 |
| `check-alignment` | `alignment.json` 和 `residuals.csv` | 各相機與檢查點的像素誤差 |
| `train` | `train.json` | 訓練設定、資料集、拍攝位置分組和深度換算 |
| 評分 | `evaluation/evaluation.json` 和 `evaluation/photos.csv` | 分數與照片涵蓋範圍，另有 `evaluation/index.html` |

各目錄的相對位置請見[使用說明](USAGE.zh-TW.md#找到輸出檔案)。

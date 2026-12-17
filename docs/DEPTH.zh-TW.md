# LiDAR 深度與留出視角

[English](DEPTH.md) | **繁體中文**

深度監督與留出位置預設關閉。請保留原始資料集以便比較。網格深度使用最新的已定位相機位姿，
搭配相符的工作階段或匯出的 LiDAR 地圖，並保留校正狀態。獨立網格是另一項輸出。
兩條路徑的差異見[系統架構](ARCHITECTURE.zh-TW.md#網格的兩種用途)。

## 比較兩次訓練

在專案的虛擬環境安裝選用的 CPU 幾何處理套件。ROS 啟動程式會尋找 `.venv/bin/python`。
若要使用其他 Python，在 `~/.config/splatrig/env` 設定 `SPLATRIG_MESH_PYTHON`。
離線核心和原有的點雲投影功能不需安裝這些套件。

```sh
python3 -m venv .venv  # 建立新環境時才需要
.venv/bin/python -m pip install -e '.[mesh]'
```

在掃描的 **Training settings** 裡把 **Origin** 維持在 **as scanned**。
將 **Hold out every Nth position** 設為 5，**Score every Nth photo** 設為 1。
第一次訓練把 **LiDAR depth** 設為 **off**，第二次選 **build mesh** 再按 **Train again**。
比較兩個場景資料夾的報告。介面會顯示最新一份。等效指令使用同一份輸入和兩個新輸出目錄。

```sh
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --output runs/control
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --depth-mode mesh --output runs/mesh
```

程式將 `capture_id` 去重排序，留出第 5、10、15 個位置，依此類推。這些位置的所有已註冊視角
都會從訓練用的相機模型、照片、遮罩和深度資料夾排除。初始地圖、點雲顏色與相機位姿仍可能用到
整段掃描。這樣測的是 **3DGS 訓練階段**沒看過的視角。鄰近位置或回訪時可能拍到相似的畫面。

- 留出間隔設為 0 會用全部照片訓練。其他可用值為 2 到 1000，且不能超過位置數。
  每個視角都需要正整數的拍攝編號。
- `--score-every` 控制訓練後對待評照片的取樣間隔。設為 0 會略過評分並保留分組。
  場景尚無報告時可執行 `splatrig evaluate runs/mesh`，會重用 `train.json` 內的分組，
  並核對相機、影像清單和位姿資料。若要在評分成功後取代已有報告，加上 `--replace`。
- 比較兩份 `evaluation/photos.csv` 中相同的照片，檢查有無漏評。PSNR、SSIM 越高和 LPIPS
  越低代表越接近原圖。也要看細邊、反光與物體缺漏。加深度仍可能讓畫質降低。
- 加上 `--keep-project` 會一併保留訓練時篩選過的 `input/` 目錄。請保留原始資料集，
  訓練器要求重新指定資料時選這個篩選後的目錄。

## 只產生一次深度圖

若要重複訓練，可先製作新的資料集，在介面選 **use dataset** 或用指令列的
`--depth-mode dataset`。先完成位姿微調再加深度圖。對已有深度圖的 SplatRig 資料集執行
`refine-poses`，會用更新後的相機位姿在新副本中重算深度。`add-depth` 不加 `--mesh-depth` 時
沿用原本的點雲投影。

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --output runs/with-depth
tools/splatrig-ros train runs/with-depth --depth-mode dataset --holdout-every 5 --output runs/reuse
```

`process-capture --mesh-depth` 也會在位姿微調後產生這些檔案。自動設定的 Poisson 八元樹深度取決於地圖範圍與取樣間距。單用點雲時為 5 至 11，有細部樣本時
最高為 12。也可用 `--poisson-depth` 指定 5 至 12。調高會增加記憶體需求，無法還原缺測資料。

## 以逐筆計時的回波重建

標準處理結果含 `dataset/`、`session/` 和 `process.json`。網格訓練與 `add-depth`
會自動尋找同一組二進位工作階段，處理掃描時則直接傳入。若資料集已搬離原目錄，
可在 `add-depth` 指定對應工作階段。程式會檢查位姿版本、時鐘、筆數和匯出點雲的空間吻合度，
不符即停止。只有資料集時沿用體素點雲，將法向量朝向最近的拍攝中心，報告標示 `visibility: null`。

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --session runs/scan/session --output runs/verified
.venv/bin/splatrig build-surface runs/scan/session --voxel 0.03 --output runs/surface
```

`build-surface` 也接受只有 LiDAR 的工作階段，需依[資料格式](FORMAT.zh-TW.md)
提供 `capture-meta.json`、`clock.json`、`rig.json`、`trajectory.jsonl` 和 `points.bin`。
不需相機項目或影像。組裝時請先將回波限在軌跡時間內。輸出有 `surface.ply`、建面取樣點
`points.ply` 和包含校正狀態的 `surface-report.json`。視線檢查上限為 5 億格，
光索引最多就需 2 GB，另需記憶體存放點、八元樹與三角形。超出時可加大基礎體素重新執行。

1. 按每筆回波的時間套用內插後的設備位姿和 LiDAR 外參。以半秒為一個時段，
   分別統計每格收到回波與遭雷射穿過的時段數。格寬為 1.5 個體素，最小 4 公分。
   每束雷射在實測終點前保留至少 10 公分或 2.5 格，取兩者較大值。同一時段內回波優先。
2. 穿過時段至少三次且超過回波時段數的 70%，或只有一次回波時段卻有至少兩次穿過時段，
   就排除該格。這有助於減少短暫遮擋。不同時段可能處在相同視角，
   擦邊表面、移動物和反射仍需檢查。
3. 移除孤立樣本。反覆觀測到且至少有三筆回波的非平面區域，會用原始回波按一半體素尺寸重新取樣。
   法向量朝向觀測到該處的雷射原點。移除離保留樣本超過兩個體素的 Poisson 頂點，
   只有地圖時則用三個體素。
4. 只修補周長不超過十個體素、半徑不超過兩個體素且接近平面的簡單內環。
   排除折疊或中心缺乏量測支持的區域。大缺口保留，新增面不提供訓練深度。

### 精修獨立網格

```sh
.venv/bin/splatrig build-surface runs/scan/session --optimize --output runs/refined
```

這個選項沿用同一版位姿、設備外參與時鐘，建面期間會保留每筆光線及時間，需要更多記憶體。
可在另一個資料夾執行一般的 `build-surface` 來比較。這個步驟不會變更相機深度圖，
也不會為既有資料集套用新軌跡。

- 邊界三角面若有至少三束光線提早超過 1.5 個體素撞到，時間跨度至少 200 毫秒，
  且第二個交點都在量測距離的一個體素內，才考慮移除。只要有第一個交點在量測距離的
  一個體素內，就會保留該面。
- 利用點到平面的穩健擬合，沿法線移動頂點，最多移動五分之一個體素。進行五輪平滑，
  只在法線相近的鄰點間平均位移。固定邊界，遇到三角面旋轉過大或塌縮時會縮小位移。
- 擬合後，補面需要至少三筆距離差在三分之二個體素內的回波，時間跨度至少 200 毫秒。
  只要有一束光線提前超過一個體素穿過補面，就放棄該補面。同一束光線可檢查多處補面。

`surface-report.json` 的 `optimization`、`rejected_patches` 和 `filled_holes`
記錄依輸入光線做出的幾何調整。反射、未掃到的表面和真實開口仍需要人工檢查。

### 相機深度可信度

深度圖只檢查第一個交點，整個三角形都要在可信樣本的兩個體素範圍內。
有多個時段時，可信格至少要有兩個回波時段，穿過時段數不得高於回波時段數的三分之一。
入射角餘弦絕對值至少 0.15，相機 Z 大於 0.3 且不超過 40 公尺。
相鄰深度差超過兩個體素或較近深度 2% 兩者中的較大值時，兩側像素都排除。
原有的人物和設備遮罩也會套用。

輸出位於資料集內。若在訓練時選 **build mesh**，則在 `splat/geometry/`。
請為原圖尺寸的 PNG 預留額外磁碟空間。

| 檔案 | 內容 |
| --- | --- |
| `surface.ply` | LiDAR 世界座標下的重建曲面 |
| `depths/<影像檔名>` | 篩選後的 16 位元相機 Z 深度，單位公釐，0 代表無效 |
| `depth-confidence/<影像檔名>` | 二值有效性遮罩，採用的深度為 255，其他為 0 |
| `depth-report.json` | 位姿版本、門檻、三角形數、每個視角的命中率與有效比例，以及無深度的視角 |

兩種深度模式都只將訓練影像對應的公釐 PNG 轉成單通道公尺 float32 TIFF，
存放在 `input/depths/`。原始值 2000 轉為 2.0，零仍表示無效。這避免訓練器將整數影像正規化。
暫存副本每個訓練像素需 4 位元組。自動深度生成已關閉，RGB 遮罩不變。
覆蓋率統計所有已註冊視角，包含留出的視角。

啟用深度時，**Depth weight**（`--depth-weight`）預設為 0.05，以降低不一致量測的影響。
請用同一組留出影像與關閉深度的訓練結果比較。`train.json` 的 `training_depth` 記錄轉換後的格式和單位。
舊模型需重新訓練才會套用轉換。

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

## 重播前選用 IMU 插值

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
並使用同一新版本重算地圖及所有照片位姿後再建網格。標準處理指令仍沿用現有插值方式。

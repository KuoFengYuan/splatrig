# 硬體整合

[English](HARDWARE.md) | **繁體中文**

[安裝](#設備安裝) · [啟動](#一鍵啟動) · [校正](#介面引導式校正) · [處理掃描](#處理錄製資料) · [使用說明](USAGE.zh-TW.md)

## 設備安裝

以下是 Ubuntu 24.04、ROS 2 Jazzy 和有線設備的設定。從 SplatRig 專案根目錄執行。
若使用 Conda，請先停用。已有驅動或網路設定時，先核對現況，避免重複建立。

### 驅動與 GLIM

先依 [ROS 2 Jazzy 安裝說明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
設定套件來源，再安裝工具、Livox SDK2 與 [Livox Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)。

```sh
sudo apt install -y ros-jazzy-desktop ros-dev-tools linuxptp ffmpeg python3-venv
```

```sh
git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
cmake -S ~/Livox-SDK2 -B ~/Livox-SDK2/build -DCMAKE_POLICY_VERSION_MINIMUM=3.5
cmake --build ~/Livox-SDK2/build -j "$(nproc)"
sudo cmake --install ~/Livox-SDK2/build
sudo ldconfig
mkdir -p ~/ws_livox/src
git clone https://github.com/Livox-SDK/livox_ros_driver2.git ~/ws_livox/src/livox_ros_driver2
```

編輯 `~/ws_livox/src/livox_ros_driver2/config/MID360s_config.json`。以下網路範例用
`192.168.1.50` 作為 `host_ip`。將 `ip` 設為感測器的實際位址，原廠配置常見
`192.168.1.1XX`，XX 為序號末兩碼。完成後建置驅動。

```sh
source /opt/ros/jazzy/setup.bash
(cd ~/ws_livox/src/livox_ros_driver2 && ./build.sh jazzy)
```

安裝 [GLIM](https://github.com/koide3/glim) 的 ROS 2 套件。

```sh
sudo install -d -m 0755 /etc/apt/keyrings
curl -fsSL --compressed https://koide3.github.io/ppa/ubuntu2404/KEY.gpg | gpg --dearmor | sudo tee /etc/apt/keyrings/koide3_ppa.gpg >/dev/null
echo "deb [signed-by=/etc/apt/keyrings/koide3_ppa.gpg] https://koide3.github.io/ppa/ubuntu2404 ./" | sudo tee /etc/apt/sources.list.d/koide3_ppa.list
sudo apt update && sudo apt install -y libiridescence-dev libboost-all-dev libglfw3-dev libmetis-dev libgtsam-points-dev ros-jazzy-glim-ros
```

### 網路和啟動

接上 LiDAR 乙太網路轉接器和 MAX2 USB，在下列提示輸入各自的網卡名稱。
以下範例建立兩個 NetworkManager 連線、安裝 PTP 服務並新增應用程式選單項目。
若已手動執行 `ptp4l`，請先停止該程序。

```sh
ip -br link
read -rp "LiDAR interface: " LIDAR_NIC
read -rp "GoPro interface: " GOPRO_NIC
sudo nmcli con add type ethernet ifname "$LIDAR_NIC" con-name livox ipv4.method manual \
  ipv4.addresses 192.168.1.50/24 ipv4.never-default yes ipv6.method disabled
sudo nmcli con add type ethernet ifname "$GOPRO_NIC" con-name gopro ipv4.method auto \
  ipv4.never-default yes ipv6.method disabled
sudo tools/install-ptp-service "$LIDAR_NIC"
tools/splatrig-app --install
tools/splatrig-ros doctor
```

依[一鍵啟動](#一鍵啟動)檢查 `doctor` 的結果，接著照[錄製步驟](USAGE.zh-TW.md#錄製與處理掃描)操作。

### 選用工具

```sh
mkdir -p ~/.config/splatrig
```

在 `~/.config/splatrig/env` 只保留已安裝工具的設定，將範例路徑換成實際位置。使用自訂 `XDG_CONFIG_HOME` 時，設定檔位於該目錄的 `splatrig/env`。

```sh
export SPLATRIG_COLMAP=/path/to/colmap
export SPLATRIG_LICHTFELD=/path/to/LichtFeld-Studio
export SPLATRIG_TEXRECON=/path/to/texrecon
export SPLATRIG_TORCH_PYTHON=/path/to/python
```

- [COLMAP](https://colmap.github.io/) 4 搭配 CUDA 可做影像位姿精修。沒有可用的 COLMAP 時保留 LiDAR 位姿。
- [LichtFeld Studio](https://github.com/MrNeRF/LichtFeld-Studio) 的 CUDA 版本提供訓練與評分。沒有安裝時仍可匯出資料集。
- [mvs-texturing](https://github.com/nmoehrle/mvs-texturing) 的 `texrecon` 用來[為網格貼圖](USAGE.zh-TW.md#為網格貼圖)。
  依它的 README 用 CMake 編譯，需要 libpng、libjpeg、libtiff 和 TBB。
- 人物遮罩需要安裝 PyTorch 和 torchvision 的 Python。要使用更精細的輪廓，可在同一個環境安裝 SAM 2.1。

```sh
SAM2_BUILD_CUDA=0 /path/to/python -m pip install --no-deps \
  "git+https://github.com/facebookresearch/sam2.git"
/path/to/python -m pip install hydra-core iopath
```

獨立網格和網格深度使用 CPU。若已有 `.venv`，略過建立環境的第一行。

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -e '.[mesh]'
```

啟動腳本會尋找 `.venv/bin/python`，可用 `SPLATRIG_MESH_PYTHON` 指定其他已安裝[網格套件](DEPTH.zh-TW.md)的解譯器。

## 即時擷取介面

### 一鍵啟動

執行 `tools/splatrig-ros start`，需要時會先啟動驅動，再開啟即時 GLIM 和[控制台](http://127.0.0.1:8090/)。
按 Ctrl+C 可停止這次啟動的服務。`--no-slam` 略過 GLIM，`--no-browser` 略過開啟瀏覽器。

啟動失敗時執行 `tools/splatrig-ros doctor`，檢查 ROS 2、Livox 驅動、GLIM、LiDAR 網卡、
單一 `ptp4l` 程序、MAX2 USB 和控制台連接埠。

<details>
<summary>ROS 環境、PTP 服務和應用程式選單</summary>

`tools/splatrig-ros` 在乾淨環境中載入 ROS 2、`~/ws_livox`（可用 `LIVOX_WS` 更改）
與 `~/.config/splatrig/env`。請保留 `PYTHONPATH` 內的 ROS 路徑。

- 驅動預設使用 `msg_MID360s_launch.py`，可用 `--driver-launch` 更改。
- 檢查 `MID360s_config.json` 和 `splatrig-ptp@<nic>.service`。只執行一個帶 `--ptp_minor_version 0` 的 `ptp4l`。
- `tools/splatrig-app --install` 新增終端機啟動項目。驅動、PTP 服務與選單仍待冷啟動測試。

</details>

### 介面細節

用圓形按鈕[錄製掃描](USAGE.zh-TW.md#錄製與處理掃描)。覆蓋提示依即時里程計估計，
預覽時間戳記不能當作曝光時間。

<details>
<summary>錄製、覆蓋範圍和移動警示</summary>

PTP 和驅動已在執行時，可直接啟動控制台。

```sh
tools/splatrig-ros live            # 只用 LiDAR 時加 --gopro none
```

- `live` 加 `--slam` 才顯示地圖，否則顯示最近一秒的點雲。
- 錄製會在 `~/captures/` 建立 Livox bag 與 `capture-log.json`，後者記錄主機指令時間。
- 伺服器僅監聽 localhost。POST 請求需帶 `X-SplatRig: 1`。
- **Devices** 顯示最差的設備狀態，GLIM 啟動時為橙色。優先處理時鐘或追蹤故障。
- 每移動 0.15 m 或旋轉 10°，轉速在 30°/s 內就預計取得一張照片。等待超過 0.5 秒會提示，達 2.5 秒轉紅。[離線選幀](#資料集品質步驟)也考慮曝光。
- 速度條達上限 70% 時出現，90% 時警告。顯示與選幀預估分別採用 0.7 秒及 0.35 秒的時間窗。
- **Coverage** 用 25 cm 格子和 10° 方向分組，視角跨度達 30° 才算覆蓋。覆蓋率達 60% 時圓環轉綠。走過 5 m 且滿 40 秒後，回到至少 20 秒前路線的 0.8 m 內。
- 用 **Follow**、**Top view**、**Live scan** 或 **Camera** 切換視圖。**Ceiling** 隱藏高於設備 1 m 的點。
- 停止後檢查覆蓋率與影片，再選 **Use as calibration** 或 **Make 3DGS dataset**。一次處理一項工作，可取消排隊。錄製和處理不能同時進行。

</details>

<details>
<summary>掃描庫、刪除、資料集預覽與輸出路徑</summary>

- **Scans** 支援搜尋、排序、篩選、改名（上限 40 字）與多選。封面、名稱和摘要存在 `<output-root>/library/`。
- **Recently Deleted** 保留錄製與結果 30 天。永久刪除需輸入 `DELETE`。執行中、排隊中與目前校正用的掃描均受保護。
- **Preview dataset** 把照片疊在點雲上。紅色像素為遮罩。← → 切換位置，↑ ↓ 切換方向，Esc 回總覽。
- 詳見[輸出位置](USAGE.zh-TW.md#找到輸出檔案)。單獨安裝 wheel 且未設定 `SPLATRIG_REPO` 時使用工作目錄的 `runs/`。舊掃描庫可用 `--output-root ~/splatrig-runs` 開啟。
- 控制台把校正與位移存入 `console.json`。預設路徑下若缺檔，可讀取舊設定。`--calibration` 與 `--camera-offset` 會更新存檔值。
- 中斷工作會留下隱藏的 `.<名稱>-work` 目錄。
- 已用 2026-11-16 的 35 秒旋轉錄影，透過 API 與頁面驗證。
    - 校正 13 秒，陀螺儀相關係數 0.998。
    - 資料集 77 秒：14 幀、70 張影像，270 幀因轉太快略過。
    - 設備只移動 0.82 m，所以沒有遮罩。

</details>

<details>
<summary>即時 GLIM、地圖更新與異常復原</summary>

- MAX2 預覽執行時，約 380 KB 的 Livox 幀超過 208 KiB 的預設 UDP 接收緩衝區，
  best-effort DDS 會整幀丟棄（降到 1–3 Hz）。`live`、`ros-pointcloud` 及其啟動的
  bag 錄製會使用套件內的 Fast DDS 設定（共享記憶體、4 MiB UDP 緩衝區），
  除非已設定其他設定檔；另外手動執行 `ros2 bag record` 時，請將
  `FASTRTPS_DEFAULT_PROFILES_FILE` 設為 `src/splatrig/assets/fastdds.xml`。
- `--slam` 會在暫存資料夾啟動 `glim_rosnode`（CPU 模組、開啟 ROS 發布），把 Livox 幀以
  含逐點時間的 PointCloud2 發布到 `/splatrig/glim_points`，並新增 **Map** 視角：
  GLIM 修正後的掃描以 5 cm 體素地圖累積，並顯示路線（間隔 2 cm）與目前的 IMU 位姿。
  體素要在相隔至少 0.5 秒的兩幀掃描中都有回波才會加入地圖，未確認的體素 10 秒後丟棄，
  所以走過的人或揮動的手臂不會留下殘影；距離感測器 0.6 m 內的回波（拿設備的人、線材、
  設備正下方的桌面）不加入地圖，但仍會顯示在青色的最新掃描中。沒有 PTP 時，LiDAR 與
  IMU 時間戳是主機收包時間，GLIM 在移動時會漂移、牆面變兩層，SLAM 狀態燈會提示。
  搭配 `--calibration calibration.json --camera-offset X Y Z` 時也會畫出 MAX2 的前方軸。
  `?view=map` 直接開啟 Map 視角；「Hide ceiling」隱藏高於目前位姿 1 m 以上的點。
  即時地圖不會因之後的閉環而移動，僅供預覽；資料集仍由錄製 bag 的離線處理產生。
  在獨立 domain 中重播 27 秒旋轉 bag：里程計 10 Hz、地圖 17k 體素（未要求確認前為 23k）且無丟棄。
- 每次掃描都是新的 SLAM：按下錄製按鈕會清空即時地圖、路線與位姿，並重新啟動 GLIM，
  之前的掃描或兩次掃描之間累積的漂移不會帶進來。GLIM 啟動需要幾秒，所以掃描開始時要
  靜止。資料集一直都不受影響，每段都由自己的離線 GLIM 重建。
  驗證方式：把錄好的 bag 重播進介面並錄製兩次，每次開始時地圖都會清空，6 秒內恢復追蹤，
  全程只有一個 GLIM。
- 地圖與路線只在錄製時成長。停止後保持錄製時的樣子，方便檢視；兩次掃描之間只更新最新一幀
  掃描與位姿。2026-12-03 之前，閒置的介面會持續累積：拿著設備走動時的漂移會疊進去，
  頁面也每秒下載整張地圖（68k 體素時 1.1 MB/s）。閒置時介面的記憶體從 238 MB 降為 99 MB；
  CPU 沒有變化（改前一個核心的 39%，改後 41%）。
- 介面直接從序列化資料讀取每一幀 LiDAR（`livoxcdr.py`）。
  - rclpy 把一幀約 2 萬個點轉成 Python 物件要 33 ms，再為 GLIM、頁面與時鐘檢查打包又要 7 ms。
    每秒 10 幀時約占一個核心的 40%，不論是否在錄製。
  - 改用 numpy 讀取並整批打包只要 0.5 ms。在真實掃描的 100 幀上，輸出與舊程式逐位元組相同。
  - 以這種方式接收 LiDAR 與 IMU 的測試介面，只占一個核心的 6.5%。含即時 SLAM 的完整介面，
    閒置時從 41% 降為 7.5%（GLIM 是另一個程式，約 19%）。
  - numpy 隨 ROS 2 安裝；沒有 numpy 時，介面會改用舊的方式。
- 以 Playwright 驅動 Chrome，在 1280×800 與 390×844 下，用真實資料集的複本檢查：清單、
  搜尋、詳細頁、預覽、照片疊在點雲上（牆、螢幕與桌面都對齊）、離開預覽，頁面沒有錯誤。
- 每 0.1 秒更新位姿、每 0.2 秒更新 GLIM 最新一幀掃描（「Live scan」，青色）。地圖與
  路線最多每秒下載一次，而且只在有變動時才下載；覆蓋格每 2 秒更新。
- 驗證方式：在獨立 ROS domain 中把 2026-11-16 的 35 秒錄影重播進介面，並以 Playwright
  驅動 Chrome，在 1280×800 與 390×844 下操作：
  - 錄製、覆蓋率與俯視、停止、檢視面板、錄影清單；
  - 實際執行一次 **Use as calibration**，得到位移 −7.3、2.0、7.4 cm；
  - 頁面沒有錯誤。
- GLIM 在獨立的 session 中執行，介面若未完成清理就結束，GLIM 會繼續執行；之後再啟動的
  GLIM 會把另一個世界座標系寫進同一張地圖（牆面變兩層、變厚，路線糾結）。介面在 Ctrl+C、
  SIGTERM 與 SIGHUP 時都會停止 GLIM，且每個關閉步驟即使前一步失敗也會執行；每個即時資料夾
  記錄擁有者 PID，新的介面會停止已不存在之介面留下的 GLIM。里程計發布者超過一個時，
  SLAM 狀態燈會變紅。已用 SIGKILL 結束介面後再啟動另一個介面驗證。
- `splatrig ros-pointcloud` 將 CustomMsg 轉為 PointCloud2 供 RViz2／Foxglove 使用
  （不含逐點時間）。

</details>

### 其他錄製程式的掃描

在 `~/.config/splatrig/env` 設定 `SPLATRIG_PYTHONPATH` 和 `SPLATRIG_SOURCES`，
再從 **Scans** 匯入。各來源使用自己的校正檔，請保留配對的 MAX2 原檔。

<details>
<summary>來源模組、USB 匯入與影片配對</summary>

- 控制台的 Python 必須能匯入[來源模組](../src/splatrig/sources.py)。模組名稱以逗號分隔。若已安裝，預設載入 `splatrig_capture.console`。
- **Scans** 列出來源、時長與距離。來源介面使用自己的校正資料，處理工作共用佇列。
- 缺少校正或影片、只有校正動作的錄製均無法製作資料集。手機掃描還須與 MAX2 影片的陀螺儀訊號匹配。
- **掃描走得如何**：有了資料集之後，掃描頁面與完成的工作會指出這筆掃描訓練效果會不好的
  情況，依據是 `process.json` 中選取畫面的結果（`keyframes.py` 的 `quality_notes`）：
  - 拍攝位置彼此相距不到 2 m（`span_m`，任兩個位置間的最大距離）；
  - 拍攝位置少於 30 個；
  - 影片有 40% 以上因為會模糊而不能用。提示會寫出當時的轉速上限；曝光時間太長、上限低於
    20°/s 時，會直接說明並建議增加光線。

  2026-12-07 的手機掃描只有 13 個位置，都在 1 m 內，58% 的影片轉得太快。用 LichtFeld
  訓練後，離開這些位置的視角出現浮點和糊掉的表面。
- **匯入**：能讀取裝置的來源會在 **Scans** 最上方加一列：
  - 顯示裝置是否已連線，提供 **Import new scans**，複製時顯示進度；
  - 能列出裝置上錄影的來源，改為提供 **Choose scans** 與 **Import all new**。
    **Choose scans** 列出還沒匯入的錄影，附日期、時長、大小，並標出校正用掃描、沒有
    影片或已在這裡刪除的錄影；只複製勾選的項目；
  - **Import all new** 會略過在介面中刪除的錄影；要找回時，用 **Choose scans** 勾選即可；
  - 完成後列出已匯入、原本就有，以及被拒絕的項目與原因；
  - 錄製中不能匯入。
- 已用測試中的替代來源檢查。也在瀏覽器中（1280 與 390 px 寬，頁面沒有錯誤）以
  2026-12-04 的手機 bundle 實際操作一次，透過包住 SplatRig Capture 現有 `process` 的
  暫時轉接層：
  - 從 app Documents 資料夾的複本匯入，並經由手機的支架檢查找到對應的校正；
  - 從頁面產生資料集：19 個位置共 152 張影像、469,915 個上色點，與同一 bundle 用指令
    處理的結果相同；
  - 因為 MAX2 已拔除，轉接層改讀本機的 `.360` 複本；第一次嘗試時，頁面正確回報找不到相機。

- 2026-12-07 以 USB 連接的 iPhone，透過同一個轉接層檢查：
  - 匯入全部新錄影：複製 16 個 bundle（868 MB），約 30 秒，沒有被拒絕的項目，並保存手機的校正；
  - **Choose scans** 列出 16 筆，只複製勾選的兩筆；
  - 從頁面產生當天錄影的資料集，`.360` 由 USB 上的 MAX2 複製：13 個位置共 104 張影像、
    266,957 個點，104 張照片的位姿全部完成精修（0.90 px），耗時 87 秒。

  SplatRig Capture 之後提供的來源還沒有檢查。

</details>

### 從介面訓練

設定 `SPLATRIG_LICHTFELD` 或將 `LichtFeld-Studio` 加入 `PATH`。
選擇資料集後，依[訓練與評估](USAGE.zh-TW.md#訓練與評估)操作。

<details>
<summary>訓練選項、儲存空間與重訓</summary>

- **執行內容**：`LichtFeld-Studio --headless … -d <資料集> -o <工作資料夾>`，下面每一項設定都
  寫在指令上，所以結果不受訓練器預設值改變的影響。LichtFeld Studio 是 GPL-3.0；SplatRig 只把
  它當程式啟動，不包含它的任何部分。
- **設定**：列在掃描的按鈕下方，預設展開，分四組。包含訓練器選項以及
  SplatRig 的深度和評分設定。

  | 設定 | 訓練器選項 | 平常的值 |
  |---|---|---|
  | Steps（步數） | `-i` | 15,000 |
  | Step scale（步數縮放） | `--steps-scaler`；縮放整個 30,000 步的排程，並取代步數 | 不用 |
  | Colour detail（SH 階數） | `--sh-degree` | 3 |
  | Most splats（最多 splat 數） | `--max-cap` | 5,000,000 |
  | Image size（影像大小） | `-r`（auto、原尺寸、1/2、1/4、1/8） | auto |
  | Widest image（影像寬度上限） | `--max-width`，0 為不限 | 3840 |
  | Origin（原點） | `--centralize` | 照掃描的座標（`off`） |
  | File format（檔案格式） | `--export`（ply、sog、spz） | ply |
  | Exposure correction（曝光校正） | `--exposure-correction`、`--ppisp`、`--bilateral-grid` 或不用 | 曝光加區域格點 |
  | Mip filter（Mip 濾波） | `--enable-mip` | 關 |
  | Masks（遮罩） | `--mask-mode`，資料集有 `masks/` 時才加 | ignore |
  | Calibration correction | 關閉時加 `--no-calibration-correction` | 開 |
  | Keep images in memory（影像留在記憶體） | 關閉時加 `--no-cpu-cache` | 開 |
  | LiDAR depth（LiDAR 深度） | SplatRig 的 `--depth-mode`，可用 off、dataset 或 mesh | 關 |
  | Depth weight（深度權重） | 公制深度監督的 `--depth-weight` | 0.05 |
  | Hold out every Nth position（每 N 個位置留一個） | SplatRig 的 `--holdout-every`，0 為全部拿來訓練 | 0 |
  | Score every Nth photo（每 N 張評分一張） | 無；決定訓練後的評分，0 為不評分 | 1 |

  - 原點選「照掃描的座標」以外的值，場景會離開掃描的座標，不再和 LiDAR 點雲對齊。
  - 訓練器不會接受的值，在按下 Train 時就會被拒絕並說明原因。
  - 上一次開始訓練時的設定存在 `<output-root>/console.json`，下次會再帶出來，重啟後也一樣。
  - 色彩使用無 EXIF 的 8-bit PNG。尚未提供法向量監督。
  - [網格深度與整個位置留出](DEPTH.zh-TW.md)可以分開使用或同時開啟。
- 訓練可排在製作資料集之後。成功後才顯示[輸出檔案](USAGE.zh-TW.md#找到輸出檔案)。失敗時查看 `.splat-failed/train.log`。
- **空間**：輸出位置的可用空間少於「每個允許的 splat 1 kB」時拒絕執行：500 萬個就是 5 GB。
  500 萬個 splat 時，場景 1.2 GB，
  訓練器的專案檔 1.7 GB，改寫時會暫時多一份。匯出後專案檔會刪除（`train --keep-project` 保留，可在 LichtFeld
  接續訓練）。
- **重訓與刪除**：**Train again** 寫到 `<錄影>/splat-2`，舊的場景保留；顯示的是最新的。
  訓練之後又重做資料集時，新資料集是 `<錄影>-2`，場景留在 `<錄影>`，掃描會註明場景是舊資料集的。
  **Delete 3DGS scene** 刪除場景、保留資料集。**Delete dataset** 清掉資料夾裡資料集工作寫出的內容，
  保留裡面的 `splat` 資料夾（以及你自己放在那裡的 `mesh` 資料夾）。刪除掃描會把整個資料夾移到「最近刪除」。
- **Open the scene** 在執行介面的電腦上啟動 `LichtFeld-Studio -v splat.ply`。需要桌面環境；
  沒有時請自行開啟該路徑。
- 訓練中**關閉介面**會停止訓練器、刪掉它已寫出的部分，不會發布任何結果；
  `<錄影>/.splat-work` 裡留著記錄檔。

</details>

<details>
<summary>評分、指令列選項與實測耗時</summary>

- **評分**：場景就位後，從每 N 張照片的相機位置渲染場景，再和照片比較（`evaluate.py`）。
  SplatRig 不渲染：由 `LichtFeld-Studio eval splat.ply -d <資料集> --eval-all` 來做，影像大小、
  遮罩、原點和 mip 濾波都和訓練時一樣，每張照片得到 PSNR、SSIM、LPIPS。
  - `evaluation/index.html` 是報表，由 **Quality report** 開啟：整組的分數、沿拍攝路徑的 PSNR
    （每張照片和每個位置的平均）、照片的分布、各鏡頭，以及分數最低的 12 張和 4 張典型照片
    （第 25、50、75、95 百分位）與渲染的對照。`evaluation.json` 是整組和各鏡頭的分數，
    `photos.csv` 每張照片一列，`views/` 是對照圖，`evaluation.log` 是訓練器的輸出。
  - 對照圖來自只跑這幾張照片的第二次執行，所以訓練器不必替每張照片都寫一張圖（1600 px 時
    每張約 8 MB）。
  - 預設分數衡量場景與訓練照片的吻合程度。設定留出位置後只評留出的照片。
    評分使用匯出的場景，不含每張照片的曝光模型，因此照片間的曝光差異會扣分。
    遮罩內的像素維持不計分。
  - 第二個 PSNR 是把渲染對齊照片後再量的。造成差異的因素很多，包含位姿與時間誤差。
  - 每 N 張是照檔名順序數的。如果這樣每次都落在同樣的鏡頭上（8 個鏡頭取每 8 張），會改用下一個
    能涵蓋所有鏡頭的 N。
  - 評分失敗時場景維持原狀，完成的工作會說明原因，記錄檔留在 `splat/.evaluation-failed`。
  - `splatrig evaluate <場景資料夾>` 可替還沒有評分的場景評分，例如這個步驟出現之前訓練的
    （`--every`、`--worst`、`--replace`、`--dataset`、`--trainer`）。
- 完整選項見 `splatrig train --help` 和 `splatrig evaluate --help`。
- 2026-12-09 以 LichtFeld Studio `db1fa62f2`、RTX 5070 檢查，資料是 91 個位置的手機掃描
  （728 張影像，1600 px）：
  - 指令列、平常的設定：5,000,000 個 splat，386 秒，`splat.ply` 1.24 GB；訓練後資料集資料夾
    沒有變動；
  - 從頁面、步數縮放 0.25、2,000,000 個 splat、spz、開 mip 濾波：7,500 步，173 秒，
    `splat.spz` 33 MB；訓練中頁面顯示目前步數，結束後設定有再帶出來；
  - 頁面在 1280 px 與 390 px 寬度下檢查過。
  - 沒有用真的訓練器檢查的：排在資料集工作後面的訓練，以及訓練中關閉介面。這兩項在測試裡
    用替身訓練器涵蓋。
- 評分於 2026-12-10 以同一版訓練器和 GPU 檢查，資料是 312 個位置的掃描（8 個鏡頭共 2,496 張
  影像，1600 px）和它 5,000,000 個 splat 的場景：
  - `splatrig evaluate` 評完全部 2,496 張花了 898 秒，當時 GPU 還有別的工作在用（訓練本身是
    380 秒）：PSNR 29.56 dB、SSIM 0.941、LPIPS 0.250，對齊後 PSNR 30.23 dB。`evaluation/` 共
    118 MB，幾乎都是那 16 張對照圖。分數最低的照片都對著霧面玻璃隔板。
  - 第一次執行時，共用的 GPU 一度沒有記憶體，訓練器跳過了 12 張。現在被跳過的照片會單獨再評
    一次；這個第二次嘗試只用替身訓練器跑過。
  - `splatrig train` 用 300 步加 `--score-every 8`：訓練後評了 278 張，實際是每 9 張一張，
    好讓 8 個鏡頭都評到，花了 76 秒。
  - 報表在 1280 px 與 390 px 寬度、淺色與深色下檢查過；介面裡掃描的分數那一行、
    **Quality report** 和 Scoring 設定也在這兩種寬度下檢查過。
  - 沒有用真的訓練器檢查的：從頁面開始的訓練一路跑完評分步驟。測試裡用替身訓練器涵蓋。

</details>

## MAX2 安裝的陀螺儀校正

### 介面引導式校正

接上 MAX2，選 **Devices → Calibrate the rig → Start calibration**。

1. 靜止三秒。
2. 依提示左右轉、上下傾、左右滾。
3. 再靜止兩秒，等候 **Good calibration** 或依提示補做動作。

支架變動後需重新校正。即使校正通過，曝光時間仍標為暫定。

<details>
<summary>動作門檻、取消與校正檢查</summary>

- 引導使用 LiDAR IMU。靜止時低於 4°/s，依序繞 +Z、+Y、+X 軸轉動，每軸累積 360°、峰值至少 90°/s。
- 最弱軸比值低於 0.1 時提示補做動作，擬合低於 0.05 時標為偏弱。
- **Good calibration** 需陀螺儀相關係數至少 0.99、沒有偏弱軸且量到相機位移。離線擬合也會檢查殘差和槓桿臂。
- 停止或按 **Cancel calibration** 會保留錄製，之後可選 **Use as calibration**。引導上限為 120 秒。

</details>

### 方法

<details>
<summary>陀螺儀對時與相機位移估計</summary>

將 MAX2 與 LiDAR 剛性固定在一起，錄約 30 秒：開頭與結尾保持靜止，中間繞三個軸
轉動，然後執行 `tools/splatrig-ros calibrate-gyro <capture> --output <dir>`。
MAX2 的 GPMF 陀螺儀（GYRO，約 790 Hz，ORIN `ZXY`）與 Mid-360S IMU（200 Hz）量測
同一個轉動：時鐘偏移以 |ω| 相關性最大化求得，再以旋轉後的向量殘差精修；旋轉為
Σ l cᵀ 的正交極分解因子，拒絕鏡射並回報最弱的奇異值。兩邊陀螺儀都先做 ±4 ms
視窗平均；單純線性內插會讓偏移偏向內插雜訊較小的取樣相位，誤差最多 1.6 ms。

MAX2 影像軸相對 GPMF 軸的關係已確認一次：在靜止全景中依四個水平候選方向投影
LiDAR 深度邊緣，結果為前方 = −Y、下方 = −Z、右方 = −X（儲存順序 Z、X、Y）。
IORI 全程為單位旋轉，代表儲存的影像方向固定於相機。

`process-capture --calibration calibration.json` 會使用該旋轉，並對每段錄製重新做
|ω| 相關以取得該段的時鐘偏移；相關性低於 0.9 時改用錄影指令時間並註明。
LiDAR datagram 的錄製（例如手機 bundle）則會直接拒絕：它只靠檔名認出影片，而 MAX2
在格式化或換卡後會重複使用檔名，相關性低可能代表拿到錯的影片。2026-12-07 兩段手機
掃描配上正確影片時分別是 0.998 與 0.999；配上另一段掃描的影片時只有 0.40，10 秒內就被
拒絕，沒有寫出資料集。
相機位移由同一段錄影的加速度計算出。設備鎖死時，兩點測到的比力相差 α×r + ω×(ω×r)；
重力和設備本身的加速度會互相抵消。計算步驟：
- 兩個加速度計都取 ±15 ms 的盒狀平均。
- MAX2 的讀數轉到 LiDAR 座標軸，並依時鐘偏移對齊時間。
- α 由 Mid-360 陀螺儀的中央差分求得。
- 以最小平方法解出 r（MAX2 IMU 減 Mid-360 IMU），同時解出一個固定的偏差差值。
- 相機位移 = r 加上 Mid-360 IMU 在 LiDAR 座標中的位置。

以下三個條件都成立時才採用結果：
- 錄影前後兩半各自算出的 r 相差在 2 cm 內；
- 殘差小於訊號的一半；
- 每個方向都有轉到。

否則 `camera_offset_m` 為 null，原因寫在 `lever_arm.reason`。沒有給 `--camera-offset`
時，`process-capture` 會使用 `camera_offset_m`；在介面按 **Use as calibration** 後也會
自動填入。以下兩點尚未建模，所以輸出仍標示為暫定：
- 用 MAX2 的 IMU 位置代替鏡頭中心，兩者在相機內部的距離（約 1–3 cm）未知；
- Mid-360 IMU 的位置採用 Mid-360 公開的數值，尚未針對 Mid-360S 確認。

</details>

<details>
<summary>三次支架安裝的量測結果</summary>

第一個安裝的量測結果：|ω| 相關性 0.9996，殘差為訊號 RMS 的 2.2%，相機影片時間比
錄影指令確認晚 95.8 ms；最弱的軸幾乎沒有轉動（奇異值比 0.013）。合成資料下，
此方法求得的偏移誤差在 0.2 ms 內、旋轉誤差在 0.04° 內。目視檢查轉動過程中，
重投影的 LiDAR 深度邊緣都落在靜態結構上；這並非量化後的精度。

第二次安裝（2026-11-16，35 秒旋轉錄影）：
- 陀螺儀：|ω| 相關性 0.998，殘差 4.5%，最弱軸 0.081。
- 相機位移 (−0.073, 0.020, 0.074) m，也就是 MAX2 在 LiDAR 後上方。
  - 前後兩半相差 3.6 mm。
  - 加速度殘差 0.065（訊號 RMS 0.259 m/s²）。
  - 方向強度 0.90。
- 以全景照片獨立驗證：
  - 方法：把 4 m 內的 LiDAR 深度邊緣投影到 14 張關鍵幀全景，計算邊緣處的影像梯度。
  - 分數：此位移 2.44，「正上方」(0, 0, 0.083) 為 2.17，零位移 1.56。
  - 以 2 cm 間距的網格搜尋，最佳值在 (−0.08, 0.02, 0.10)。X、Y 一致；Z 高 2.6 cm，
    在未建模的 IMU 與鏡頭距離範圍內。
- 模擬的剛體旋轉中，解算誤差在 3 mm 內。

第三次安裝（2026-12-02，介面引導式校正，錄影 73 秒）：
- 陀螺儀：|ω| 相關性 0.9988，殘差 4.2%，最弱軸 0.285。
  - 第一次安裝的最弱軸為 0.013，第二次為 0.081：引導中「再多轉一點」的步驟有效。
  - 時鐘比錄影指令回應晚 97.8 ms。
- 安裝方向：MAX2 正立，前鏡頭朝 LiDAR −Y，與第二次安裝差 90°。
- 相機位移 (0.012, −0.004, 0.128) m，幾乎在 LiDAR 正上方。
  - 前後兩半相差 5.0 mm。
  - 加速度殘差 0.106（訊號 RMS 0.363 m/s²）。
  - 方向強度 0.62。
- 以一段 21 秒、走 3 m 的掃描獨立驗證（14 張關鍵幀全景、112 張影像），方法同上，
  深度邊緣取 5 m 內：
  - 分數：此位移 2.24，(0, 0, 0.083) 為 1.97，第二次安裝的位移 1.84，零位移 1.48。
  - Z 方向的分數在量到的 12.8 cm 處最高。
  - 先以 2 cm、再以 5 mm 間距搜尋，最佳值在 (0.012, 0.016, 0.123)：X 一致，Y 差
    2 cm，Z 差 0.5 cm。

</details>

## GLIM 串接

`process-capture` 會離線執行 GLIM。手動重播請用未占用的 ROS domain，
避免混入即時 IMU 資料。只有修正後的 `traj_*` 軌跡可標為 `final`。

<details>
<summary>轉換 bag 與匯入軌跡</summary>

GLIM 讀取含逐點時間欄位的 PointCloud2，不讀 Livox CustomMsg。
`splatrig glim-bag <bag> --output <dir>` 寫出 `<dir>/bag`，內含 `/livox/points`
（x、y、z、intensity，以及相對標頭時間的 `t` 秒數；排除無回波點）與未改動的
IMU 訊息；原始 bag 不會被修改。請相應設定 GLIM 的 `points_topic`／`imu_topic`，
並將 `acc_scale` 設為 9.80665。`conversion.json` 中的 MID-360 IMU 偏移取自公開的
MID-360 配置，尚未針對 Mid-360S 驗證。`splatrig import-trajectory traj_imu.txt
--revision N --status final --frame imu --output <dir>` 將 GLIM 的 TUM 軌跡以精確
整數奈秒轉為 `trajectory.jsonl`；只有閉環後的 `traj_*` 檔可標為 `final`，
`odom_*` 不可。

以 GLIM PPA 的 CPU 套件（`ros-jazzy-glim-ros` 1.2.2）測試；其 GPU 套件針對
CUDA 12.6／13.1，尚未在此 RTX 50 系列 GPU 上嘗試。

```sh
splatrig glim-config --output runs/glim-config        # CPU 模組、Livox topic、acc_scale
splatrig glim-bag "$HOME/captures/scan/lidar" --output runs/glim-input
ROS_DOMAIN_ID=73 ros2 run glim_ros glim_rosbag runs/glim-input/bag --ros-args \
  -p config_path:=$PWD/runs/glim-config -p dump_path:=$PWD/runs/glim-dump -p auto_quit:=true
splatrig import-trajectory runs/glim-dump/traj_imu.txt --revision 1 --status final \
  --frame imu --output runs/trajectory
```

請使用未被佔用的 `ROS_DOMAIN_ID`：`glim_rosbag` 也會訂閱即時 topic，
執行中的驅動曾把當下的 IMU 訊息混入離線處理。59 秒靜止 bag 以 4.4 秒處理完成，
IMU 位姿與第一筆位姿的差距在 7.9 mm 與 0.31° 以內。靜止漂移不代表移動時的精度。

</details>

## 處理錄製資料

依[處理步驟](USAGE.zh-TW.md#處理既有錄製)執行。下載時讓相機保持喚醒，
或用 `--video` 指定 `.360` 原檔。可在 `process.json` 檢查對時與排除的樣本數。

若加速度計擬合沒有提供相機中心，以 `--camera-offset X Y Z` 輸入實測值，
單位為公尺，採 LiDAR 座標。手動指定安裝角度時，搭配 `--camera-ypr YAW PITCH ROLL`
輸入度數並省略 `--calibration`。基準為前方沿 LiDAR +X、影像上方沿 +Z，
yaw 轉向 +Y、pitch 向上、roll 繞前方軸。兩種方式在獨立驗證前都維持
`uncalibrated` 設備狀態與 `provisional` 相機時鐘。各階段開始時會寫入 stderr，
成功後才發佈結果目錄，失敗則保留 `.<run>-failed` 供診斷。

<details>
<summary>處理階段、時鐘擬合與 MAX2 解碼</summary>

1. 匯入帶時間戳記的點和 IMU 資料、建立 GLIM bag 與設定，預設在 ROS domain 73
   離線執行 GLIM，再匯入 `traj_imu.txt`。接著在 SLAM 位姿之間加入
   [IMU 取樣率位姿](DEPTH.zh-TW.md#重播前的-imu-插值)，`--no-imu-poses` 可關閉。
2. 下載唯一新增的 MAX2 `.360` 檔，或以 `--video` 指定本機檔案。錄影時無法下載。
   若收到的資料短於相機宣告的 `Content-Length`，會移除不完整檔案並報錯。下載時請讓相機保持喚醒。
3. 角速度相關係數預設達 0.9 時採用陀螺儀估出的時間差。未達標時，若來源允許，
   則使用錄製程式估計的起始時間。要求時鐘擬合成功的匯入介面會拒絕無法確認配對的影片。
4. 選幀、解碼全景、組裝有時間資訊的工作階段。軌跡範圍外被排除的點與全景數量記在
   `session-panorama/assembly.json`。預設 `lens` 視角直接取自原始立方體面。
5. 估計設備遮擋、為點雲上色、匯出資料集並寫出適用的遮罩。選用的 COLMAP 位姿微調
   在產生[深度圖](DEPTH.zh-TW.md)前執行。各階段、耗時、時鐘擬合與位姿來源見 `process.json`。

`splatrig max2-frames scan.360 --output runs/panoramas` 由兩條 5888×1920 的 MAX2 影像軌（LEFT／FRONT／RIGHT
與 DOWN／BACK／TOP；切掉分割面中線處 64 px 的鏡頭重疊區）重建等角立方體，
並把每 N 個原始幀轉成 equirectangular 影像。時間戳取自封包 PTS，為整數奈秒的影片時間。
直接切割會在近物處留下明顯的拼接視差。每一列立方體面會補上 ffmpeg 讀取時預期的 2 px
邊框（見下方「直接從立方體面切視角」）。

首次執行（桌上靜止、21 秒）：LiDAR 無空缺、GLIM 179 筆位姿、39 張全景中 33 張落在
軌跡內、198 張 cube 視角與暫定 COLMAP 模型，耗時 72 秒。以 LiDAR 反射率與全景亮度
相關性搜尋 yaw 的結果不明確（−25° 為 0.215、−135° 為 0.208），未採用。

</details>

### 資料集品質步驟

預設移動達 0.15 m 或轉動達 10° 後，程式會比較接下來 0.5 秒內的影格模糊程度。
選幀紀錄見 `process.json` 的 `steps.keyframes`。

<details>
<summary>選幀、模糊門檻與耗時</summary>

- **速度**：`process.json` 會記錄每個步驟的秒數（`seconds_by_stage`）。以下步驟改為多核心
  執行，輸出不變：
  - 從全景切視角：每張全景一個 ffmpeg，多張同時處理。抽查的影像與逐張執行逐位元組相同。
    `process-capture` 後來改為一次 ffmpeg 直接從錄影切出所有視角（見下方「直接從立方體面
    切視角」）。
  - LiDAR 體素地圖：點檔依紀錄分段處理，再依原順序合併。體素、順序、點數、顏色與最近回波
    時間完全相同；質心差異 3e-15 m。
  - COLMAP 配對的可見性：各視角以多個行程計算。
  - SAM：沒有人框也沒有操作者區域的影像不跑。
  - 在 2026-12-02 一段 37 秒的掃描（30 個全景、240 個視角）：
    - 切視角從 89 秒降到 19 秒；
    - 體素地圖從 36 秒降到 5 秒；
    - 挑選配對從 14 秒降到 3 秒。

- **選幀**：沿 GLIM 軌跡選幀，不再固定每 N 幀取一張。
  - 設備移動 0.15 m（`--spacing`）或轉動 10°（`--spacing-deg`）後，就該取下一張。
  - 在接下來 0.5 秒（`--window`）內的幀中，保留預期模糊最少的一幀。
  - 所以站著不動只會得到一張，不會有幾十張重複的。
  - 每一幀的模糊量以資料集視角的像素預估：轉速（取自軌跡）× 曝光時間（GPMF `SHUT`，每個
    影片幀一個值）× 焦距。超過 0.75 px（`--max-blur`）或轉速超過 60°/s（`--max-turn`）的幀
    一律不取。MAX2 在辦公室掃描時選的快門是 1/1250 秒，換算約 56°/s；1/300 秒則是 13°/s。
  - 影片沒有曝光時間時，沿用原本固定的 30°/s。
  - `process.json`（`keyframes`）記錄曝光時間、由此得出的轉速上限，以及入選幀的預期模糊量。
  - 不再固定 30°/s 的原因：2026-12-07 的掃描因此少了 29 個拍攝位置，而當時的曝光是
    1/1250 秒，在 30°/s 下只模糊 0.4 px。
  - 以 2026-12-03 11:58 的 console 掃描驗證（可用影片幀 812 幀，曝光 1/960 到 1/1315 秒），
    用三種設定各跑一次完整流程：

    | | 固定 30°/s | 固定 90°/s | 0.75 px、上限 60°/s |
    |---|---|---|---|
    | 拍攝位置 | 19 | 37 | 35 |
    | 不能用的影片幀 | 382 | 0 | 69 |
    | COLMAP 成功定位的視角 | 152/152 | 296/296 | 280/280 |
    | 平均重投影誤差 | 0.83 px | 0.93 px | 0.92 px |

    - 同一批點被更多照片看到時，平均誤差本來就會上升，慢速的全景也一樣（15°/s 以下的從
      0.86 px 變成 0.95 px）。在 90°/s 那次裡，45 到 60°/s 的全景只比 15°/s 以下的差
      0.05 px；超過 60°/s 的兩張差 0.16 px，匹配點也少了三分之一。
    - 捲簾快門：讓每個視角各自求解，再把它和同一張全景的方向差對轉速做迴歸（最高
      66°/s）。沒有任何視角的時間差超過 0.6 ms；若感光元件 15.2 ms 的讀出時間沒被修正，
      水平視角和往上 40° 的視角之間應該差 3 ms。可見相機在寫入影片前已經修正過。
    - 以同樣設定各訓練一次，各自每 7 張留一張做測試：19 個位置的是 PSNR 30.05、SSIM 0.941、
      LPIPS 0.196；35 個位置的是 30.90、0.946、0.206。兩者的測試影像不同，而且較大的那份
      影像將近兩倍、迭代次數卻一樣，所以這只能說明較快的幀沒有造成傷害，還看不出明確的好處。
    - 尚未驗證：超過 66°/s 的轉速、比 1/800 秒更長的曝光，以及用兩種選法共同的測試視角做比較。
  - `--every N` 可改回固定間隔。
  - 間距原本是 0.3 m／20°；一段 31 秒的桌面錄影只選出 11 幀（55 張影像），不夠訓練，所以減半。
  - 選幀現在在立方體轉換之前進行，沒選到的幀只解碼、不做轉換；輸出影像與舊流程逐位元組相同。
  - 同一段錄影取更多位置：這個時間視窗和間距一樣會限制張數。在 2026-12-03 11:58 的主控台
    擷取（28 秒、走了 5.5 m）上，只把間距減半是 52 個位置（原本 35 個），
    `--spacing 0.075 --spacing-deg 5 --window 0.25` 是 68 個。
    - 用同一組測試視角比較 2026-12-03 的兩筆主控台擷取：加密的位置處理一次（視角全部
      註冊，0.97 與 1.01 px）。一份資料集只留每隔一個的位置，另一份全留，兩者位姿相同、
      測試視角相同。7,000 步各訓練兩次，14,000 步各一次：

      | | 11:58，34 個位置 | 11:58，68 個 | 13:17，39 個位置 | 13:17，78 個 |
      |---|---|---|---|---|
      | 測試視角 | 39 | 39 | 45 | 45 |
      | PSNR，7,000 步 | 30.86、30.88 | 31.32、31.36 | 30.92、30.94 | 31.17、31.19 |
      | LPIPS，7,000 步 | 0.205 | 0.214 | 0.215 | 0.223 |
      | PSNR，14,000 步 | 31.01 | 31.59 | 31.16 | 31.42 |
      | LPIPS，14,000 步 | 0.193 | 0.208 | 0.204 | 0.218 |
      | 渲染有、照片沒有的邊緣 | 0.68% | 0.32% | 0.48% | 0.22% |
      | 處理時間 | 199 秒 | 371 秒 | 202 秒 | 439 秒 |

    - 倒數第二列是 7,000 步時，渲染中的強邊緣在照片 3 px 內找不到對應邊緣的比例。
    - 7,000 步時，39 張中有 29 張、45 張中有 30 張分數較高；最低的十張平均從 27.2 升到
      28.2、從 27.3 升到 28.0。
    - 從渲染看到的：桌面、牆面和天花板燈上方的深色碎點、吊飾周圍的飛濺、線材周圍的拖影，
      位置變多後消失或變淡。螢幕畫面、霧面玻璃上的反光，以及掃描途中畫面改變的手機螢幕
      看起來一樣。
    - 位置較多的 LPIPS 在兩種步數下都較高：渲染略為柔和。在 13:17 那筆上，39 個位置訓練
      14,000 步的 PSNR 和 78 個位置訓練 7,000 步相同，LPIPS 還更低。
    - 13:17 那筆掃描時操作者坐著的那張椅子，扶手在兩份資料集裡都糊掉：椅子跟著操作者
      轉動，而遮罩只蓋住人。11:58 那筆裡操作者旁邊的椅子，扶手被畫成好幾根，原因尚未
      確定。
    - 預設值沒有改。尚未驗證：走動的掃描、超過 14,000 步，以及比這更密的位置。

</details>

<details>
<summary>近距離回波、視圖配置與立方體面取樣</summary>

- **近距離點**：距離感測器 0.6 m 內（`--min-range`）的 LiDAR 點，不放進掃描資料和
  `points.ply`，數量記在 `assembly.json` 的 `points_near_sensor`。這些點是拿設備的人、
  支架和線材。
- **以鏡頭分組的全解析度視角**：MAX2 的兩顆鏡頭朝向球面 +Z 與 −Z，接縫在 z = 0 的大圓上。
  這條接縫正好穿過 cube 的右、左、上、下四個視角中間，兩顆鏡頭在那裡亮度不同、近物視差
  也對不上。
  - 預設版面 `lens` 在每顆鏡頭內各切出四個 80° 的視角：正前、左右各 40°、往上 40°，每個
    都離接縫至少 8.4°。`process.json` 記錄每個視角的 `seam_margin_deg`，跨過接縫時為負值。
  - 每個視角是獨立的 COLMAP 相機，訓練器可以分別補償兩顆鏡頭的曝光（LichtFeld `--ppisp`）。
  - 全景以 7680 px 解碼（`--width`），保留 MAX2 原有的每度約 21 px；之前用 3840 px 只剩一半。
    視角大小為 1600 px（`--size`）。
  - 仍可用 `--layout cube-no-down`（五個 90° 的 cube 視角）或 `cube`。
- **直接從立方體面切視角，並讀在像素真正的位置**：先前有兩個讀取誤差讓每個視角的內容
  偏移，中間多一層全景圖也讓畫面變軟。
  - 相機的立方體面沒有邊框：面與面交界兩側的像素是直接相接的。在前方面與上方面的交界，
    兩側最靠邊的那一列差異最小，越往內的列差異越大。ffmpeg 的 v360 讀的是影音網站使用的
    版面，每一列面的外側各有 2 px 邊框。照錄影原樣去讀，每個面在跨列方向小了 0.2%、
    沿列方向小了 0.07%，視角跨過不同列的兩個面時內容會跳 4 個面像素：前方到上方，以及
    後方到左右兩側。換算到 1600 px 的視角，每個視角的邊緣最多偏 2 px，`front-up`、
    `back-left`、`back-right` 在離中心 5 度的地方有一道 3 px 的斷階。`max2.py` 現在會
    補上邊框，以最近的像素填滿，並先把色度提升到全解析度，讓每個平面得到相同的邊框。
  - v360 讀全景圖時還會把最外側的像素中心當成視野邊緣
    （[資料格式](FORMAT.zh-TW.md#equirectangular-全景影像)）。7680 px 時，`back` 與
    `back-up` 的正中間因此有一道 0.8 px 的斷階。現在把輸入視野標示為少一個像素。
  - 以像素值編碼自身位置的原尺寸影像量測：兩項修正後，從立方體面到全景、立方體面到
    視角（以前方面檢查），以及全景到視角，v360 讀取的位置與模型相差都在 0.04 px 以內。
    每次轉換前都會探測這兩項慣例，不符就拒絕轉換。
  - `process-capture` 直接從立方體面切視角（`panorama-views.json`：`pixels_from`）：
    對相機錄下的像素只做一次 Lanczos 重取樣。先前是先以線性內插轉成全景、存成 JPEG，
    再重取樣一次。全景圖仍會輸出，點雲上色與人物遮罩會用到。
  - 2026-12-03 11:58 的 console 掃描，68 個位置，各欄使用相同的影片幀，並各自以該組照片
    重新微調位姿。以每隔一個位置訓練 7,000 次、各兩次，保留相同的 39 個視角不參與訓練：

    | | 原流程 | 從立方體面切、照舊讀取 | 從立方體面切、補上邊框 |
    |---|---|---|---|
    | 照片銳利度（Laplacian 變異數） | 54.6 | 82.7 | 82.7 |
    | 算繪銳利度 | 45.4 | 60.3 | 61.0 |
    | COLMAP 重投影誤差 | 0.975 px | 0.987 px | 0.940 px |
    | PSNR | 30.90、30.87 | 30.63、30.57 | 31.03、31.05 |
    | 訓練器對齊後的 PSNR | 32.13、32.10 | 32.00、31.92 | 31.94、31.95 |
    | LPIPS | 0.206 | 0.224 | 0.215 |
    | 照片與算繪同樣模糊後的 PSNR（σ 1.5 px、不套遮罩） | 27.90、27.89 | 27.92、27.85 | 28.07、28.10 |

    - 每一欄都是和自己的照片比，照片越銳利越難吻合：只改成從立方體面切，PSNR 降低
      0.29 dB、LPIPS 升高，但算繪銳利了三分之一。同樣模糊後，前兩欄分數相同。
    - 第二欄到第三欄的差別就是邊框，照片銳利度相同：+0.44 dB；訓練器對保留視角做對齊
      所得到的增益也從 1.36 dB 降到 0.91 dB。
    - 依視角看第一欄到第三欄：`back-left` +1.15 dB、`back-up` +0.71、`back-right`
      +0.27、`front` −0.63、`front-right` −0.34，其餘在 0.1 以內（每個視角約五張，
      標準誤差 0.33 dB）。39 個視角中有 18 個 PSNR 上升。
    - 沒有任何保留視角比先前明顯多出「算繪有、照片沒有」的邊緣或吻合不良的面積；有一個
      變少。
    - 和較銳利的照片相比，LPIPS 仍高於第一欄。增加訓練次數能否拉近，尚未量測。
  - 2026-12-03 兩筆 console 掃描的端到端結果，選項與上方位置密度試驗相同（68 與 78 個
    位置，以每隔一個位置訓練 7,000 次、各兩次，前後保留相同的視角）。人物遮罩與位姿由
    每次執行各自產生，所以同一筆掃描的兩欄之間略有不同：

    | | 11:58 修改前 | 11:58 修改後 | 13:17 修改前 | 13:17 修改後 |
    |---|---|---|---|---|
    | 保留視角 | 39 | 39 | 45 | 45 |
    | 照片銳利度 | 54.6 | 82.7 | 55.1 | 84.2 |
    | 算繪銳利度 | 45.4 | 60.7 | 42.5 | 57.6 |
    | COLMAP 重投影誤差 | 0.973 px | 0.944 px | 1.012 px | 0.989 px |
    | PSNR | 30.86、30.88 | 30.90、30.91 | 30.92、30.94 | 31.19、31.20 |
    | 訓練器對齊後的 PSNR | 32.05、32.07 | 31.79、31.79 | 32.14、32.16 | 32.06、32.06 |
    | LPIPS | 0.205 | 0.214 | 0.215 | 0.224 |
    | 同樣模糊後的 PSNR（σ 1.5 px、不套遮罩） | 27.97、27.92 | 28.02、28.06 | 30.48、30.50 | 30.89、30.87 |
    | 切視角 | 38 秒 | 20 秒 | 43 秒 | 24 秒 |

    - 39 個視角中 21 個、45 個視角中 28 個 PSNR 上升。`front` 視角在兩筆掃描都降低
      （−0.58 與 −0.42 dB，各約五張）；原因尚未確定。
    - 13:17 那筆的處理時間為 396 秒，先前 439 秒。切視角與 COLMAP（177 秒，先前 208 秒）
      變快；以全解析度色度輸出全景並用來為點雲上色，合計多 6 秒。11:58 那次執行時 GPU
      同時在跑訓練，總時間不列入比較。
    - 每個保留視角都做了前後比對。13:17 那筆有兩個 `back-left` 視角多出「算繪有、照片
      沒有」的邊緣，兩者的差異都落在被遮罩的操作者範圍內，那裡不參與訓練。其餘視角沒有
      明顯增加這類邊緣或吻合不良的面積。
    - 放大 5 倍看，兩條影像軌的面交界處仍有一道很淡的色調差；畫面內容是對齊的。
  - 本文件中早於此項的量測，都是在舊讀法的照片上做的。

</details>

<details>
<summary>鏡頭中心與視差測試</summary>

- **每顆鏡頭各有自己的中心**：兩顆鏡頭相距 34 mm，前方視角和後方視角並不是從同一點拍的。
  - 數值來源：影片內的出廠校正，MP4 box `moov/udta/GPMF` 裡的 GPMF `SHFZ`（這台 MAX2 為
    −34.2 mm）。由 `max2.py` 讀取，記在 `process.json` 的 `panoramas.lens_baseline_m`。
  - 影響：`rig.json` 多了 `panorama.lens_baseline_m`，每個 `lens` 視角放在相機位置的前方或
    後方 17 mm；相機位置現在指的是兩顆鏡頭的中點。位姿微調的 rig 也保留這個間距。
  - 影片沒有標示間距，或數值不在 10 到 80 mm 之間時，照舊以單一中心處理。
  - 以 2026-12-07 的手機掃描驗證（41 張全景、328 個視角），全景、遮罩和軌跡都相同，只差
    有沒有間距：

    | | 單一中心 | 每顆鏡頭一個中心 |
    |---|---|---|
    | 平均重投影誤差 | 0.954 px | 0.901 px |
    | 與 LiDAR 位姿的中心差，中位數 | 21.4 mm | 19.3 mm |
    | 與 LiDAR 位姿的中心差，最大值 | 39.2 mm | 31.4 mm |

    - 讓 COLMAP 自由擺放視角時，後方視角落在前方視角後面 33.5 到 34.7 mm，前方視角彼此
      相差不到 1.5 mm。
    - 固定間距後，照片本身就帶有尺度，結果是 LiDAR 尺度的 0.961 倍；資料集仍採用 LiDAR 的
      尺度。
    - 2026-12-03 的 console 掃描（35 張全景、280 個視角）從原始影片重新處理：原本 1.038 px，
      加上間距後 0.944 px；與 LiDAR 位姿的中心差中位數從 11.8 mm 變成 10.4 mm。先前那次
      處理也早於跨接縫的人物遮罩，所以這組對照不只差在間距。
    - 以 2026-12-07 的兩份資料集實際訓練（328 張影像和遮罩都相同，只差位姿）：LichtFeld
      `db1fa62f2`、7,000 次迭代、`--mask-mode ignore`、每 7 張留一張做測試，各跑兩次。

      | | PSNR | SSIM | LPIPS |
      |---|---|---|---|
      | 單一中心 | 28.68、28.68 | 0.943 | 0.225 |
      | 每顆鏡頭一個中心 | 30.00、29.94 | 0.952 | 0.215 |

    - 尚未驗證：跨過接縫的視角（維持在中點）。
    - 試過讓 COLMAP 一併調整 rig，結果不採用。開啟 `ba_refine_sensor_from_rig` 後，各視角
      之間的相對位姿最多變動 0.15° 和 4 mm，而且每筆掃描變動的方向不同。影像、遮罩和軌跡
      都相同，只差 rig 固定或調整，訓練方式同上，各跑兩次：

      | 掃描 | 測試視角數 | PSNR，rig 固定 | PSNR，rig 調整 | LPIPS |
      |---|---|---|---|---|
      | 2026-12-07 的手機掃描，69 個位置 | 79 | 30.80 | 30.69 | 0.225、0.225 |
      | 2026-12-03 11:58 的 console 掃描，35 個位置 | 40 | 30.88 | 31.08 | 0.209、0.208 |
      | 2026-12-03 13:17 的 console 掃描，35 個位置 | 40 | 31.14 | 31.22 | 0.216、0.216 |

      - 同一種設定的兩次訓練最多相差 0.04 dB。
      - 第一筆掃描中，後方鏡頭的測試視角低了 0.29 dB。
      - 平均重投影誤差分別從 0.942 變成 0.942 px、從 0.922 變成 0.908 px、從 0.944 變成
        0.937 px。
      - 這三筆掃描中，照片本身的尺度是 LiDAR 的 0.986、1.121 和 1.041 倍。資料集裡的鏡頭
        間距會跟著這個比例縮放，所以分別是 33.7、38.3 和 35.6 mm。
      - 這幾份資料集沒有 LiDAR 點的顏色，分數因此低約 0.1 dB：第一筆掃描由流程產生的資料集
        是 30.92。
  - 2026-11-16 的桌面掃描：26 幀產出 208 張影像（原本 135 張），全程 155 秒、4.5 GB
    記憶體，資料集 634 MB。
  - LichtFeld 訓練 30k 次、100 萬個 Gaussian、`--mask-mode ignore`、每 8 張保留 1 張測試：
    保留的正前視角 PSNR 23.68／SSIM 0.877／LPIPS 0.293，原本的 cube 版面為
    17.87／0.628／0.438（26 張對 4 張）。
  - 每幀有 8 個視角時，`--test-every 8` 只會抽到正前視角；用 `--test-every 7` 才會輪流抽到
    每個視角。

</details>

<details>
<summary>設備、操作者與人物遮罩</summary>

- **遮罩**：`dataset/masks/<影像檔名>` 以 0 表示忽略、255 表示可用，這是 COLMAP、nerfstudio
  與 LichtFeld 的慣例。LichtFeld 訓練時加 `--mask-mode ignore`；原版 3DGS 訓練器不讀遮罩。
  - **設備**：LiDAR、底座與握把依幾何遮掉，位置取自校正量到的相機位移。模型分三段：
    - 從 LiDAR 原點上方 1.5 cm 起、高 8 cm、半徑 8 cm 的圓柱（`--rig-radius`）；
    - 接著是長 40 cm、半徑 3 cm 的握把。

    以 2026-11-16 的裝法，可以蓋住全景中的 LiDAR 玻璃罩與底座板，佔「前」視角的 22%。
  - **人物**：以 torchvision 的 Mask R-CNN v2（COCO、BSD 授權，第一次使用時下載權重）在每張
    影像找出人，包含操作者的頭、身體、手臂與手，以及路過的人。
    - 朝上或朝下的視角會再轉三個直角方向各偵測一次。
    - 人物像素再往外擴 12 px。
    - 同一個視角方向的照片中，操作者幾乎都在同一個位置，但偵測器在部分照片會漏掉。
      在某視角至少 25% 的照片中都判為人的像素，會在該視角的所有照片中忽略，並往外擴
      36 px（報告中的 `operator_zone_by_camera`）。
      - 在 2026-12-02 一段 23 個全景的掃描中，有 4 張「後左」照片沒有人物遮罩，而前後相鄰的
        照片都遮到了操作者的肩膀（8–14%）。這幾張把外套訓練進場景，成了一團深色污跡。
      - 加上這個區域後，它們的遮罩為 8%，共有 58 張照片多遮了像素。
    - 該 Python 裝有 SAM 2.1（github.com/facebookresearch/sam2 的 `sam2` 套件，Apache 2.0）時，
      第二輪會精確描出每個人的輪廓。提示為 Mask R-CNN 的人框，以及各視角中操作者常駐區域的
      外框與中位點。
      - 對常駐區域，SAM 給的三個輪廓中選與該區域交集比聯集（IoU）最高者，且需高於 0.4 才採用；
        信心分數最高的輪廓有時會把隔板切進去。
      - 窄於 40 px 的部分會被移除，用來清掉桌面上的碎點。
      - 在操作者常駐區域附近，信心分數 0.3 以上的人物偵測也會描（`--weak-score`；報告中的
        `weak_operator_detections`）。從背後看到的操作者肩膀，Mask R-CNN 只給 0.36–0.45。
        其他地方仍用 0.5，椅子上的外套不會更常被誤判為人。
      - 2026-12-02 那段 30 個全景的掃描中，「後左」渲染裡操作者肩膀旁的深色形狀，是掛在後方
        椅子上的外套，不是操作者身上的東西。把人框放寬來描輪廓，會連它一起遮掉，所以沒有採用。
        它周圍的污跡，是操作者身後從未被任何照片拍到的區域。
      - 同一段掃描中，後方視角裡操作者的背部與肩膀被完整描出；Mask R-CNN 在這些照片只找到
        一部分，或完全沒找到。操作者提示採用 50 次、退回 19 次；184 張共 48 秒。
      - 權重（`sam2.1_hiera_base_plus.pt`，324 MB）在第一次使用時下載到 `~/.cache/splatrig/`；
        可用 `SPLATRIG_SAM2_CHECKPOINT` 指定。
      - PyPI 上名為 `sam2` 的套件是第三方上傳的，請改從 GitHub 安裝。
      - 沒有 SAM 時，操作者常駐區域照上述方式忽略。
    - **跨過鏡頭接縫**：`lens` 視角離 MAX2 的接縫至少 8°，所以站在接縫方向的人會被視角
      邊緣切掉。因此也會在每張全景切出的 8 個廣角視角（110°、1024 px）裡找人：6 個環繞、
      往下看 15°，2 個跨過接縫往上看。這些視角涵蓋所有方向，找到的人會帶進同一張全景的
      資料集視角（報告中的 `masks.people.sphere`）。
      - 只有視角只拍到一部分的人才會帶進該視角，也就是碰到影像邊界的人。帶進來的人必須
        信心分數達 0.5，並佔廣角視角的 1%。
      - 帶進來的人也計入操作者常駐區域。
      - 2026-12-07 的手機掃描（13 張全景）中，操作者站在接縫方向。一張「前右」照片只拍到
        一隻手，沒有被偵測到，被訓練進場景；跨接縫的廣角視角以 0.99 的信心找到整個人。
        - 加上廣角視角後，104 張照片中有 39 張的遮罩變大，遮罩佔全部像素的 5.9%，原本是
          4.7%。增加的部分包括那隻手，以及 13 張「後」照片中操作者的外套：這些照片原本只遮了 1.5% 的像素，現在是 8%。
        - 沒有這兩個限制時，桌上的公仔、印有人像的盒子和吊飾在三張照片中被當成人。
        - 外套不在畫面中時，常駐區域會在部分「後」照片遮掉約 6% 的地板，這些地方其他
          視角看得到。
        - 遮罩耗時 22 秒，原本 12 秒。
    - 操作者身後的區域從未被拍到，所以不論遮罩如何，訓練出的模型在那裡都會有污跡。
      請轉動設備方向或繞圈走，讓其他位置拍到那裡。
    - 這個步驟在另一個裝有 torch 與 torchvision 的 Python 執行，由 `SPLATRIG_TORCH_PYTHON`
      （或 `--person-python`）指定。請把變數寫在 `~/.config/splatrig/env`，
      `tools/splatrig-ros` 會讀取。
    - 沒有設定時，`process.json`（`masks.people`）會註明已略過；若執行失敗，會記錄錯誤並
      改用下方的 LiDAR 推估。
    - 2026-11-16 的 27 秒走動錄影：85 張影像在 RTX 5070 上花 7 秒。人物佔右視角 25%、
      後視角 55%、上視角 18%；操作者的頭、身體、手臂與手都蓋到了，椅子上的外套也被誤判為人。
  - **LiDAR 推估的操作者遮罩**（只在沒有人物遮罩時使用）。做法如下：
  - 設備移動時，若某個 LiDAR 方向（2° 一格）的回波大多在 0.8 m 內，就視為設備或操作者。
  - 這些回波轉到相機的球面座標，再向外擴 4°。
  - LiDAR 視野外的方向（例如感測器下方的手）無法涵蓋。
  - 設備移動範圍未達 1 m 時不估計。原地小幅轉動時，近處場景的方向也幾乎不變，分不出來。
  - 遮罩超過球面 25% 時視為不合理而捨棄。直直走過窄走廊時，牆面仍可能被誤認為設備。
  - 沒有寫出遮罩時，原因記在 `process.json` 的 `self_mask`。
  - `--no-masks` 可關閉遮罩。

</details>

<details>
<summary>COLMAP 位姿微調、深度圖與訓練實驗</summary>

- **以照片微調位姿**（`refine.py`，預設開啟；`--no-refine` 可關閉）。
  - 原因：LiDAR 軌跡加上陀螺儀校正，每個視角的誤差約 1° 與幾公釐；訓練 3DGS 需要
    次像素的一致性。
  - 做法：以外部程式執行 COLMAP（`SPLATRIG_COLMAP` 或 PATH 上的 `colmap`），把視角當成
    剛體組（rig）重建：同一張全景的各視角共用一個位姿，相對角度就是切圖時的角度，鏡頭間距
    則沿用資料集的設定。這是 COLMAP 官方文件對 360° 影像的做法。
  - 配對：如同 prior-pose-refine，只匹配看到相同 LiDAR 點的照片對。每張照片配上共視最多的
    25 張，以及前後各 3 個全景的同一視角。可見性以 20 px 的格子判斷，牆後的點不算。
  - 換成公尺：以相似變換把結果放進 LiDAR 世界座標。旋轉由各視角的方向決定，因為近乎直線
    的路徑只看相機中心時，繞路徑的翻滾無法確定；尺度與位移則由相機中心決定。
  - 輸出：`sparse/0` 改為微調後的位姿，初始點為 COLMAP 點加上 LiDAR 地圖；
    `image-poses.jsonl` 寫入微調後的位姿並標示 `pose_source`。
  - 採用條件：至少 90% 的視角要成功註冊；否則保留 LiDAR 位姿，並在 `process.json`
    （`refine`）說明原因。
  - 2026-12-02 那段 21 秒的掃描，以加倍密度取景（23 個全景、184 個視角）：
    - 全部視角註冊成功，平均重投影誤差 1.09 px；
    - 與 LiDAR 位姿相比，相機中心差距中位數 3.9 mm，旋轉中位數 1.0°、最大 9.6°；
    - 修正最大的是第 15–19 個全景：用 LiDAR 位姿投影的深度邊緣浮在置物架外，微調後則落在
      置物架上；
    - 共 57 秒：配對 3 秒、特徵 8 秒、匹配 6 秒、重建 40 秒。配對只保留 16,836 對中的
      3,343 對（20%）。全部配對匹配需 103 秒（量測時 GPU 同時在訓練）。
  - LichtFeld `fa05c8022`，7,000 步，每 7 個視角保留 1 個測試：

    | 位姿 | PSNR | SSIM | LPIPS |
    |---|---|---|---|
    | LiDAR | 20.41 | 0.822 | 0.355 |
    | LiDAR，訓練中再 `--pose-opt` | 22.07 | 0.839 | 0.325 |
    | COLMAP 由照片重建（無 rig） | 28.54 | 0.927 | 0.228 |

    測試視角參與了 COLMAP 求解，但沒有參與 LiDAR 位姿，所以差距有一部分來自測試視角的
    位姿取得方式。
  - 以 COLMAP 位姿訓練 30,000 步的模型，在自己的訓練視角上 PSNR 為 35.0；這衡量的是擬合
    程度，不是新視角。
- **LiDAR 深度圖（選用）**：`--depth`，或對既有資料集執行 `splatrig add-depth`，會寫出
  `depths/`（見[資料格式](FORMAT.zh-TW.md)）。在 2026-12-02 一段 21 秒的走動掃描中，112 張
  深度圖花 14 秒，每張影像中位數有 86% 的像素有深度。
  - 缺口：Mid-360 下方 −7° 以外、0.6 m 以內，以及玻璃後方（LiDAR 會穿透玻璃）。
  - LichtFeld 訓練 7,000 步、`--mask-mode ignore`、每 7 張保留 1 張測試：加上
    `--use-depth-loss --depth-loss-mode ssi-depth` 的 PSNR 為 20.49，不加為 20.54。
    在已訓練位置的測試照片上沒有改善，所以預設不產生深度圖。對遠離路徑的視角有沒有幫助
    尚未量測。
  - 在 2026-12-07 的手機掃描上重新量測（69 個位置、79 張測試照片、LichtFeld
    `db1fa62f2`、參數同上）：不加深度圖的 PSNR 為 30.92 與 30.93，加上為 30.20 與 30.26。
    - 訓練器會先把每張深度圖對到資料集的點上。473 張只有 279 張對得上（平均相關係數
      0.71）：這些點沒有記錄哪張影像看得到它，所以牆後的點也一起被拿來比。
    - 在 sparse 模型中列出每張影像看得到的 LiDAR 點之後，473 張有 466 張對得上（相關係數
      1.00）。PSNR 為 30.42，仍低 0.5 dB。
    - 位於 LiDAR 表面前方 20 cm 以上的實心 splat：不加深度圖 9,339 個，加上為 6,708 與
      9,913 個。這個數字包含一張 LiDAR 沒掃到的桌子；深度圖在那裡給的是後方的牆。
    - 因此深度圖維持預設關閉，sparse 模型也不記錄觀測清單。
- **訓練器檢查（2026-12-02 與 12-03）**：LichtFeld Studio 從 commit `0350159a0`
  （2026-11-30）起，無法在這些資料集上收斂。到 `bcc7f590a`（2026-12-03）仍是如此。
  - 3,000 步後訓練照片的 PSNR 為 14.0；同樣資料與參數下，`fa05c8022` 為 21.1。
    7,000 步的測試照片 PSNR 為 12.1，舊版為 20.5。
  - 把兩版之間不同的預設值（calibration correction、SH 排程與正則化、opacity 學習率）
    全部改回舊值，仍然只有 14.4。
  - 逐版排查找到第一個出問題的 commit 是 `0350159a0`。它會在 CPU 解碼的 PNG 影像還沒上傳到
    GPU 前，就交給訓練使用，所以訓練讀到的影像有一部分是舊的內容。SplatRig 輸出 PNG；
    JPEG 在 GPU 上解碼，不受影響。
  - 在 2026-12-02 一段 30 個全景的掃描上，3,000 步後的測試照片 PSNR：

    | 版本 | PSNR |
    |---|---|
    | `0350159a0` 的前一個 commit | 26.6 |
    | `0350159a0` | 15.0 |
    | `0350159a0`，同一批影像改成 JPEG | 26.5 |
    | `0350159a0`，刪掉它在 `src/io/pipelined_image_loader.cpp` 新增的三行 | 26.6 |

  - 已回報到上游：MrNeRF/LichtFeld-Studio#4345，並在 `edca66079`（2026-12-03，#4346）修正。
    請用含這個 commit 的版本，或 `0350159a0` 之前的版本。
  - 2026-11-19 之後的版本預設開啟 calibration correction，會替每張訓練照片擬合一個小幅的
    影像位移。評分時的渲染不套用這個位移，所以未對齊的 PSNR 看起來比較低：
    - 同一段掃描訓練 30k 步後為 30.5，`fa05c8022` 為 32.9；
    - LPIPS 為 0.157 對 0.167，對齊後的 PSNR 為 34.7。
  - 長時間訓練前，先用 `--eval` 跑一小段，確認 PSNR。

</details>

<details>
<summary>點雲上色與旋轉實驗</summary>

- **點雲顏色**：
  - 地圖以 3 cm 體素建立；達到 200 萬個體素時改用 5 cm，並在報告中註明。
  - 每個體素記住 LiDAR 最近距離看到它的時間，顏色取自時間最接近的全景。
  - 該方向被遮罩蓋住、或距離相機不到 0.3 m 時，改試下一張（5 秒內最多四張）。
  - 取色寬度為 2048 px。`points.ply` 與 `points3D` 都帶有顏色。
  - 除了選時間最近的全景之外，沒有遮擋判斷；各張全景的曝光差異也沒有校正。
  - `--no-colors` 可維持灰色。
  - 2026-11-16 的旋轉錄影：160,468 個點中 159,768 個上色（與全景的時間差中位數 0.63 秒），
    全程 70 秒。從兩個關鍵幀位置渲染上色點雲，燈、螢幕和隔板的位置都與照片相符。

用校正檔重新處理 26 秒的陀螺儀旋轉錄影，全程 41 秒：
- 746 幀影片中，88 幀在軌跡外，128 幀轉速超過 30°/s。
- 保留 9 幀（轉速中位數 2.7°/s），共 45 個視角。
- 0.6 m 內的點去除 59.5 萬個（桌面場景）。
- 設備只移動 0.28 m，所以沒有產生遮罩。
- COLMAP `model_analyzer` 讀到 5 台相機、45 張影像與 2.3 萬個點。

加上 1 m 門檻之前，這段錄影的遮罩除了操作者，還蓋到桌邊的螢幕與隔板，這就是加門檻的原因。
遮罩還沒有在走動的錄影上驗證過。

</details>

## 設備參考資料

<details>
<summary>固定方式、感測器視野與手持支架規劃</summary>

## 支架與運算設備

將兩個感測器固定在剛性支架，保留視線與可重複的安裝位置。透過校正取得
T_rig_lidar 與 T_rig_camera；軌跡追蹤的座標可能是 IMU，而非 LiDAR
光學原點。拆裝後重新檢查校正。

先在 Ubuntu 筆電／工作站整合，同時量測運算、記錄、預覽與電力負載，
再選擇小型電腦或 Jetson。電源依各裝置官方手冊配置。

MID-360 水平涵蓋 360°、垂直 59°，MAX2 全景照片涵蓋範圍大於深度範圍。
缺少深度的位置維持無效，規劃不同高度及傾角補掃。即時畫面以高度或強度為點雲
著色；資料集的點顏色取自全景照片（見資料集品質步驟），取決於相機校時，且沒有遮擋判斷。

### 規劃中的手持支架（v3，一體成形列印）

由支架 STL 量測（mm，Z 朝上，LiDAR 安裝面為 z = 0）：4 個 M3 孔構成 48 × 36 的孔位，
中心在 (0, 0)；兩根定位銷位於 (0, −16) 與 (0, 23)；MAX2 托座的 1/4" 孔位於 (0, 0)，
座面高 z = 95，兩道擋邊沿 X 方向內距 27.5，因此 MAX2 的鏡頭朝向 ±X。線頭托架與立柱在
−X 側。相機安裝點因此位於 LiDAR 安裝中心正上方。假設 Mid-360 點雲原點約在底面上方
47 mm、MAX2 光學中心約在底面上方 35 mm（兩者需以裝置機構圖確認），名目
`--camera-offset` 為 `0 0 0.083`（公尺），與哪顆鏡頭朝前無關。安裝後仍以
`calibrate-gyro` 求旋轉與每段錄製的時鐘。立柱位於 LiDAR 近距視野內，操作者也會出現在
每張全景中，因此訓練前需處理自身點雲與相機遮罩。

</details>

<details>
<summary>Mid-360S 網路、PTP 與 ROS 里程計</summary>

## MID-360 與 GLIM

使用官方 Livox SDK2／Driver 2 及 GLIM 感測器指南。實機成功後才鎖定可用版本；
目前未認證任何裝置／韌體組合。保留逐點擷取時間、點與 IMU 單位及裝置診斷。

確認加速度單位是 g 或 m/s²。GLIM 指南記載 Livox 的縮放設定；若上游已轉換，
不要再次縮放。SLAM 前先確認 IMU／LiDAR 外參及時間起點。
PTP 可以同步 MID-360 與主機，不會同步 MAX2 曝光。

已提供的記錄器接受 nav_msgs/Odometry：

```sh
splatrig record-poses --output runs/live-poses.jsonl \
  --topic /your/odometry --world-frame odom --rig-frame imu
```

先載入 ROS 2 環境，並將 SplatRig 安裝在能載入 ROS Python 套件的環境。
實際 topic 與 frame 名稱以 SLAM 設定為準，上述只是範例。
記錄器要求 frame 完全吻合，使用訊息擷取時間、逐筆 flush，時間重複或倒退
時停止，不會暗中執行 TF 轉換。

`record-poses` 會儲存即時里程計供診斷。重建時，`process-capture` 匯入帶時間戳記的點，
並從離線 GLIM 取得完整位姿歷史。若後續修正軌跡，要[同步重建地圖和照片位姿](ARCHITECTURE.zh-TW.md#時間位姿與軌跡修正)。

## 本機 MID-360S 啟用紀錄

在 Ubuntu 24.04、ROS 2 Jazzy、Livox SDK2 及 livox_ros_driver2 1.2.8 上啟用了一台
Mid-360S（裝置韌體 35.01.01.08）。此紀錄確認資料串流與 PTP 時間同步。
後續錄製和校正實驗見[測試紀錄](LOCAL_TESTS.zh-TW.md)。

- **確認型號。** 探測回應回報 dev_type 35（Mid-360S），不是 9（MID-360）。
  請使用驅動的 `MID360s_config.json` 與 `msg_MID360s_launch.py`；若使用 MID-360
  設定，SDK 會回應探測卻不開啟資料埠，也不顯示錯誤。
- **網路。** LiDAR 網卡設定裝置網段的固定主機位址（出廠預設主機為 192.168.1.50；
  裝置為 192.168.1.1XX，XX 為序號末兩碼），且不設預設路由。將此位址填入所有
  `host_ip` 欄位、裝置位址填入 `lidar_configs`，再重新編譯以更新安裝目錄中的副本。
- **編譯環境。** 編譯或執行 ROS 前先停用 conda，讓 CMake 與 ros2 使用系統 Python。
  CMake 4.x 需以 `-DCMAKE_POLICY_VERSION_MINIMUM=3.5` 設定 Livox SDK2，再執行
  `sudo make install && sudo ldconfig`。
- **時間同步。** 未同步時封包 `time_type` 為 0，裝置時鐘從開機起算，驅動會改用
  主機收包時間取代裝置時間戳。linuxptp 4.0 預設送出 PTP v2.1，裝置會忽略
  （HMS 警告 0x0403）。只執行一個主時鐘：

  ```sh
  sudo ptp4l -i "$LIDAR_NIC" -S -m --ptp_minor_version 0
  ```

  不要同時執行 gPTP 主時鐘（HMS 0x040A）。以裝置內部狀態（`time_sync_type`、
  `last_sync_time`）及封包 `time_type` 確認同步。此網卡僅提供軟體時間戳。
- **靜止時觀察。** 點雲 10.000 Hz，每則約 20,000 點，逐點偏移涵蓋 0–100 ms；
  IMU 200 Hz，加速度單位為 g（大小約 0.99）；約一半的點為 (0, 0, 0) 無回波項目。
  同步後 IMU 時間戳間隔在約 4.26 與 5.78 ms 間交替，並非固定 5 ms；
  此規律仍需較長錄製確認。
- **第一段錄製。** 59.3 秒靜止 bag（230 MiB）沒有幀或 IMU 空缺：592 幀、
  每秒 199,996 點、IMU 199.999 Hz。IMU 收包延遲為 0.72／0.99／1.25 ms
  （p1／p50／p99），每 5 秒最小值的趨勢為 −0.86 ppm，符合 PTP 全程鎖定。
  52.1% 的點為無回波項目。匯入方式：

  ```sh
  conda deactivate
  source /opt/ros/jazzy/setup.bash && source ~/ws_livox/install/setup.bash
  tools/splatrig-ros import-livox "$HOME/captures/scan/lidar" --output runs/scan-lidar
  ```

</details>

<details>
<summary>MAX2 預覽、時間檢查與驗收路線</summary>

## 新設備的 MAX2 檢查

在預定韌體與主機上一起確認：

1. 選定的 360 模式可以同時錄影與預覽。
2. 已掌握預覽尺寸、投影、緩衝、掉幀與 PTS。
3. 原始 .360 分段與 GPMF 可完整保存並可重現解碼。
4. 預覽與原始錄影可透過明確時鐘模型配對。
5. 實體支架轉動時，輸出影像座標仍符合校正。

Open GoPro 支援 MAX2，FAQ 指出原始 metadata 需等檔案儲存後才能取得，
且指令執行不是確定性的同步。掃描時用 rig 位姿推算相機軌跡，
停止後從原始錄影精修高解析影像配對；線上預覽位姿維持暫定狀態。

以受控旋轉序列測試 Labs NROT 與接縫深度控制。移除旋轉防震不代表相機
已完全符合中心投影，也不會自動移除 rolling shutter 或接縫視差。
先檢查近物與接縫，再信任投影深度。

### 本機 MAX2 預覽檢查

以 USB 測試一台 MAX2（韌體 H24.02.01.22.00，Open GoPro 2.0）。它會以 CDC-NCM
網路介面出現；請為它建立 DHCP 連線並且不設預設路由（`ipv4.never-default yes`）。
相機在該網段的 `.51` 位址、8080 埠提供 HTTP。測試順序：開啟有線控制、載入錄影
預設、開始預覽串流、錄影約 10 秒，再停止、載回拍照預設並釋放控制。相機忙碌時
載入預設回傳 HTTP 500，閒置後即成功。

- 預覽：透過 UDP 8554 埠的 MPEG-TS，HEVC Main 1408×704、29.97 fps，另含音訊串流。
  畫面是**左右並排、未拼接的兩個魚眼圓**，不是 equirectangular。
  從串流中途開始解碼時，在下一個關鍵幀前會回報缺少參考幀。
- 錄影時預覽：持續 30 fps，但開始錄影時中斷約 1.9 秒、停止時中斷約 1.2 秒。
- 預覽 PTS 在中斷期間保持連續，因此預覽時間戳不是實際時間，不能用於時間配對。
- 錄影存為 `.360` 檔。後續[處理實驗](#處理錄製資料)已測試解碼，近物拼接和曝光同步仍需獨立檢查。

## 室內外驗收掃描

使用小房間、長走廊、建築外圍及室內走到室外的連續路線；涵蓋重訪、
轉彎、快慢移動、素面牆、玻璃與移動物體。記錄封包／影像遺失、校時殘差、
延遲、軌跡缺口、閉環修正與資源使用。

影像重投影、保留影像的渲染品質及 LiDAR 表面對齊分別驗證。
模型外觀不代表尺寸精準，AnyReplica 的位姿實驗可作為這項區分的參考。

</details>

## 官方與原始來源

- [Livox MID-360 規格](https://www.livoxtech.com/mid-360)
- [Livox Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)
- [Livox 時間同步](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html)
- [GLIM 感測器設定](https://github.com/koide3/glim/wiki/Sensor-setup-guide)
- [Open GoPro](https://gopro.github.io/OpenGoPro/) 與 [FAQ](https://gopro.github.io/OpenGoPro/docs/faq/)
- [Labs 發行說明](https://gopro.github.io/labs/control/notes/)
- [LiDAR／相機校正工具](https://github.com/koide3/direct_visual_lidar_calibration)
- [AnyReplica 照片／位姿驗證](https://github.com/KuoFengYuan/anyreplica/blob/main/docs/POSE_REFINEMENT.md)

# SplatRig

[![Check](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml/badge.svg)](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

[English](README.md) | **繁體中文**

SplatRig 可用帶時間戳記的 LiDAR 回波建立 **3D 網格**，搭配相機影像還能產出
**3D Gaussian Splatting（3DGS）用的 COLMAP 資料集**。在瀏覽器控制台可操作
Livox Mid-360S 和 GoPro MAX2、查看 GLIM 即時地圖、處理掃描、訓練場景與評分。
已有資料時也可以離線處理。

[使用說明](docs/USAGE.zh-TW.md) · [系統架構](docs/ARCHITECTURE.zh-TW.md) · [設備安裝](docs/HARDWARE.zh-TW.md#設備安裝) · [深度與評估](docs/DEPTH.zh-TW.md)

## 依手邊的資料開始

| 目前有什麼 | 從哪裡開始 | 會得到什麼 |
| --- | --- | --- |
| Python 3.10 以上 | [合成房間](#快速開始) | 本機 3D 預覽和 COLMAP 模型 |
| 帶時間戳記的 `points.bin`、位姿和設備設定 | [只有 LiDAR](#只有-lidar) | 網格、取樣點雲和建面報告 |
| 已連線的設備或既有錄製資料 | [錄製與處理](docs/USAGE.zh-TW.md#錄製與處理掃描) | 含時間資訊的工作階段和影像資料集 |
| SplatRig 資料集 | [訓練與比較](docs/USAGE.zh-TW.md#訓練與評估) | 3DGS 場景和逐張照片的品質分數 |

> **量測狀態** — MAX2 處理流程會將結果標記為 `provisional`（暫定）。
> 即使軌跡處理和擬合成功，曝光時間同步與實際尺寸精度仍需獨立驗證。
> 已完成的量測見[測試紀錄](docs/LOCAL_TESTS.zh-TW.md)。

## 快速開始

還沒有本機副本時，先取得專案。

```sh
git clone https://github.com/KuoFengYuan/splatrig.git
cd splatrig
```

在專案根目錄開啟 Bash，使用尚未存在的輸出路徑。離線核心只需 Python，
示範資料已提供已知的相機位姿與影像。

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
splatrig demo --output runs/quickstart/session
splatrig validate runs/quickstart/session
splatrig replay runs/quickstart/session --output runs/quickstart/replay
splatrig export runs/quickstart/session --output runs/quickstart/dataset
```

用瀏覽器開啟 `runs/quickstart/replay/preview.html`。示範共有八張影像，
匯出模型位於 `runs/quickstart/dataset/sparse/0/`。
也可以用[已知檢查點](docs/USAGE.zh-TW.md#驗證示範資料)核對投影位置。

## 只有 LiDAR

啟用專案虛擬環境，將 `runs/scan/session` 換成你的[二進位工作階段目錄](docs/USAGE.zh-TW.md#建立-lidar-網格)。

```sh
python -m pip install -e '.[mesh]'
splatrig build-surface runs/scan/session --optimize --output runs/scan/surface
```

用網格檢視器開啟 `runs/scan/surface/surface.ply`。在 `surface-report.json`
查看位姿版本、放棄的補面數和頂點位移。選用的 CPU 精修會在固定位姿下檢查遮擋、
用重複回波擬合表面，再驗證小型補面。上方示範使用 `points.jsonl`，
可改走[從已匯出的點雲產生網格深度](docs/USAGE.zh-TW.md#驗證示範資料)，體驗建面流程。

## 實機掃描

先依照[設備安裝](docs/HARDWARE.zh-TW.md#設備安裝)設定 Ubuntu 和 ROS 2。

```sh
tools/splatrig-ros doctor
tools/splatrig-ros start
```

開啟[本機控制台](http://127.0.0.1:8090/)，校正支架、繞行錄製，接著選擇
**Make 3DGS dataset**。先用 **Preview dataset** 檢查，再開始訓練。
控制台預設把原始錄製保存在 `~/captures/`，處理結果放在專案內的 `runs/`。
詳見[輸出目錄](docs/USAGE.zh-TW.md#找到輸出檔案)。

## 訓練與評估

在目前的 shell 設定好 [LichtFeld Studio](docs/HARDWARE.zh-TW.md#選用工具)。
資料集至少有五個不同拍攝位置時，
可每五個位置留出一個位置的全部視角供評估。

```sh
splatrig train runs/scan/dataset --holdout-every 5 --output runs/scan/splat
```

開啟 `runs/scan/splat/evaluation/index.html`。未設定留出位置時，預設會用訓練照片評分。
LiDAR 深度預設關閉。可照[比較兩次訓練](docs/DEPTH.zh-TW.md#比較兩次訓練)，
用同一批留出照片檢查深度監督的效果。

## 專案文件

| 文件 | 內容 |
| --- | --- |
| [使用說明](docs/USAGE.zh-TW.md) | 輸入條件、控制台、CLI 範例、輸出位置與排錯 |
| [系統架構](docs/ARCHITECTURE.zh-TW.md) | 資料流程、模組分工、外部程序與位姿版本 |
| [硬體整合](docs/HARDWARE.zh-TW.md) | 安裝、PTP、ROS 2、GLIM、MAX2、校正和匯入介面 |
| [資料格式](docs/FORMAT.zh-TW.md) | 工作階段、時鐘、座標轉換和 COLMAP 慣例 |
| [深度與評估](docs/DEPTH.zh-TW.md) | 曲面擬合、深度可信度、留出視角、檢查點與 IMU 內插 |
| [開發路線](docs/ROADMAP.zh-TW.md) · [測試紀錄](docs/LOCAL_TESTS.zh-TW.md) | 已實作功能、驗證結果與待測項目 |

## 開發

```sh
python -m unittest discover -s tests -v
python tools/smoke.py
python tools/check_project.py
```

請參閱[貢獻指南](CONTRIBUTING.zh-TW.md)及[專案工作約定](AGENTS.zh-TW.md)。
選用檢查與相依套件見[測試紀錄](docs/LOCAL_TESTS.zh-TW.md)。

## 授權

SplatRig 採用 [MIT 授權](LICENSE)，詳見 [NOTICE](NOTICE)。
驅動程式、GLIM、COLMAP、LichtFeld Studio 及其他外部程式各自保留原有授權。

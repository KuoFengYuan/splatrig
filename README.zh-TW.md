# SplatRig

[![Check](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml/badge.svg)](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

[English](README.md) | **繁體中文**

SplatRig 用 Livox Mid-360S 掃描資料建立網格。搭配 GoPro MAX2 影片，
可匯出 COLMAP 資料集並訓練 3D Gaussian Splatting（3DGS）場景。

[使用說明](docs/USAGE.zh-TW.md) · [系統架構](docs/ARCHITECTURE.zh-TW.md) · [設備安裝](docs/HARDWARE.zh-TW.md#設備安裝)

## 快速開始

用 Python 3.10 以上版本和 Bash 試跑合成房間。已有專案時，在根目錄從第二段開始。

```sh
git clone https://github.com/KuoFengYuan/splatrig.git
cd splatrig
```

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
splatrig demo --output runs/quickstart/session
splatrig validate runs/quickstart/session
splatrig replay runs/quickstart/session --output runs/quickstart/replay
splatrig export runs/quickstart/session --output runs/quickstart/dataset
```

用瀏覽器開啟 `runs/quickstart/replay/preview.html`。COLMAP 模型在
`runs/quickstart/dataset/sparse/0/`。重跑時請換新的輸出路徑。

## 使用自己的掃描

| 手邊的資料 | 下一步 |
| --- | --- |
| 含 `points.bin` 和位姿的 LiDAR 工作階段 | [建立網格](docs/USAGE.zh-TW.md#建立-lidar-網格) |
| 已連線的設備 | [校正與錄製](docs/USAGE.zh-TW.md#錄製與處理掃描) |
| 既有錄影與 LiDAR 資料 | [製作資料集](docs/USAGE.zh-TW.md#處理既有錄製) |
| 已匯出的資料集 | [加入深度](docs/USAGE.zh-TW.md#為資料集加入深度)或[訓練與評估](docs/USAGE.zh-TW.md#訓練與評估) |

控制台把原始錄製存到 `~/captures/`，[處理結果](docs/USAGE.zh-TW.md#找到輸出檔案)放在專案的 `runs/`。
MAX2 結果標為 `provisional`（暫定），曝光同步和尺寸精度仍需獨立驗證。

[資料格式](docs/FORMAT.zh-TW.md) · [深度與評估](docs/DEPTH.zh-TW.md) · [測試紀錄](docs/LOCAL_TESTS.zh-TW.md) · [開發路線](docs/ROADMAP.zh-TW.md)

[貢獻指南](CONTRIBUTING.zh-TW.md) · [MIT 授權](LICENSE) · [第三方聲明](NOTICE)

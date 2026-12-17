# SplatRig

[![Check](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml/badge.svg)](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

**English** | [繁體中文](README.zh-TW.md)

SplatRig builds meshes from Livox Mid-360S scans. Add GoPro MAX2 footage to
export a COLMAP dataset and train a 3D Gaussian splatting (3DGS) scene.

[User guide](docs/USAGE.md) · [Architecture](docs/ARCHITECTURE.md) · [Hardware setup](docs/HARDWARE.md#rig-installation)

## Quick start

Try a synthetic room with Python 3.10+ and Bash. If you already have a checkout,
start at the second block in the project root.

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

Open `runs/quickstart/replay/preview.html`. The COLMAP model is in
`runs/quickstart/dataset/sparse/0/`. Use fresh output paths for each run.

## Work with a scan

| Starting point | Next step |
| --- | --- |
| LiDAR session with `points.bin` and poses | [Build a mesh](docs/USAGE.md#build-a-lidar-mesh) |
| Connected rig | [Calibrate and record](docs/USAGE.md#record-and-process-a-scan) |
| Saved recording | [Make a dataset](docs/USAGE.md#process-existing-captures) |
| Existing dataset | [Add depth](docs/USAGE.md#add-depth-to-a-dataset) or [train and evaluate](docs/USAGE.md#train-and-evaluate) |

The console keeps recordings in `~/captures/` and [results](docs/USAGE.md#find-your-results)
in the project's `runs/`. MAX2 results stay `provisional` until exposure timing
and physical accuracy are independently verified.

[Data format](docs/FORMAT.md) · [Depth and evaluation](docs/DEPTH.md) · [Test record](docs/LOCAL_TESTS.md) · [Roadmap](docs/ROADMAP.md)

[Contributing](CONTRIBUTING.md) · [MIT license](LICENSE) · [Third-party notices](NOTICE)

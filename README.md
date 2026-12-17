# SplatRig

[![Check](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml/badge.svg)](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

**English** | [繁體中文](README.zh-TW.md)

SplatRig turns timed LiDAR returns and camera images into a **3D mesh** or a
**COLMAP dataset for 3D Gaussian splatting (3DGS)**. Use the browser console to
record a Livox Mid-360S and GoPro MAX2, inspect the live GLIM map, process a
scan and optionally train and score a scene. You can also work offline.

[User guide](docs/USAGE.md) · [Architecture](docs/ARCHITECTURE.md) · [Rig setup](docs/HARDWARE.md#rig-installation) · [Depth and evaluation](docs/DEPTH.md)

## Choose a starting point

| What you have | Start here | Result |
| --- | --- | --- |
| Python 3.10+ | [Synthetic room](#quick-start) | Local 3D preview and COLMAP model |
| Timed `points.bin`, poses and rig metadata | [LiDAR only](#lidar-only) | Mesh, sample points and a reconstruction report |
| A connected rig or a saved recording | [Capture and processing](docs/USAGE.md#record-and-process-a-scan) | A timed session and an image dataset |
| A SplatRig dataset | [Train and compare](docs/USAGE.md#train-and-evaluate) | A scene and per-photo quality scores |

> **Measurement status** — The MAX2 processing pipeline marks its output
> `provisional`. A completed trajectory and a successful fit alone do not
> establish exposure timing or dimensional accuracy. See the
> [test record](docs/LOCAL_TESTS.md) for what has been measured.

## Quick start

If you need a local copy, start here.

```sh
git clone https://github.com/KuoFengYuan/splatrig.git
cd splatrig
```

From the project root in a Bash shell, run this once with fresh output paths.
The offline core needs only Python. The demo supplies known poses and images.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
splatrig demo --output runs/quickstart/session
splatrig validate runs/quickstart/session
splatrig replay runs/quickstart/session --output runs/quickstart/replay
splatrig export runs/quickstart/session --output runs/quickstart/dataset
```

Open `runs/quickstart/replay/preview.html` in your browser. The demo has eight
images. The exported model is in `runs/quickstart/dataset/sparse/0/`.
To check the camera geometry, try the [known landmark](docs/USAGE.md#check-the-demo).

## LiDAR only

Activate the project environment. Replace `runs/scan/session` with your
[assembled binary session](docs/USAGE.md#build-a-lidar-mesh).

```sh
python -m pip install -e '.[mesh]'
splatrig build-surface runs/scan/session --optimize --output runs/scan/surface
```

Open `runs/scan/surface/surface.ply` in a mesh viewer. Check
`surface-report.json` for the pose revision, rejected patches and vertex
movement. The optional CPU pass checks occlusions, fits the surface to repeated
returns and verifies small repairs while keeping poses fixed. The demo above
uses `points.jsonl`. To try the mesh worker on it, use [mesh depth from the
exported map](docs/USAGE.md#check-the-demo).

## Scan with a rig

Follow the [Ubuntu and ROS 2 setup](docs/HARDWARE.md#rig-installation) first.

```sh
tools/splatrig-ros doctor
tools/splatrig-ros start
```

Open [the local console](http://127.0.0.1:8090/), calibrate the mount, record a
loop and choose **Make 3DGS dataset**. Inspect **Preview dataset** before
training. The console keeps raw captures in `~/captures/` and writes results
under the project's `runs/` by default. See the [output layout](docs/USAGE.md#find-your-results).

## Train and evaluate

Configure [LichtFeld Studio](docs/HARDWARE.md#optional-tools) in the active shell.
With at least five distinct capture positions, reserve every fifth position
and all its views for evaluation.

```sh
splatrig train runs/scan/dataset --holdout-every 5 --output runs/scan/splat
```

Open `runs/scan/splat/evaluation/index.html`. Without a holdout, scores use the
training photos. LiDAR depth is off by default. Follow the
[comparison recipe](docs/DEPTH.md#compare-two-training-runs) to test its effect
on the same reserved photos.

## Project documentation

| Guide | Contents |
| --- | --- |
| [Usage](docs/USAGE.md) | Inputs, console buttons, CLI recipes, outputs and troubleshooting |
| [Architecture](docs/ARCHITECTURE.md) | Data flow, module responsibilities, worker processes and pose revisions |
| [Hardware](docs/HARDWARE.md) | Installation, PTP, ROS 2, GLIM, MAX2, calibration and import adapters |
| [Data format](docs/FORMAT.md) | Session files, clocks, transforms and COLMAP conventions |
| [Depth and evaluation](docs/DEPTH.md) | Surface fitting, depth confidence, holdouts, landmarks and IMU interpolation |
| [Roadmap](docs/ROADMAP.md) · [Test record](docs/LOCAL_TESTS.md) | Implemented features, evidence and open validation work |

## Development

```sh
python -m unittest discover -s tests -v
python tools/smoke.py
python tools/check_project.py
```

See [contributing](CONTRIBUTING.md) and the [repository agreement](AGENTS.md).
Optional checks and their dependencies are listed in the [test record](docs/LOCAL_TESTS.md).

## License

SplatRig uses the [MIT license](LICENSE). See [NOTICE](NOTICE). The driver,
GLIM, COLMAP, LichtFeld Studio and other external programs retain their own licenses.

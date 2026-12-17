# SplatRig

[![Check](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml/badge.svg)](https://github.com/KuoFengYuan/splatrig/actions/workflows/check.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)
![Python 3.10+](https://img.shields.io/badge/python-3.10%2B-blue.svg)

**English** | [繁體中文](README.zh-TW.md)

SplatRig records a handheld Livox Mid-360S + GoPro MAX2 rig and turns each
recording into a COLMAP dataset for Gaussian splatting. A browser console shows
the live SLAM map while you scan.

> **Status:** early development, tested on one desktop with the sensors on cables.
> Datasets are marked provisional; accuracy has not been measured.

## Features

- Live console: GLIM map, route, camera pose, coverage and speed warnings
- One-command start and a machine check (`doctor`)
- Guided camera-to-LiDAR calibration: the console tells you how to turn the rig,
  then stops and calibrates by itself (rotation, time offset, position)
- Dataset export: keyframe selection, lens views, coloured points, operator masks,
  and camera poses refined from the photos with COLMAP

## Requirements

- Ubuntu 24.04 with ROS 2 Jazzy
- Livox Mid-360S on Ethernet, GoPro MAX2 on USB
- [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2),
  [GLIM](https://github.com/koide3/glim), ffmpeg, linuxptp

## Installation

Run `conda deactivate` before building.

1. Install [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html), then:

   ```sh
   sudo apt install -y ros-jazzy-desktop ros-dev-tools linuxptp ffmpeg
   ```

2. Livox SDK2 and driver:

   ```sh
   git clone https://github.com/Livox-SDK/Livox-SDK2.git ~/Livox-SDK2
   cd ~/Livox-SDK2 && mkdir build && cd build && cmake .. -DCMAKE_POLICY_VERSION_MINIMUM=3.5
   make -j"$(nproc)" && sudo make install && sudo ldconfig
   mkdir -p ~/ws_livox/src && git clone https://github.com/Livox-SDK/livox_ros_driver2.git ~/ws_livox/src/livox_ros_driver2
   ```

   Edit `config/MID360s_config.json`: set `host_ip` to `192.168.1.50` and `ip` to
   `192.168.1.1XX` (XX = last two serial digits). Then build:

   ```sh
   source /opt/ros/jazzy/setup.bash && cd ~/ws_livox/src/livox_ros_driver2 && ./build.sh jazzy
   ```

3. GLIM:

   ```sh
   curl -s --compressed https://koide3.github.io/ppa/ubuntu2404/KEY.gpg | gpg --dearmor | sudo tee /etc/apt/trusted.gpg.d/koide3_ppa.gpg >/dev/null
   echo "deb [signed-by=/etc/apt/trusted.gpg.d/koide3_ppa.gpg] https://koide3.github.io/ppa/ubuntu2404 ./" | sudo tee /etc/apt/sources.list.d/koide3_ppa.list
   sudo apt update && sudo apt install -y libiridescence-dev libboost-all-dev libglfw3-dev libmetis-dev libgtsam-points-dev ros-jazzy-glim-ros
   ```

4. Network (find NIC names with `ip -br link`):

   ```sh
   sudo nmcli con add type ethernet ifname <lidar-nic> con-name livox ipv4.method manual \
     ipv4.addresses 192.168.1.50/24 ipv4.never-default yes ipv6.method disabled
   sudo nmcli con add type ethernet ifname <gopro-nic> con-name gopro ipv4.method auto \
     ipv4.never-default yes ipv6.method disabled
   ```

5. This repository, the PTP service and the menu entry:

   ```sh
   git clone https://github.com/KuoFengYuan/splatrig.git && cd splatrig
   sudo tools/install-ptp-service <lidar-nic>
   tools/splatrig-app --install
   ```

6. Optional, to mask people: a Python with PyTorch and torchvision (CUDA
   recommended):

   ```sh
   mkdir -p ~/.config/splatrig
   echo 'export SPLATRIG_TORCH_PYTHON=/path/to/python' >> ~/.config/splatrig/env
   ```

   For sharper outlines, also install SAM 2.1 into that Python from GitHub (the PyPI
   package named `sam2` is not Meta's):

   ```sh
   SAM2_BUILD_CUDA=0 /path/to/python -m pip install --no-deps \
     "git+https://github.com/facebookresearch/sam2.git"
   /path/to/python -m pip install hydra-core iopath
   ```

7. Recommended, for sharp 3DGS: [COLMAP](https://colmap.github.io/) 4 with CUDA.
   Without it, datasets keep the LiDAR poses (`doctor` says so):

   ```sh
   echo 'export SPLATRIG_COLMAP=/path/to/colmap' >> ~/.config/splatrig/env
   ```

8. Optional, to train in the console:
   [LichtFeld Studio](https://github.com/MrNeRF/LichtFeld-Studio) built with CUDA.
   It is a separate GPL-3.0 program that SplatRig only starts. Without it, datasets
   are trained elsewhere (`doctor` says so):

   ```sh
   echo 'export SPLATRIG_LICHTFELD=/path/to/LichtFeld-Studio' >> ~/.config/splatrig/env
   ```

9. Optional mesh depth uses the CPU. Install the [mesh extra](docs/DEPTH.md)
   in `.venv` with `.venv/bin/python -m pip install -e '.[mesh]'`.

## Usage

### 1. Prepare the rig

- Fix the MAX2 and the LiDAR rigidly to each other. Any later change to the mount
  needs a new calibration.
- Power the LiDAR and connect its Ethernet adapter.
- Connect the MAX2 by USB and switch it on.

### 2. Start the console

```sh
cd splatrig
tools/splatrig-ros doctor   # everything OK; the MAX2 may only warn
tools/splatrig-ros start    # starts the driver, GLIM and the console
```

Or start "SplatRig" from the application menu. The console opens at
http://127.0.0.1:8090/. Hold the rig still until the map appears and **Devices**
(top left) turns green.

### 3. Calibrate (first time and after changing the mount)

1. Press **Calibrate the rig** (under the message, or in **Devices**), then
   **Start calibration**.
2. Follow the card: hold still, turn left and right, tilt up and down, roll side
   to side, hold still. Each step moves on when the gyro has seen enough; swing about
   40° each way, briskly.
3. The console stops the recording and calibrates by itself (about a minute).

"Good calibration" means a gyro correlation of at least 0.99, all three axes turned
and a measured camera offset; otherwise press **Calibrate again**. An earlier
recording can still be used with **Use as calibration** in its panel.

### 4. Scan

1. Press the round button and hold still for 3 s.
2. Walk at about half your normal pace. A photo is taken every 15 cm.
3. Turn slowly: a 90° turn should take 3 s or more.
4. Hold the rig high and in front of you, so that you stay behind it.
5. Follow the message at the top of the screen. The table below lists them.
6. Watch the ring around the button: it turns green once most surfaces have been
   seen from several directions. **Coverage** shows which areas are still red.
7. Finish where you started, hold still for 3 s and press the button again.

| Message | What to do |
|---|---|
| Turning too fast · photos … will be dropped | Slow down; the red frame disappears once a photo is taken |
| Nearly too fast | Slow down a little |
| Return to an area you scanned | Walk back to a place you already scanned so SLAM can correct drift |
| Back in a scanned area | Continue |
| SLAM lost tracking | Hold still, then move slowly |
| No PTP time sync | Run `sudo tools/install-ptp-service <lidar-nic>` once |
| The MAX2 is not recording | Check the camera; the scan has no images without it |

### 5. Make the dataset

In the panel shown after you stop, press **Make 3DGS dataset**. Processing takes a
few minutes and lists each step; more jobs wait in line. When it finishes,
**Preview dataset** shows the coloured points and where each photo was taken.
Pick a photo in the strip to look from its camera with the photo laid over the
points, to check that they line up.

**Scans** (right) lists every recording with its status:
- Search, sort and filter, and rename a scan.
- Delete moves a scan and its results to Recently Deleted for 30 days.
- Deleting for good asks you to type DELETE.
- The scan of the current calibration cannot be deleted.
- Scans from another recorder, such as the SplatRig Capture phone app, are listed
  too when its server package provides a capture source. They bring their own
  calibration, and **Import new scans** at the top copies new ones from the
  connected phone (see
  [hardware integration](docs/HARDWARE.md#scans-from-other-recorders)).

The console saves results in `runs/` at the root of the SplatRig project, even
when launched from the desktop or a different directory. Raw recordings stay in
`~/captures/`. Use `--output-root` with `start` or `live` to choose another folder.

The dataset is written to `runs/<capture>/dataset/` in COLMAP layout:
`images/`, `sparse/0/`, `points.ply` with colours, and `masks/` for the rig and
people. Earlier recordings are under **Captures**.

### 6. Train

With LichtFeld Studio set up (step 8 of the setup), open the scan and press
**Train 3DGS scene**. It can be pressed while the dataset is still being made; the
training then waits in line.
- **Training settings** are listed under the buttons, open, in four groups:
  steps, splats, image size and file format; exposure correction; masks and
  calibration correction; scoring. The last settings used are offered again.
- The panel shows the training step. With the usual settings (15,000 steps,
  5 million splats), 728 images took about 6.5 minutes on an RTX 5070.
- People and the rig are left out, using the dataset's masks.
- The scene is written into the dataset's own folder, as
  `runs/<capture>/splat/splat.ply` (or `.sog`, `.spz`), with `train.json`
  (what was run) and `train.log` beside it. A run at
  5 million splats needs about 5 GB of free space.
- **Open the scene** shows it in LichtFeld Studio on this computer.
- After training the scene is scored against its photos: it is rendered from each
  photo's camera and compared with the photo (PSNR, SSIM, LPIPS). **Quality
  report** opens the charts: PSNR along the capture, how the photos are spread,
  each lens, and the lowest photos beside their renders. The files are in
  `splat/evaluation/`.
  - By default the scores measure fit to training photos. Set **Hold out every
    Nth position** to 5 to reserve every fifth position with all its views.
    Only held-out photos are then scored.
  - Scoring every photo takes longer than the training itself on a large scan.
    **Score every Nth photo** in the settings makes it quicker; 0 turns it off.
- **LiDAR depth** defaults to **off**. Choose **build mesh** to reconstruct a
  surface and use filtered metric depth. See [depth, held-out views and landmark
  checks](docs/DEPTH.md) for a comparison on the same photos.
- With LiDAR only, run `splatrig build-surface runs/scan/session --optimize
  --output runs/refined`. This checks occlusion and small openings against
  the timed rays while keeping the original poses. See the
  [standalone mesh guide](docs/DEPTH.md#refine-a-standalone-mesh).
- **Train again** makes a new scene and keeps the old one; **Delete 3DGS scene**
  removes them and keeps the dataset.

LichtFeld builds from `0350159a0` (2026-11-30) up to the fix `edca66079`
(2026-12-03, MrNeRF/LichtFeld-Studio#4346) do not converge on PNG datasets such as
these; use a build with the fix (see
[hardware integration](docs/HARDWARE.md#dataset-quality-steps)).

Any other trainer that reads COLMAP folders works on the dataset folder. To run
the original [3D Gaussian Splatting](https://github.com/graphdeco-inria/gaussian-splatting)
on a capture named `scan`, run this from the SplatRig project directory. This
trainer ignores the masks.

```sh
python /path/to/gaussian-splatting/train.py -s runs/scan/dataset
```

Press Ctrl+C in the terminal to stop the console, GLIM and the driver.

### Command line

The same calibration and processing without the console:

```sh
tools/splatrig-ros calibrate-gyro ~/captures/<rotation capture> --output runs/calibration
tools/splatrig-ros process-capture ~/captures/<capture> --output runs/<name> \
  --calibration runs/calibration/calibration.json
tools/splatrig-ros train runs/<name>/dataset --output runs/<name>/splat
```

### Without hardware

```sh
python3 -m venv .venv && source .venv/bin/activate && pip install -e .
splatrig demo --output runs/demo
splatrig replay runs/demo --output runs/replay    # open runs/replay/preview.html
splatrig export runs/demo --output runs/colmap
```

The demo data is synthetic and only checks the software path.

## Documentation

- [Hardware integration](docs/HARDWARE.md)
- [Data format](docs/FORMAT.md)
- [Roadmap](docs/ROADMAP.md)
- [Local test record](docs/LOCAL_TESTS.md)

## Development

```sh
python -m unittest discover -s tests -v
python tools/smoke.py
python tools/check_project.py
```

See [CONTRIBUTING.md](CONTRIBUTING.md) and [AGENTS.md](AGENTS.md).

## License

MIT, see [LICENSE](LICENSE) and [NOTICE](NOTICE). GLIM, the Livox driver and other
external software keep their own licenses.

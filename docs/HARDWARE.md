# Hardware integration

**English** | [繁體中文](HARDWARE.zh-TW.md)

This guide covers handheld GoPro MAX2 and Livox Mid-360S acquisition,
calibration and processing. See the [user guide](USAGE.md) for the operator
workflow and the [architecture](ARCHITECTURE.md) for data and process boundaries.
Short device trials and offline replays exist. Long-run reliability and
independent accuracy measurements remain open.

## Responsibilities

| Part | Responsibility | Current status |
| --- | --- | --- |
| Mid-360S, IMU and Livox Driver 2 | Per-point timing, inertial data and PTP | ROS 2 recording and bag import tested. Adapters can also read raw datagrams. |
| GLIM | Live map and offline trajectory | Runs externally. Processing imports the offline result. |
| ROS odometry recorder | Save a configured Odometry topic | Message conversion tested. Live subscription pending. |
| MAX2, GPMF and ffmpeg | Preview, recording, download, decoding and PINHOLE views | Tested with recorded media. Check exposure timing and near-object seams. |
| SplatRig core | Pose association, replay and COLMAP export | The offline demo runs without ROS. |
| CPU mesh worker | Standalone surfaces and depth images | Optional `mesh` extra. Physical accuracy pending. |
| LichtFeld Studio | Training, scoring and viewing scenes | External program launched from the console or CLI. |

## Rig installation

This setup uses Ubuntu 24.04, ROS 2 Jazzy and wired devices. Start from the
SplatRig project root. Deactivate Conda if active. Check for existing drivers
and network connections before creating new ones.

### Driver and GLIM

Follow the [ROS 2 Jazzy installation guide](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
to configure the package sources. Install the tools, Livox SDK2 and
[Livox Driver 2](https://github.com/Livox-SDK/livox_ros_driver2).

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

Edit `~/ws_livox/src/livox_ros_driver2/config/MID360s_config.json`. The network
example uses `192.168.1.50` for `host_ip`. Set `ip` to the sensor's actual
address. A typical factory address is `192.168.1.1XX`, with XX from the final
two serial digits. Build the driver after editing.

```sh
source /opt/ros/jazzy/setup.bash
(cd ~/ws_livox/src/livox_ros_driver2 && ./build.sh jazzy)
```

Install the ROS 2 packages for [GLIM](https://github.com/koide3/glim).

```sh
sudo install -d -m 0755 /etc/apt/keyrings
curl -fsSL --compressed https://koide3.github.io/ppa/ubuntu2404/KEY.gpg | gpg --dearmor | sudo tee /etc/apt/keyrings/koide3_ppa.gpg >/dev/null
echo "deb [signed-by=/etc/apt/keyrings/koide3_ppa.gpg] https://koide3.github.io/ppa/ubuntu2404 ./" | sudo tee /etc/apt/sources.list.d/koide3_ppa.list
sudo apt update && sudo apt install -y libiridescence-dev libboost-all-dev libglfw3-dev libmetis-dev libgtsam-points-dev ros-jazzy-glim-ros
```

### Network and startup

Connect the LiDAR Ethernet adapter and the MAX2 USB cable. Enter the
corresponding interface names at the prompts. This example creates two
NetworkManager connections, installs the PTP service and adds an application
menu entry. Stop a manually started `ptp4l` first.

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

Review `doctor` with the [startup checklist](#one-command-start), then
[record a scan](USAGE.md#record-and-process-a-scan).

### Optional tools

```sh
mkdir -p ~/.config/splatrig
```

In `~/.config/splatrig/env` keep only the tools you installed and replace the example paths. With a custom `XDG_CONFIG_HOME`, use `splatrig/env` under that directory.

```sh
export SPLATRIG_COLMAP=/path/to/colmap
export SPLATRIG_LICHTFELD=/path/to/LichtFeld-Studio
export SPLATRIG_TORCH_PYTHON=/path/to/python
```

- [COLMAP](https://colmap.github.io/) 4 with CUDA enables photo pose refinement.
  When COLMAP is unavailable, processing keeps the LiDAR poses.
- A CUDA build of [LichtFeld Studio](https://github.com/MrNeRF/LichtFeld-Studio)
  enables training and scoring. Dataset export works without it.
- For person masks, select a Python with PyTorch and torchvision. For finer
  outlines, optionally install SAM 2.1 into the same environment.

```sh
SAM2_BUILD_CUDA=0 /path/to/python -m pip install --no-deps \
  "git+https://github.com/facebookresearch/sam2.git"
/path/to/python -m pip install hydra-core iopath
```

Standalone reconstruction and mesh depth use the CPU. Skip the first line if
the project already has a `.venv`.

```sh
python3 -m venv .venv
.venv/bin/python -m pip install -e '.[mesh]'
```

The launcher looks for `.venv/bin/python`. Set `SPLATRIG_MESH_PYTHON` to
select another interpreter with the [mesh extra](DEPTH.md).

## Rig and compute

Mount both sensors on one rigid bracket with clear sight lines and repeatable
mounting positions. Determine T_rig_lidar and T_rig_camera from calibration;
the tracked frame may be the IMU rather than the LiDAR optical origin.
Recheck calibration after remounting.

Start integration on an Ubuntu laptop/workstation. Measure processing, recording,
preview and power load together before selecting a compact computer or Jetson.
Use the power requirements in each device's manual.

The MID-360 has 360° horizontal and 59° vertical coverage. MAX2's visible sphere is
larger than the LiDAR depth coverage. Missing depth must stay invalid; plan height
and tilt changes for coverage. The live view colors points by height or
intensity; datasets take point colors from the panoramas (see dataset quality
steps), which depends on camera timing and has no occlusion test.

## MID-360 and GLIM

Use official Livox SDK2 / Driver 2 and the GLIM sensor setup guide. Lock working
versions only after an actual device run; no device/firmware combination is
currently certified here. Preserve per-point acquisition timestamps, point units,
IMU units and device diagnostics.

Check whether acceleration is reported in g or m/s². GLIM's sensor guide notes
the Livox scaling setting; do not apply it twice if an upstream adapter already
converted the data. Check IMU/LiDAR extrinsics and timestamp origins before SLAM.
PTP can synchronize MID-360 with the host; it does not synchronize MAX2 exposures.

The included recorder accepts nav_msgs/Odometry:

```sh
splatrig record-poses --output runs/live-poses.jsonl \
  --topic /your/odometry --world-frame odom --rig-frame imu
```

Source the ROS 2 environment and install SplatRig into an environment where its
Python packages are available. Read the actual topic and frame IDs from your
SLAM configuration; the names above are examples. The recorder requires an exact
frame match, uses message acquisition stamps, flushes each accepted pose, and
stops on repeated/backwards time. It does not perform a hidden TF conversion.

`record-poses` saves live odometry for diagnostics. For reconstruction,
`process-capture` imports the timed points and obtains the pose history from
an offline GLIM run. If a later correction changes the trajectory, [rebuild
both the map and photo poses](ARCHITECTURE.md#time-poses-and-corrections).

## Local MID-360S bring-up record

One Mid-360S was brought up on Ubuntu 24.04 with ROS 2 Jazzy, Livox SDK2 and
livox_ros_driver2 1.2.8 (device firmware 35.01.01.08). This established data flow
and PTP time synchronization. Later capture and calibration trials appear in the
[test record](LOCAL_TESTS.md).

- **Identify the model.** The discovery reply reported dev_type 35 (Mid-360S), not
  9 (MID-360). Use the driver's `MID360s_config.json` and `msg_MID360s_launch.py`;
  with the MID-360 configuration the SDK answers discovery but never opens data
  ports and prints no error.
- **Network.** Give the LiDAR NIC a static host address on the device subnet
  (factory default host 192.168.1.50; device 192.168.1.1XX from the last two serial
  digits) with no default route. Put that address in every `host_ip` field and the
  device address in `lidar_configs`, then rebuild so the installed copy updates.
- **Build environment.** Deactivate conda before building or running ROS so CMake
  and ros2 use the system Python. With CMake 4.x, configure Livox SDK2 with
  `-DCMAKE_POLICY_VERSION_MINIMUM=3.5`, then `sudo make install && sudo ldconfig`.
- **Time synchronization.** Without sync the packet `time_type` is 0, the device
  clock counts from power-on, and the driver replaces device stamps with host
  packet-arrival time. linuxptp 4.0 sends PTP v2.1 by default, which the device
  ignores (HMS warning 0x0403). Run exactly one master:

  ```sh
  sudo ptp4l -i <lidar-nic> -S -m --ptp_minor_version 0
  ```

  Do not also run a gPTP master (HMS 0x040A). The device's internal state
  (`time_sync_type`, `last_sync_time`) and the packet `time_type` confirm sync.
  This NIC offered software timestamps only.
- **Observed while stationary.** Points 10.000 Hz with about 20,000 points per
  message and per-point offsets spanning 0–100 ms; IMU 200 Hz with acceleration
  in g (magnitude about 0.99); about half of returned points were (0, 0, 0)
  no-return entries. After sync, IMU stamps alternated near 4.26 and 5.78 ms
  rather than a uniform 5 ms; this pattern still needs a longer recording.
- **First recording.** A 59.3 s stationary bag (230 MiB) had no frame or IMU gaps:
  592 frames, 199,996 points/s, IMU 199.999 Hz. IMU receive latency was
  0.72/0.99/1.25 ms (p1/p50/p99) with a −0.86 ppm trend in 5 s minima, consistent
  with sustained PTP lock. 52.1% of points were no-return entries. Import it with:

  ```sh
  conda deactivate
  source /opt/ros/jazzy/setup.bash && source ~/ws_livox/install/setup.bash
  tools/splatrig-ros import-livox <bag> --output <recording>
  ```

## MAX2 checks on a new rig

Characterize these together on the intended firmware and host:

1. Recording and preview can run simultaneously in the selected 360 mode.
2. Preview dimensions, projection, buffering, frame drops and PTS are understood.
3. Original .360 chapters and GPMF can be retained and decoded reproducibly.
4. Preview and original media can be associated with an explicit clock model.
5. Output orientation remains calibrated while the physical rig rotates.

Open GoPro supports MAX2. Its FAQ says recorded metadata becomes available after
the file is saved, and command execution is not deterministic synchronization.
Use live rig poses for the online camera trajectory, then refine high-resolution
frame association from the saved media. Online preview poses remain provisional.

Evaluate Labs NROT and stitch-depth controls in a controlled rotation sequence.
Removing rotation stabilization alone does not prove a perfectly central camera,
remove rolling shutter or eliminate stitching parallax. Test near objects and
seams before trusting projected depths.

### Local MAX2 preview check

One MAX2 (firmware H24.02.01.22.00, Open GoPro 2.0) was tested over USB. It appears
as a CDC-NCM network interface; give it a DHCP connection with no default route
(`ipv4.never-default yes`). The camera serves HTTP on port 8080 at the subnet's
`.51` address. Test sequence: enable wired control, load the video preset, start
the preview stream, record about 10 s, then stop, reload the photo preset and
release control. The preset reload returned HTTP 500 while the camera was busy and
succeeded after it became idle.

- Preview: MPEG-TS over UDP port 8554, HEVC Main 1408×704 at 29.97 fps, plus audio
  streams. The picture is **two unstitched fisheye circles side by side**, not
  equirectangular. Decoding joined mid-stream reports missing references until
  the next keyframe.
- Preview during recording: frames continued at 30 fps, with gaps of about 1.9 s
  when recording started and 1.2 s when it stopped.
- Preview PTS stayed continuous across those gaps, so preview timestamps are not
  wall-clock time and must not be used for association.
- Recordings were saved as `.360` files. The [processing trials](#process-a-recording)
  also exercised decoding. Check stitching at close range and verify exposure
  timing separately.

## Indoor/outdoor acceptance captures

Use a small room, a long corridor, a building exterior and a continuous
indoor-to-outdoor walk. Include revisits, turns, slow/fast motion, blank walls,
glass and moving objects. Record dropped packets/frames, clock residuals,
latency, trajectory gaps, loop correction and resource use.

Check image reprojection and held-out rendering quality separately from LiDAR
surface agreement. Model appearance does not establish metric accuracy.
AnyReplica's pose experiments are useful precedents for this distinction.

## Live capture console

Commands that need ROS 2 run through `tools/splatrig-ros`, which starts a clean
environment (no conda), sources ROS 2 and `~/ws_livox` (override with `LIVOX_WS`)
and appends the repository to the ROS `PYTHONPATH`. Setting `PYTHONPATH=…/src`
directly after sourcing ROS replaces the ROS entries and hides `rclpy`.

### One-command start

`tools/splatrig-ros start` runs the start-up checks, starts `livox_ros_driver2`
(`msg_MID360s_launch.py`, override with `--driver-launch`) unless a driver node is
already running, then the console with live GLIM (`--no-slam` to skip), and opens
the Map view in the default browser (`--no-browser`). Ctrl+C stops the console,
GLIM and a driver it started; a driver that was already running is left alone.
`tools/splatrig-ros doctor` prints the same checks and exits non-zero on a failure:

- ROS 2 environment, the installed driver configuration and GLIM;
- the NIC that holds the configured `host_ip`, and whether the LiDAR answers ping;
- exactly one ptp4l on that NIC with `--ptp_minor_version 0`;
- a running driver node (reused), the MAX2 USB link and a free console port.

Addresses and the NIC name are read from the installed `MID360s_config.json` and
the host interfaces, so nothing machine-specific is stored in the repository.
`sudo tools/install-ptp-service <nic>` installs `splatrig-ptp@<nic>.service`
(`ptp4l -i <nic> -S -m --ptp_minor_version 0`), bound to that interface so it
starts at boot or when the USB adapter is plugged in; stop a manually started
ptp4l first, since exactly one may run (`--remove` uninstalls).
`tools/splatrig-app --install` adds a "SplatRig" menu entry that runs `start` in a
terminal and keeps the window open afterwards so messages stay readable.
`tools/splatrig-ros` passes the desktop session variables through so a browser
can open. Tested on this machine: doctor, and `start` in an isolated ROS domain
with a replayed bag (10 Hz odometry, one GLIM, stopped in 1 s); the driver-start
path, the PTP service and the menu entry are covered by unit tests or file
validation only, not yet by a cold start.

### Console details

`splatrig live` serves a local page at http://127.0.0.1:8090/ (localhost only),
laid out like a phone scanning app.
- **Full-screen view:** the SLAM map, or the last second of LiDAR points in the
  sensor frame without SLAM.
- **Top centre:** the timer and one guidance message.
- **Right:** a tool rail.
- **Bottom:** a heading-up mini-map and the round record button.

The button starts a `ros2 bag record` of the raw Livox topics plus a MAX2 recording
in a new folder under `~/captures`. Run it
with the system Python after sourcing ROS 2 and the driver workspace, with ptp4l
and the driver already running:

```sh
tools/splatrig-ros live            # --gopro none for LiDAR only
```

- The page is a monitoring aid. Preview frames are labeled not exposure-timed, and
  `capture-log.json` records host command times only; LiDAR and camera starts are
  approximate, not synchronized.
- POST requests require an `X-SplatRig: 1` header. The server never binds to other
  interfaces; phone access needs a separate, deliberate setup.
- **Guidance during a scan** (`scanguide.py`). The console uses GLIM odometry to
  predict a photo after 0.15 m or 10° and counts it when the turn rate is at
  most 30°/s. A wait of more than 0.5 s counts as a stretch too fast for photos.
  [Offline selection](#dataset-quality-steps) also considers recorded exposure.
  - A short fast turn, such as a corner, costs only that turn's photos. It shows an
    orange "Turning fast" message. The red message and the red frame come only when
    a photo has stayed due for 2.5 s.
  - Coverage: at each photo, the newest scan marks 25 cm cells as seen from the
    photo's horizontal direction (10° bins). A cell with views spanning 30° or more
    is covered.
    - The record button's ring shows the covered share: blue progress below 60%,
      green from 60%. Low coverage is progress, not a fault, so the ring is never red.
    - **Coverage** colours the cells from red (one direction) through orange to
      green, in the map and the mini-map.
  - Revisits: after 5 m of new ground and 40 s, the console asks for a return to a
    scanned area so SLAM can correct drift. Coming within 0.8 m of route older than
    20 s confirms it.
  - One message is shown at a time, most important first:
    1. LiDAR or SLAM failures
    2. too fast for photos for 2.5 s (red), or for a moment (orange)
    3. no PTP
    4. MAX2 problems
    5. back in a scanned area
    6. return prompt
    7. nearly too fast
    8. first-photo hint
  - A blocking problem while recording draws a red frame around the screen.
  - A motion meter appears above the button while recording, from 70% of the turn
    or speed limit. "Nearly too fast" appears from 90%.
  - The meter and the messages use the turn over 0.7 s, while the photo rule uses
    0.35 s. Hand tremor turns back and forth and cancels over the longer window; a
    real turn does not.
  - The SLAM entry in **Devices** is orange, not red, while GLIM starts.
  - The guide's numbers predict the dataset; the dataset itself is decided offline.
- **Tool rail:**
  - Follow: behind the rig, heading up.
  - Top view.
  - Coverage.
  - Ceiling: hide points more than 1 m above the rig.
  - Live scan.
  - Camera: MAX2 preview, picture in picture.
  - Captures.

  **Devices** (top left) lists LiDAR, IMU, clock, MAX2, SLAM and calibration, and
  its dot shows the worst state.
- **After Stop**, a review sheet shows:
  - duration, distance, photos and coverage;
  - notes on one-sided surfaces, stretches too fast for photos, long walks without
    returning, and a missing MAX2 video;
  - one primary action: **Make 3DGS dataset** when a calibration exists, otherwise
    **Use as calibration**.

  **Captures** opens the same sheet for an earlier recording.
- The two buttons run `calibrate-gyro` (**Use as calibration**) and `process-capture`
  (**Make 3DGS dataset**), the same functions as the commands. The sheet then shows
  each step with a progress bar, and the result or the error. Jobs started while
  another runs wait in line; a waiting job can be removed.
- **Scans** (`library.py`) lists the recordings like a project library.
  - **Cards:** cover, name, date, duration, size and status (Not processed,
    Calibration, Queued, Processing n/9, Dataset ready, Failed), plus tags such as
    LiDAR only or current calibration.
  - **Cover:** the live map snapshot taken at Stop, or else the dataset's first photo.
  - **Names:** automatic names ("Monday afternoon scan") are numbered when they
    repeat; a scan can be renamed (40 characters).
  - **Search, sort and filter:** search by name; sort by newest, oldest, name or
    size; filter by with or without a dataset.
  - **Select mode** deletes several scans at once.
  - **Storage line:** recordings, results and free space.
  - **Where data lives:** captures are not modified. Names, the guide's summary at
    Stop and covers live in `<output-root>/library/`.
- **Deleting** moves the capture and its results into `.deleted` folders with a
  dated marker.
  - Recently Deleted shows the days left and can recover a scan or delete it for
    good. Deleting for good asks for DELETE to be typed, and the server refuses an
    unnamed purge without `all: true`.
  - Expired scans are removed when the console starts (30 days).
  - Scans that are recording, processing, waiting, or the current calibration
    cannot be deleted.
- **Preview dataset** draws the dataset's coloured points to check alignment by eye.
  - The scan opens in an overview. A yellow dot marks each capture position, with a
    line along the walked path; there is no mark per image.
  - Thumbnails: one per position (its front view, masked pixels tinted red), numbered.
  - Choosing a position shows its directions (Front, Front right, …, Back up). The
    eye moves to that camera with its field of view, and the photo is laid over the
    points with an opacity slider.
  - Dragging leaves the photo. The selected position turns blue and the photo's
    viewing pyramid stays drawn, showing where and which way it was taken.
  - Keys: ← → change position, ↑ ↓ change direction, Esc returns to the overview.
    Overview, ‹ and › do the same.
  - The rail shows only Top view, Ceiling, Positions (show or hide the marks) and
    Points (small, medium or large); map-only tools are hidden.
  - Behavior:
    - One job runs at a time, in the background.
    - The panel shows the current step and then the result or the error.
    - Jobs are refused while recording, and Record is refused while a job runs.
  - Output:
    - The desktop launcher, `start` and `live` use `runs/` in the SplatRig project.
      A standalone wheel without a checkout uses `runs/` in the working directory.
      Pass `--output-root` to choose a different folder.
    - Existing results stay in place. To open the previous library, run
      `tools/splatrig-ros start --output-root ~/splatrig-runs`.
    - The calibration goes in `calibration-<capture>`, the dataset in `<capture>`,
      and a scene trained from it in the same folder, as `<capture>/splat`.
    - A repeated run gets `-2`, `-3`; nothing is overwritten.
  - Saved settings:
    - The newest calibration and camera offset are kept in
      `<output-root>/console.json`.
    - With the default recording and output folders, the console reads the previous
      `~/splatrig-runs/console.json` if `runs/console.json` is missing. It saves
      changes only in `runs/console.json`.
    - They draw the camera pose in the Map view right away.
    - A restarted console uses them, unless `--calibration` or `--camera-offset` is
      given. A value given that way becomes the saved one.
  - Stopping the console mid-job publishes nothing and names the leftover
    `.<name>-work` folder.
  - Checked through the API and the page with the 35 s rotation capture of
    2026-11-16:
    - Calibration took 13 s, with gyro correlation 0.998.
    - The dataset took 77 s: 14 frames, 70 images, 270 frames skipped as too fast,
      and no masks, because the rig travelled 0.82 m.
- With the MAX2 preview running, ~380 KB Livox frames overflowed the 208 KiB default
  UDP receive buffer and best-effort DDS dropped whole frames (1–3 Hz). `live`,
  `ros-pointcloud` and the bag recorder they start use the packaged Fast DDS profile
  (shared memory, 4 MiB UDP buffers) unless a profile is already configured; a
  separately started `ros2 bag record` should set `FASTRTPS_DEFAULT_PROFILES_FILE`
  to `src/splatrig/assets/fastdds.xml`.
- `--slam` also starts `glim_rosnode` (CPU modules, ROS publishing enabled) in a
  temporary folder, feeds it the Livox frames as PointCloud2 with per-point time on
  `/splatrig/glim_points`, and adds a **Map** view: GLIM's corrected scans in a 5 cm
  voxel map, the route (2 cm spacing) and the current IMU pose. A voxel joins the
  map only when scans at least 0.5 s apart both return from it, and unconfirmed
  voxels expire after 10 s, so people walking past or a swinging arm leave no
  trail; returns within 0.6 m of the sensor (the operator, the cable, a desk right
  under the rig) stay out of the map but remain in the cyan newest scan. Without
  PTP the LiDAR and IMU stamps are host arrival times, GLIM drifts while moving and
  walls double; the SLAM chip says so. With
  `--calibration calibration.json --camera-offset X Y Z` the MAX2 forward axis is
  drawn too. `?view=map` opens the Map view; "Hide ceiling" drops points more than
  1 m above the current pose. The live map is not moved by later loop closures and
  is a preview; datasets still come from the offline run of the recorded bag.
  Replaying the 27 s rotation bag in an isolated domain gave 10 Hz odometry and a
  17k-voxel map (23k before confirmation was required) with no dropped voxels.
- Every scan starts a new SLAM session. Pressing the record button clears the live
  map, route and pose and restarts GLIM, so drift from earlier scans or from time
  between scans does not carry over. GLIM needs a few seconds to start, which is
  why scans begin by holding still.
  Datasets were never affected: each is rebuilt by its own offline GLIM run.
  Checked by replaying a recorded bag into a console and recording twice: the map
  emptied at each start and was tracked again within 6 s, with one GLIM throughout.
- The map and route grow only while a scan is recorded. After Stop they stay as
  recorded, for review; between scans only the newest scan and the pose update.
  Before 2026-12-03 the idle console kept adding to them. They took in the drift of
  a rig carried around, and the page downloaded the whole map every second
  (1.1 MB/s at 68k voxels). Idle console memory fell from 238 MB to 99 MB; CPU did
  not change (39% of a core before, 41% after).
- The console reads each LiDAR frame from its serialized form (`livoxcdr.py`).
  - rclpy took 33 ms to turn a frame's 20k points into Python objects, and packing
    them for GLIM, the page and the clock check took 7 ms more. That was about 40% of
    a core at 10 Hz, recording or not.
  - Reading the frame with numpy and packing whole arrays takes 0.5 ms. On 100
    frames of a real scan the output matched the old code byte for byte.
  - A side console receiving the LiDAR and IMU this way used 6.5% of a core. The
    full console with live SLAM, idle, went from 41% to 7.5% (GLIM is a separate
    process, about 19%).
  - numpy comes with ROS 2. Without it the console falls back to the old path.
- Checked with Playwright and Chrome at 1280×800 and 390×844 on copies of real
  datasets: library, search, detail, preview, a photo laid over its points (walls,
  monitors and the desk line up), and leaving the preview, with no page errors.
- The pose is polled every 0.1 s and GLIM's newest scan ("Live scan", cyan) every
  0.2 s. The map and route are fetched at most once a second, and only when they
  changed; the coverage cells every 2 s.
- Checked by replaying the 35 s capture of 2026-11-16 into a console in an isolated
  ROS domain, driving Chrome with Playwright at 1280×800 and 390×844:
  - record, coverage and top view, stop, review sheet, captures list;
  - a real **Use as calibration** job: offset −7.3, 2.0, 7.4 cm;
  - no console errors.
- GLIM runs in its own session, so a console that dies without its cleanup leaves
  it running, and a second GLIM then writes another world frame into the same map
  (doubled, thick walls and a tangled route). The console stops GLIM on Ctrl+C,
  SIGTERM and SIGHUP, each shutdown step running even if an earlier one fails;
  every live folder records its owner PID, and a new console stops GLIM left by a
  console that no longer exists. More than one odometry publisher turns the SLAM
  chip red. Verified by killing a console with SIGKILL and starting another one.
- `splatrig ros-pointcloud` republishes CustomMsg as PointCloud2 for RViz2/Foxglove
  (no per-point time).

### Scans from other recorders

A capture source lets **Scans** list and process folders that another recorder
wrote beside the console's own, such as the capture bundles of the SplatRig Capture
phone app. SplatRig does not read their format; the source does, and SplatRig
calls it (`sources.py`, which also describes what a source provides).

- **Setup:** the source's package must import in the console's Python. With
  `tools/splatrig-ros`, put its path in `SPLATRIG_PYTHONPATH` in
  `~/.config/splatrig/env`. `SPLATRIG_SOURCES` names the source modules, separated
  by commas. Without it the console tries `splatrig_capture.console` and carries on
  when that is not installed; a source that fails to import is reported at start.
- **Listing:** such a scan carries the source's tag (for example iPhone), its
  duration and walked distance, and the notes the source gives, such as the phone's
  check that the camera mount has not moved.
- **Calibration:** each scan brings its own, found by the source. The console's
  current calibration and camera offset neither apply to it nor change because of
  it, so **Use as calibration** and the offset fields are not shown. A scan without
  a calibration, a calibration scan and a scan without MAX2 video are refused with
  the reason.
- **Datasets:** **Make 3DGS dataset** runs the source's processing in the same queue
  and output root, with the steps the source names. A phone bundle's first step
  copies the `.360` from the MAX2 on USB, found by the file name the phone
  recorded; the job stops if that video's gyro does not follow the scan.
- **How the scan was walked:** once a dataset exists, the scan's page and the
  finished job say when it will train poorly, from the frame selection in
  `process.json` (`quality_notes` in `keyframes.py`):
  - the photo positions lie within 2 m of each other (`span_m`, the largest
    distance between two of them);
  - there are fewer than 30 positions;
  - 40% or more of the video could not be used because it would be smeared. The
    note names the turn rate that was the limit; when the exposure is so long
    that the limit falls under 20°/s it says so and asks for more light.

  The phone scan of 2026-12-07 had 13 positions within 1 m and 58% of its video
  too fast. Trained in LichtFeld, it showed floaters and smeared surfaces away
  from those positions.
- **Import:** a source that can read a device adds a bar at the top of **Scans**.
  - It shows whether the device is connected, offers **Import new scans**, and
    shows progress while copying.
  - A source that can list the device's scans offers **Choose scans** and
    **Import all new** instead. **Choose scans** lists the scans not yet here, with
    date, duration, size and a tag for a calibration scan, a scan without video or
    one deleted here; only the ticked ones are copied.
  - **Import all new** skips scans deleted in the console; choosing one brings it
    back.
  - When done, it lists what was imported, what was already here and what was
    refused, with the reason.
  - Imports are refused while recording.
- Checked with stand-in sources in the tests. Checked once in a browser (1280 and
  390 px wide, no page errors) with the 2026-12-04 phone bundle, through a
  temporary adapter around SplatRig Capture's existing `process`:
  - the scan was imported from a copy of the app's Documents folder, with its
    calibration found through the phone's mount check;
  - the dataset was made from the page: 152 images from 19 positions, 469,915
    coloured points, the same as the command line on that bundle;
  - the adapter read the `.360` from a local copy, because the MAX2 had been
    unplugged; the page reported the missing camera on the first attempt.

- Checked on 2026-12-07 with an iPhone on USB, through the same adapter:
  - importing all new scans copied 16 bundles (868 MB) in about 30 s, none
    refused, and kept the phone's calibration;
  - **Choose scans** listed the 16 and copied only the two that were ticked;
  - the dataset of that day's scan was made from the page, with the `.360` copied
    off the MAX2 on USB: 104 images from 13 positions, 266,957 points, all 104
    photo poses refined (0.90 px), in 87 s.

  The source that SplatRig Capture will provide is not yet checked.

### Training from the console

With LichtFeld Studio available (`SPLATRIG_LICHTFELD`, or `LichtFeld-Studio` on
PATH; `doctor` reports it under 3DGS training), a scan that has a dataset shows
**Train 3DGS scene**. Training is a job in the same queue as calibration and
datasets (`train.py`, `processing.py`).
- **What runs:** `LichtFeld-Studio --headless … -d <dataset> -o <work folder>`,
  with every setting below on the command line, so a run does not depend on the
  trainer's defaults. LichtFeld Studio is GPL-3.0; SplatRig starts it as a program
  and contains none of it.
- **Settings:** shown open under the scan's buttons, in four groups. They are the
  trainer options and SplatRig controls for depth and scoring.

  | Setting | Trainer option | Usual |
  |---|---|---|
  | Steps | `-i` | 15,000 |
  | Step scale | `--steps-scaler`; scales the whole 30,000-step schedule and replaces Steps | not used |
  | Colour detail (SH degree) | `--sh-degree` | 3 |
  | Most splats | `--max-cap` | 5,000,000 |
  | Image size | `-r` (auto, full, 1/2, 1/4, 1/8) | auto |
  | Widest image | `--max-width`, 0 for no limit | 3840 |
  | Origin | `--centralize` | as scanned (`off`) |
  | File format | `--export` (ply, sog, spz) | ply |
  | Exposure correction | `--exposure-correction`, `--ppisp`, `--bilateral-grid` or none | exposure with a local grid |
  | Mip filter | `--enable-mip` | off |
  | Masks | `--mask-mode`, only when the dataset has `masks/` | ignore |
  | Calibration correction | `--no-calibration-correction` when off | on |
  | Keep images in memory | `--no-cpu-cache` when off | on |
  | LiDAR depth | `--depth-mode` in SplatRig, off, dataset or mesh | off |
  | Depth weight | `--depth-weight` for metric depth supervision | 0.05 |
  | Hold out every Nth position | `--holdout-every` in SplatRig, 0 for all views in training | 0 |
  | Score every Nth photo | none; it sets the scoring after the training, 0 for no scoring | 1 |

  - An origin other than as scanned moves the scene away from the scan's
    coordinates, so it no longer lines up with the LiDAR points.
  - A value the trainer would refuse is refused when Train is pressed, with the
    reason.
  - The settings of the last training started are kept in
    `<output-root>/console.json` and offered again, also after a restart.
  - Colour is 8-bit PNG without EXIF. Normal supervision remains unavailable.
  - [Mesh depth and whole-position holdouts](DEPTH.md) are optional and can be combined.
- **Order:** the button also works while the scan's dataset is being made or
  waiting. The training then waits in line and takes the newest dataset when it
  starts. Without a dataset, made or coming, it is refused.
- **Progress:** load, train, save and score, preceded by mesh generation when selected. The training step is read
  from the end of the trainer's output about once a second and fills the bar. The
  trainer reports no steps while it scores.
- **Output:** `<output-root>/<capture>/splat/`, inside the folder of the dataset it
  was trained from, with
  - `splat.ply`, the trained scene (`splat.sog` or `splat.spz` in those formats);
  - `train.json`: the dataset folder and run it came from, the trainer's path and
    version, the command, the settings, steps, splats, seconds and whether masks
    were used;
  - `train.log`, the trainer's output;
  - `evaluation/`, the scores (see Scoring below), added once the scene is in place.

  The folder appears only when the trainer succeeded. A failed run leaves
  `<capture>/.splat-failed` with the log, and the error shows the trainer's last
  lines. The dataset is read only.
- **Space:** a run is refused when the output root has less free space than
  1 kB per splat allowed: 5 GB at 5 million. At
  5 million splats the scene is 1.2 GB and the trainer's project file
  1.7 GB, with a second copy while it is rewritten. The project file is removed
  after the export (`train --keep-project`
  keeps it, to resume in LichtFeld).
- **Again and deleting:** **Train again** writes `<capture>/splat-2` and keeps the
  earlier scene; the newest is the one shown. When the dataset was made again
  after the training, the new dataset is `<capture>-2`, the scene stays in
  `<capture>`, and the scan says the scene shows the earlier dataset.
  **Delete 3DGS scene** removes the scenes and keeps the dataset. **Delete
  dataset** empties the folder of what the dataset job wrote and keeps its
  `splat` folders (and a `mesh` folder, if you made one there). Deleting the scan
  moves the whole folder to Recently Deleted.
- **Open the scene** starts `LichtFeld-Studio -v splat.ply` on the console's
  computer. It needs a desktop session; otherwise open the path yourself.
- **Stopping the console** during a training stops the trainer, removes what it
  had written and publishes nothing; `<capture>/.splat-work` keeps the log.
- **Scoring:** after the scene is in place it is rendered from the camera of every
  Nth photo and compared with the photo (`evaluate.py`). SplatRig does not render:
  `LichtFeld-Studio eval splat.ply -d <dataset> --eval-all` does, with the image
  size, masks, origin and mip filter of the training, and gives PSNR, SSIM and LPIPS
  for each photo.
  - `evaluation/index.html` is the report, opened by **Quality report**: the
    scores of the set, PSNR along the capture (every photo and the mean of each
    frame), how the photos are spread, each lens, and the 12 lowest photos and four
    typical ones (25th, 50th, 75th and 95th percentile) beside their renders.
    `evaluation.json` has the set's and each lens's scores, `photos.csv` one row per
    photo, `views/` the pictures and `evaluation.log` the trainer's output.
  - The pictures come from a second run over those photos alone, so the trainer
    does not write a picture of every photo (about 8 MB each at 1600 px).
  - By default the scores measure fit to training photos. With a holdout,
    only views at reserved positions are scored. The scene is scored as exported.
    Per-photo exposure models are omitted, so differences in exposure count
    against the score. Masked pixels stay out of the comparison.
  - The second PSNR is measured after shifting each render onto its photo.
    Many factors can contribute to this difference, including pose and timing.
  - Every Nth photo is counted in name order. When that would always land on the
    same lenses (every 8th of 8 lenses), the next N that reaches every lens is used.
  - A scoring that fails leaves the scene as it is, says why in the finished job
    and keeps the log in `splat/.evaluation-failed`.
  - `splatrig evaluate <scene folder>` scores a scene that has no evaluation, such
    as one trained before this step existed (`--every`, `--worst`, `--replace`,
    `--dataset`, `--trainer`).
- The same from the command line: `splatrig train <dataset> --output <folder>`,
  with the settings as options (`--iterations`, `--steps-scaler`, `--sh-degree`,
  `--max-cap`, `--resize`, `--max-width`, `--centralize`, `--export`,
  `--appearance`, `--mip`, `--mask-mode`, `--no-calibration-correction`,
  `--no-cpu-cache`, `--depth-mode`, `--holdout-every`, `--score-every`) and `--trainer`, `--keep-project`.
- Checked on 2026-12-09 with LichtFeld Studio `db1fa62f2` on an RTX 5070, on a
  phone scan of 91 positions (728 images, 1600 px):
  - from the command line with the usual settings: 5,000,000 splats in 386 s, a
    1.24 GB `splat.ply`; the dataset folder was unchanged afterwards;
  - from the page with step scale 0.25, 2,000,000 splats, spz and the mip filter:
    7,500 steps in 173 s, a 33 MB `splat.spz`; the page showed the step while it
    ran, and the settings were offered again afterwards;
  - the page was checked at 1280 px and 390 px wide.
  - Not checked with the real trainer: a training waiting behind a dataset job,
    and stopping the console during a training. The tests cover both with a
    stand-in trainer.
- Scoring checked on 2026-12-10 with the same build and GPU, on a scan of 312
  positions (2,496 images from 8 lenses, 1600 px) and its 5,000,000-splat scene:
  - `splatrig evaluate` scored all 2,496 photos in 898 s while another job shared
    the GPU (the training had taken 380 s): PSNR 29.56 dB, SSIM 0.941, LPIPS 0.250,
    PSNR after alignment 30.23 dB. `evaluation/` is 118 MB, nearly all of it the 16
    pictures. The lowest photos face frosted glass partitions.
  - In a first run the trainer skipped 12 photos when the shared GPU had no memory
    left for them. Skipped photos are now scored again on their own; that second
    try ran only with the stand-in trainer.
  - `splatrig train` with 300 steps and `--score-every 8` trained and then scored
    278 photos, every 9th so that all 8 lenses were reached, in 76 s.
  - The report was checked at 1280 px and 390 px wide, light and dark, and the
    scan's score line, **Quality report** and the Scoring setting in the console
    at both widths.
  - Not checked with the real trainer: a training started from the page running
    through its scoring step. The tests cover it with a stand-in trainer.

## GLIM bridge

GLIM reads PointCloud2 with a per-point time field and not Livox CustomMsg.
`splatrig glim-bag <bag> --output <dir>` writes `<dir>/bag` with `/livox/points`
(x, y, z, intensity, `t` seconds after the header stamp; no-return points excluded)
and the unchanged IMU messages; the original bag is not modified. Set GLIM's
`points_topic`/`imu_topic` accordingly and `acc_scale` to 9.80665. The MID-360
IMU offset in `conversion.json` comes from the published MID-360 layout and is not
verified for the Mid-360S. `splatrig import-trajectory traj_imu.txt --revision N
--status final --frame imu --output <dir>` converts a GLIM TUM trajectory into
`trajectory.jsonl` with exact integer nanoseconds; use `final` only for the
loop-closed `traj_*` files, never for `odom_*`.

Tested with the CPU packages from the GLIM PPA (`ros-jazzy-glim-ros` 1.2.2); its
GPU packages target CUDA 12.6/13.1 and were not tried on this RTX 50-series GPU.

```sh
splatrig glim-config --output runs/glim-config        # CPU modules, Livox topics, acc_scale
splatrig glim-bag <bag> --output runs/glim-input
ROS_DOMAIN_ID=73 ros2 run glim_ros glim_rosbag runs/glim-input/bag --ros-args \
  -p config_path:=$PWD/runs/glim-config -p dump_path:=$PWD/runs/glim-dump -p auto_quit:=true
splatrig import-trajectory runs/glim-dump/traj_imu.txt --revision 1 --status final \
  --frame imu --output runs/trajectory
```

Use an otherwise unused `ROS_DOMAIN_ID`: `glim_rosbag` also subscribes to live
topics, and a running driver injected current IMU messages into an offline run.
On the 59 s stationary bag, GLIM processed the data in 4.4 s and the IMU pose
stayed within 7.9 mm and 0.31° of its first pose. Stationary drift does not
establish accuracy while moving.

## Process a recording

For a saved capture and matching [calibration](#guided-calibration-in-the-console),
choose a fresh output path.

```sh
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json --output runs/scan
```

1. Import timed points and IMU samples, write a GLIM bag and configuration,
   run GLIM offline on ROS domain 73 by default and import `traj_imu.txt`.
2. Download the single new MAX2 `.360` file or supply a local file with `--video`.
   Downloads are refused during recording. A transfer shorter than the camera's
   `Content-Length` is removed and reported. Keep the camera awake.
3. Use the gyro offset when the angular-speed correlation reaches 0.9 by default.
   Otherwise use the recorder's estimated start time if permitted. An adapter
   requiring a matching clock fit rejects an ambiguous video.
4. Select frames, decode panoramas and assemble the timed session. Inspect
   `session-panorama/assembly.json` for points and panoramas excluded outside
   the trajectory. The default `lens` views come from the original cube faces.
5. Estimate rig occlusions, colour points, export the dataset and write applicable
   masks. Optional COLMAP refinement precedes any requested [depth maps](DEPTH.md).
   Inspect `process.json` for stages, timing, clock fit and pose source.

Use `--camera-offset X Y Z` for a measured camera centre in LiDAR metres when
the accelerometer fit does not supply one. For a manual mount, pair that offset
with `--camera-ypr YAW PITCH ROLL` in degrees and omit `--calibration`. The
reference view faces LiDAR +X with image-up along +Z. Yaw turns towards +Y,
pitch turns up and roll is about the forward axis. In either case the rig
remains `uncalibrated` and the camera clock `provisional` pending independent
verification. The job prints each stage to stderr, publishes the directory on
success and preserves `.<run>-failed` for diagnosis on failure.

`splatrig max2-frames scan.360 --output runs/panoramas` rebuilds the equi-angular cubemap from the two
5888×1920 MAX2 tracks (LEFT/FRONT/RIGHT and DOWN/BACK/TOP; the 64 px lens overlap
at each split face midline is cut) and converts every Nth original frame to an
equirectangular image. Timestamps come from packet PTS as integer media-time ns.
The hard cut leaves visible stitching parallax for near objects. Each row of faces
gets the 2 px border ffmpeg's reader expects (see "Views cut from the cube faces"
below).

First run (stationary desk, 21 s): no LiDAR gaps, 179 GLIM poses, 39 panoramas of
which 33 fell inside the trajectory, 198 cube views and a provisional COLMAP model,
in 72 s. A yaw search correlating LiDAR reflectivity with panorama brightness was
ambiguous (peaks 0.215 at −25° and 0.208 at −135°) and is not used.

### Dataset quality steps

- **Speed.** `process.json` records the seconds of each stage
  (`seconds_by_stage`). Several stages run on several cores with the same
  output:
  - Views from panoramas: one ffmpeg per panorama, several at once. Sampled images
    were byte-identical to the sequential run. `process-capture` has since cut
    its views from the recording in one ffmpeg pass (see "Views cut from the cube
    faces" below).
  - LiDAR voxel map: the point log is split by record and merged in order.
    Voxels, order, counts, colours and closest-return times were identical; centroids
    differed by 3e-15 m.
  - COLMAP pair visibility: views on several processes.
  - SAM: skipped for images with no person box and no operator place.
  - On the 37 s scan of 2026-12-02 (30 panoramas, 240 views):
    - cutting views went from 89 s to 19 s;
    - the voxel map from 36 s to 5 s;
    - choosing pairs from 14 s to 3 s.

- **Frame choice.** Frames are chosen along the GLIM trajectory, not every Nth frame.
  A frame is due once the rig moved 0.15 m (`--spacing`) or turned 10°
  (`--spacing-deg`) since the last one. Of the frames in the next 0.5 s
  (`--window`), the one that smears least is kept. Standing still therefore gives one frame, not
  dozens. `--every N` restores fixed spacing.
  - Smear is predicted per frame in pixels of a dataset view: turn rate (from the
    trajectory) × exposure time (GPMF `SHUT`, one value per video frame) × focal
    length. A frame is never kept above 0.75 px (`--max-blur`) or above 60°/s
    (`--max-turn`). At the 1/1250 s the MAX2 chose in the office scans that is
    56°/s; at 1/300 s it is 13°/s.
  - A recording without exposure times keeps the earlier fixed limit of 30°/s.
  - `process.json` (`keyframes`) records the exposure times, the turn limit they
    gave and the predicted smear of the chosen frames.
  - Why not a fixed 30°/s: the scan of 2026-12-07 lost 29 photo positions to it
    while its frames were exposed for 1/1250 s, which smears 0.4 px at 30°/s.
  - Checked on the console capture of 2026-12-03 11:58 (812 usable video frames,
    exposure 1/960 to 1/1315 s), processed in full three ways:

    | | Fixed 30°/s | Fixed 90°/s | 0.75 px, 60°/s cap |
    |---|---|---|---|
    | Photo positions | 19 | 37 | 35 |
    | Video frames not usable | 382 | 0 | 69 |
    | Views registered by COLMAP | 152/152 | 296/296 | 280/280 |
    | Mean reprojection error | 0.83 px | 0.93 px | 0.92 px |

    - The mean error rises with more photos of the same points, also for the slow
      panoramas (0.86 px to 0.95 px under 15°/s). Within the 90°/s run, panoramas
      at 45 to 60°/s were 0.05 px worse than those under 15°/s; the two above
      60°/s were 0.16 px worse with a third fewer matches.
    - Rolling shutter: every view was solved on its own and its direction
      compared with its panorama's against the turn rate (up to 66°/s). No view
      is offset in time by more than 0.6 ms, where the sensor's 15.2 ms readout
      would give 3 ms between a level view and one looking 40° up. The camera
      evidently corrects it before writing the recording.
    - Trained as above, once each, every 7th image of its own set held out:
      PSNR 30.05, SSIM 0.941, LPIPS 0.196 for the 19 positions and 30.90, 0.946,
      0.206 for the 35. The held-out images differ between the two, and the
      larger set had the same 7,000 iterations for nearly twice the images, so
      this shows no harm from the faster frames and no clear gain either.
    - Not checked: turn rates above 66°/s, exposures longer than 1/800 s, and a
      comparison on test views common to both selections. The spacing was halved from 0.3 m / 20° after a 31 s desk
  capture gave only 11 frames (55 images), too few for training. The frame filter now runs before the cubemap conversion,
  so skipped frames are only decoded; the output images are byte-identical to the
  previous order.
  - More positions from the same recording: the window holds the count back as much
    as the spacing does. On the console capture of 2026-12-03 11:58 (28 s, 5.5 m
    walked), half the spacing alone gives 52 positions against 35, and
    `--spacing 0.075 --spacing-deg 5 --window 0.25` gives 68.
    - Compared on the same held-out views, for the two console captures of
      2026-12-03: the dense positions were processed once (all views registered,
      0.97 and 1.01 px). One dataset keeps every other position, the other all of
      them, with the same poses and the same held-out views. Two runs at 7,000
      iterations, one at 14,000:

      | | 11:58, 34 positions | 11:58, 68 | 13:17, 39 positions | 13:17, 78 |
      |---|---|---|---|---|
      | Held-out views | 39 | 39 | 45 | 45 |
      | PSNR, 7,000 iterations | 30.86, 30.88 | 31.32, 31.36 | 30.92, 30.94 | 31.17, 31.19 |
      | LPIPS, 7,000 iterations | 0.205 | 0.214 | 0.215 | 0.223 |
      | PSNR, 14,000 iterations | 31.01 | 31.59 | 31.16 | 31.42 |
      | LPIPS, 14,000 iterations | 0.193 | 0.208 | 0.204 | 0.218 |
      | Render edges with no photo edge | 0.68% | 0.32% | 0.48% | 0.22% |
      | Processing | 199 s | 371 s | 202 s | 439 s |

    - The last-but-one row counts strong edges in the render with no edge in the
      photo within 3 px, as a share of the render's strong edges, at 7,000
      iterations.
    - At 7,000 iterations 29 of 39 and 30 of 45 views scored higher; the ten lowest
      rose from 27.2 to 28.2 and from 27.3 to 28.0 on average.
    - Seen in the renders: dark specks over a desk, a wall and a ceiling light,
      splatter around a hanging ornament and smears around cables are gone or
      fainter with more positions. Monitor screens, reflections on frosted glass
      and a phone screen that changed during the scan look the same.
    - LPIPS is higher with more positions at either iteration count: the renders
      are slightly softer. On the 13:17 capture, 14,000 iterations on 39
      positions scored the same PSNR as 7,000 on 78 positions and a lower LPIPS.
    - The armrest of the chair the operator sat in during the 13:17 capture
      dissolves in both datasets: the chair turns with the operator and only the
      person is masked. A chair beside the operator in the 11:58 capture is drawn
      with its armrest several times; why is not established.
    - The defaults are unchanged. Not checked: a walking scan, more than 14,000
      iterations, and positions closer than these.
- **Near points.** LiDAR points closer than 0.6 m to the sensor (`--min-range`) are
  left out of the session and `points.ply` and counted in `assembly.json`
  (`points_near_sensor`). These are the operator, the mount and the cable.
- **Lens views at full resolution.** The MAX2's two lenses look along sphere +Z and
  −Z and are stitched along the great circle z = 0. That seam runs through the
  middle of the cube's right, left, up and down views, where brightness and
  near-object parallax jump between lenses.
  - The default layout `lens` cuts four 80° views inside each lens: ahead, 40° to
    either side and 40° up. Each stays at least 8.4° from the seam; `process.json`
    records every view's `seam_margin_deg`, which is negative for a view that
    crosses it.
  - Each view is a separate COLMAP camera, so a trainer can correct exposure per
    lens (LichtFeld `--ppisp`).
  - Panoramas are decoded at 7680 px (`--width`), the MAX2's full ~21 px/degree;
    the previous 3840 px halved it. Views are 1600 px (`--size`).
  - `--layout cube-no-down` (five 90° cube views) and `cube` remain available.
- **Views cut from the cube faces, read where the pixels are.** Two reading errors
  moved what every view showed, and the panorama in between softened it.
  - The camera's cube faces have no border: pixels either side of a face edge
    continue each other. Across the edge between the front and top faces the two
    edge rows differ least, and every row further in differs more. ffmpeg's v360
    reads the layout video sites use, where each row of faces has 2 px of border
    on its outer sides. Read as recorded, each face came out 0.2% too small across
    the rows and 0.07% along them, and what a view showed jumped by 4 face pixels
    where it crossed between a face of one row and a face of the other: front to
    top, and back to either side. In the 1600 px views that was up to 2 px at the
    borders of every view and a step of 3 px through `front-up`, `back-left` and
    `back-right`, five degrees from their centres. `max2.py` now adds the border,
    filled from the nearest pixel, with chroma brought to full resolution first so
    that every plane gets the same.
  - v360 also reads a panorama as if its outermost pixel centres were the edges of
    the field ([data format](FORMAT.md#equirectangular-panoramas)). At 7680 px
    that put a step of 0.8 px down the middle of `back` and `back-up`. The input
    field is now stated one pixel short.
  - Measured with full-size images whose pixels encode their own position: with
    both corrections v360 reads within 0.04 px of the model from faces to
    panorama and faces to view (checked on the front face) and from panorama to
    view. Both conventions are probed before each conversion and a reader that
    differs is refused.
  - `process-capture` cuts its views straight from the cube faces
    (`panorama-views.json`: `pixels_from`): one Lanczos resampling of what the
    camera recorded. Before, the faces were resampled linearly into the panorama,
    saved as JPEG and resampled again. Panoramas are still written; point colours
    and people masks use them.
  - Console capture of 2026-12-03 11:58 at 68 positions, the same video frames in
    each column. Poses were refined again for each set of pictures. Trained on
    every other position, 7,000 iterations, twice, the same 39 views held out:

    | | As before | Cut from the faces, read as before | Cut from the faces, border added |
    |---|---|---|---|
    | Photo sharpness (variance of the Laplacian) | 54.6 | 82.7 | 82.7 |
    | Render sharpness | 45.4 | 60.3 | 61.0 |
    | COLMAP reprojection error | 0.975 px | 0.987 px | 0.940 px |
    | PSNR | 30.90, 30.87 | 30.63, 30.57 | 31.03, 31.05 |
    | PSNR after the trainer's alignment | 32.13, 32.10 | 32.00, 31.92 | 31.94, 31.95 |
    | LPIPS | 0.206 | 0.224 | 0.215 |
    | PSNR, photo and render blurred alike (σ 1.5 px), no masks | 27.90, 27.89 | 27.92, 27.85 | 28.07, 28.10 |

    - Each column is scored against its own photos, and sharper photos are harder
      to match: cutting from the faces alone lowered PSNR by 0.29 dB and raised
      LPIPS while the renders became a third sharper. Blurred alike, the first two
      columns score the same.
    - The border is the step from the second column to the third, on equally
      sharp photos: +0.44 dB, and the trainer's alignment of held-out views then
      gains 0.91 dB where it gained 1.36.
    - By view, from the first column to the third: `back-left` +1.15 dB, `back-up`
      +0.71, `back-right` +0.27, `front` −0.63, `front-right` −0.34, the others
      within 0.1 (about five views each, standard error 0.33 dB). PSNR rose in 18
      of the 39 views.
    - No held-out view has clearly more render edges without a photo edge or more
      badly matched area than before; one has less.
    - LPIPS against the sharper photos stays above the first column's. Whether
      more iterations close that is not measured.
  - End to end on the two console captures of 2026-12-03, with the options of the
    position-density trial above (68 and 78 positions, every other one trained,
    7,000 iterations twice, the same held-out views before and after). People
    masks and poses come out of each run, so they differ slightly between the
    columns of a capture:

    | | 11:58 before | 11:58 after | 13:17 before | 13:17 after |
    |---|---|---|---|---|
    | Held-out views | 39 | 39 | 45 | 45 |
    | Photo sharpness | 54.6 | 82.7 | 55.1 | 84.2 |
    | Render sharpness | 45.4 | 60.7 | 42.5 | 57.6 |
    | COLMAP reprojection error | 0.973 px | 0.944 px | 1.012 px | 0.989 px |
    | PSNR | 30.86, 30.88 | 30.90, 30.91 | 30.92, 30.94 | 31.19, 31.20 |
    | PSNR after the trainer's alignment | 32.05, 32.07 | 31.79, 31.79 | 32.14, 32.16 | 32.06, 32.06 |
    | LPIPS | 0.205 | 0.214 | 0.215 | 0.224 |
    | PSNR, blurred alike (σ 1.5 px), no masks | 27.97, 27.92 | 28.02, 28.06 | 30.48, 30.50 | 30.89, 30.87 |
    | Cutting views | 38 s | 20 s | 43 s | 24 s |

    - PSNR rose in 21 of 39 and 28 of 45 views. The `front` view scored lower on
      both captures (−0.58 and −0.42 dB, about five views each); why is not
      established.
    - Processing the 13:17 capture took 396 s against 439 s. Cutting views and
      COLMAP (177 s against 208 s) were faster; writing the panoramas with full
      chroma and colouring points from them took 6 s more. The 11:58 run shared
      the GPU with a training, so its total is not compared.
    - Every held-out view was compared before and after. Two `back-left` views of
      the 13:17 capture have more render edges without a photo edge; in both the
      difference lies inside the masked operator, which is not trained. No other
      view has clearly more of them or more badly matched area.
    - Along an edge between faces of the two video tracks a faint step in tone
      remains at 5× magnification; the picture lines up across it.
  - Measurements elsewhere in this document that predate this were made on
    pictures read the old way.
- **One centre per lens.** The two lenses are 34 mm apart, so the front views and
  the back views are not taken from the same point.
  - Where the number comes from: the recording's factory calibration, GPMF `SHFZ`
    in the MP4 box `moov/udta/GPMF` (−34.2 mm on the MAX2 here). `max2.py` reads it
    and `process.json` (`panoramas.lens_baseline_m`) records it.
  - What it changes: `rig.json` gets `panorama.lens_baseline_m`, and each `lens`
    view is placed 17 mm ahead of or behind the camera position, which now names
    the point midway between the lenses. Pose refinement keeps that spacing in
    its rig.
  - A recording that does not state the spacing, or states one outside 10 to
    80 mm, is processed as before with one centre.
  - Checked on the phone scan of 2026-12-07 (41 panoramas, 328 views), same
    panoramas, masks and trajectory with and without the spacing:

    | | One centre | One per lens |
    |---|---|---|
    | Mean reprojection error | 0.954 px | 0.901 px |
    | Centres against the LiDAR poses, median | 21.4 mm | 19.3 mm |
    | Centres against the LiDAR poses, largest | 39.2 mm | 31.4 mm |

    - COLMAP, left free to place the views, put the back ones 33.5 to 34.7 mm
      behind the front ones and the front ones within 1.5 mm of each other.
    - With the spacing fixed the photographs carry their own scale. It came out at
      0.961 of the LiDAR's; the dataset keeps the LiDAR scale.
    - The console capture of 2026-12-03 (35 panoramas, 280 views), processed again
      from its recording: 1.038 px before, 0.944 px with the spacing, and a median
      10.4 mm against the LiDAR poses where it was 11.8 mm. The earlier run also
      predates the wider person masks, so this pair differs in more than the
      spacing.
    - Trained on the two datasets of 2026-12-07 (same 328 images and masks, only
      the poses differ): LichtFeld at `db1fa62f2`, 7,000 iterations,
      `--mask-mode ignore`, every 7th image held out, each run twice.

      | | PSNR | SSIM | LPIPS |
      |---|---|---|---|
      | One centre | 28.68, 28.68 | 0.943 | 0.225 |
      | One per lens | 30.00, 29.94 | 0.952 | 0.215 |

    - Not checked: views that cross the seam (they keep the midpoint).
    - Letting COLMAP adjust the rig was tried and is not done. With
      `ba_refine_sensor_from_rig` on, the views' poses relative to each other
      moved by up to 0.15° and 4 mm, and differently in each scan. Same images,
      masks and trajectory with the rig fixed and adjusted, trained as above,
      each run twice:

      | Scan | Held-out views | PSNR, rig fixed | PSNR, rig adjusted | LPIPS |
      |---|---|---|---|---|
      | Phone scan of 2026-12-07, 69 positions | 79 | 30.80 | 30.69 | 0.225, 0.225 |
      | Console capture of 2026-12-03 11:58, 35 positions | 40 | 30.88 | 31.08 | 0.209, 0.208 |
      | Console capture of 2026-12-03 13:17, 35 positions | 40 | 31.14 | 31.22 | 0.216, 0.216 |

      - Two runs of one case differ by 0.04 dB at most.
      - On the first scan the held-out views of the back lens lost 0.29 dB.
      - The mean reprojection error went from 0.942 to 0.942 px, from 0.922 to
        0.908 px and from 0.944 to 0.937 px.
      - The photographs' own scale was 0.986, 1.121 and 1.041 of the LiDAR's in
        these three. The lens spacing in the dataset is scaled with it, so it is
        33.7, 38.3 and 35.6 mm there.
      - These datasets were made without the colours of the LiDAR points, which
        costs about 0.1 dB: the pipeline's own dataset of the first scan scored
        30.92.
  - On the 2026-11-16 desk scan, 26 frames gave 208 images instead of 135. The run
    took 155 s and 4.5 GB of memory, and the dataset is 634 MB.
  - LichtFeld, 30k iterations, 1M Gaussians, `--mask-mode ignore`, every 8th image
    held out. Held-out front views scored PSNR 23.68 / SSIM 0.877 / LPIPS 0.293
    against 17.87 / 0.628 / 0.438 for the previous cube layout (26 against 4
    images).
  - With 8 views per frame, `--test-every 8` holds out only front views;
    `--test-every 7` rotates through all of them.
- **Masks.** `dataset/masks/<image name>` marks pixels to ignore with 0 and usable
  pixels with 255. This is the COLMAP, nerfstudio and LichtFeld convention; train
  LichtFeld with `--mask-mode ignore`. The original 3DGS trainer ignores masks.
  - **Rig.** The LiDAR, its mount and the handle are masked from geometry, placed by
    the calibrated camera offset. The model has three parts:
    - an 8 cm-radius cylinder from 1.5 cm above the LiDAR origin, 8 cm tall
      (`--rig-radius`);
    - continued by a 3 cm handle, 40 cm long.

    On the 2026-11-16 mount this covers the LiDAR dome and its plate in the
    panoramas, and 22% of the front view.
  - **People.** People are found in each image by torchvision's Mask R-CNN v2 (COCO,
    BSD licence; weights downloaded on first use). This includes the operator's head,
    body, arms and hands, and people walking past.
    - Views looking up or down are also run at three right-angle turns.
    - Person pixels are widened by 12 px.
    - The operator stays at about the same place in the photos of one view
      direction, but the detector misses them in some photos. A pixel that is a
      person in at least 25% of a view's photos is ignored in all of them, widened by
      36 px (`operator_zone_by_camera` in the report).
      - On the 23-panorama scan of 2026-12-02, four back-left photos had no person
        mask while their neighbours masked the operator's shoulder (8–14%). They
        trained the jacket into the scene as a dark smear.
      - With the zone they are masked at 8%, and 58 photos gained pixels.
    - With SAM 2.1 in that Python (the `sam2` package from
      github.com/facebookresearch/sam2, Apache 2.0), a second pass outlines each
      person. The prompts are the Mask R-CNN boxes, plus the operator's usual place
      in each view: its bounding box and median point.
      - Of SAM's three outlines for that place, the one with the highest
        intersection over union with the place is used, and only above 0.4. The
        highest-scoring outline sometimes took in a partition.
      - Parts narrower than 40 px are removed, which clears specks on desks.
      - Near the operator's usual place, person detections from 0.3 are outlined
        too (`--weak-score`; `weak_operator_detections` in the report). Mask R-CNN
        scored the operator's shoulder seen from behind at 0.36–0.45. Elsewhere 0.5
        still applies, so a jacket on a chair is not taken for a person more often.
      - A dark shape beside the operator's shoulder in back-left renders of the
        30-panorama scan of 2026-12-02 was a jacket hung on a chair behind them,
        not something they carried. Outlining people with a widened box took it in
        too, so that was not adopted. The smear around it is ground behind the
        operator that no photo saw.
      - On the same scan the operator's back and shoulder were outlined whole in the
        back views, where Mask R-CNN found part of them or nothing. 50 operator
        prompts were used and 19 rejected; 184 images took 48 s.
      - The checkpoint (`sam2.1_hiera_base_plus.pt`, 324 MB) is downloaded on first
        use to `~/.cache/splatrig/`; `SPLATRIG_SAM2_CHECKPOINT` overrides it.
      - The PyPI package named `sam2` is a third-party upload; install from the
        GitHub repository instead.
      - Without SAM, the operator's place is ignored as described above.
    - **Across the lens seam.** The `lens` views stay at least 8° from the MAX2's
      seam, so a person standing in that direction is cut off at a view's edge. People
      are therefore also looked for in eight wide views (110°, 1024 px) cut from each
      panorama: six around looking 15° down and two looking up across the seam. They
      cover every direction, and what they find is carried into the dataset's views
      of that panorama (`masks.people.sphere` in the report).
      - Only a person the view shows part of is carried into it, one reaching the
        image's border. A carried person must score 0.5 and fill 1% of the wide view.
      - Carried people count towards the operator's usual place.
      - On the phone scan of 2026-12-07 (13 panoramas) the operator stood at the
        seam. One front-right photo showed only a hand, which was not detected and
        trained into the scene; the wide view across the seam found the whole person
        at 0.99.
        - With the wide views 39 of the 104 photos gained mask, 5.9% of all pixels
          against 4.7%. The gain includes that hand and the operator's jacket in
          all 13 back photos, where 1.5% of the pixels were masked before and 8% are now.
        - Without the two limits, a figurine, a printed box and a charm on the desk
          were taken for people in three photos.
        - Where the jacket is absent, the usual place now masks about 6% of some
          back photos: floor that other views see.
        - Masks took 22 s against 12 s.
    - The ground behind the operator is never photographed, so a trained model
      shows a smear there whatever the masks do. Turn the rig around or walk loops so
      other positions see it.
    - The helper runs in a separate Python with torch and torchvision, set by
      `SPLATRIG_TORCH_PYTHON` (or `--person-python`). Put the variable in
      `~/.config/splatrig/env`; `tools/splatrig-ros` reads it.
    - Without it, `process.json` (`masks.people`) says it was skipped. If the helper
      fails, the error is recorded and the LiDAR estimate below is used instead.
    - On the 27 s walking capture of 2026-11-16, 85 images took 7 s on an RTX 5070.
      People covered 25% of the right view, 55% of the back view and 18% of the up
      view. The operator's head, body, arms and hands were covered, and a jacket on a
      chair was also taken for a person.
  - **LiDAR operator estimate** (used only without person masks). How it works:
  - While the rig moves, a LiDAR direction (2° bins) whose returns are mostly closer
    than 0.8 m is taken to be part of the rig or the operator.
  - Those returns are carried into the camera's sphere frame and widened by 4°.
  - Directions outside the LiDAR field of view, such as the hands below the sensor,
    are not covered.
  - Nothing is estimated unless the rig travelled at least 1 m. When the rig only
    turns a little in place, nearby scene keeps its direction too.
  - A mask covering more than 25% of the sphere is rejected as implausible. A narrow
    corridor walked straight can still be mistaken for the rig.
  - `process.json` (`self_mask`) states why no masks were written.
  - `--no-masks` turns masks off.
- **Pose refinement from the photographs** (`refine.py`, on by default; `--no-refine`).
  - Why: the LiDAR trajectory with the gyro calibration put each view within about
    1° and a few millimetres. Trained 3DGS needs sub-pixel agreement.
  - How: COLMAP, run as an external program (`SPLATRIG_COLMAP` or `colmap` on PATH),
    reconstructs the views as a rig. Each panorama's views share one pose, with the
    rotations they were cut at and the lens spacing the dataset gives them; this
    is COLMAP's documented recipe for 360° images.
  - Pairs: as in prior-pose-refine, only pairs that see the same LiDAR points are
    matched. Each view is paired with its 25 most covisible views and with the same
    view 3 panoramas either side. Visibility uses 20 px cells, so points behind a wall
    do not count.
  - Into metres: a similarity puts the result into the LiDAR world frame. Its
    rotation comes from the views' orientations, because the centres of a nearly
    straight walk leave the roll free. Scale and offset come from the centres.
  - Output: `sparse/0` gets the refined poses and, as initial points, the COLMAP points
    plus the LiDAR map. `image-poses.jsonl` gets the refined poses with `pose_source`.
  - When it is used: at least 90% of the views must register. Otherwise the LiDAR
    poses stay, and `process.json` (`refine`) says why.
  - The 21 s scan of 2026-12-02 with frames twice as dense (23 panoramas, 184 views):
    - all views registered, with a 1.09 px mean reprojection error;
    - against the LiDAR poses, centres differ by a median 3.9 mm, rotations by a
      median 1.0° and at most 9.6°;
    - the largest corrections are on panoramas 15–19, where the LiDAR-pose depth
      edges float off the shelves and the refined ones lie on them;
    - 57 s in all: pairs 3 s, features 8 s, matching 6 s, mapping 40 s. Pair choice
      kept 3,343 of 16,836 pairs (20%). Matching every pair took 103 s, measured
      while a training run shared the GPU.
  - LichtFeld at `fa05c8022`, 7,000 iterations, every 7th view held out:

    | Poses | PSNR | SSIM | LPIPS |
    |---|---|---|---|
    | LiDAR | 20.41 | 0.822 | 0.355 |
    | LiDAR, then `--pose-opt` in training | 22.07 | 0.839 | 0.325 |
    | COLMAP from the photos (without rig) | 28.54 | 0.927 | 0.228 |

    The held-out views took part in the COLMAP solve but not in the LiDAR poses, so
    part of the gap is how the test views were posed.
  - A 30,000-iteration model on the COLMAP poses scored 35.0 PSNR on its own
    training views; that measures fit, not new viewpoints.
- **LiDAR depth maps (optional).** `--depth`, or `splatrig add-depth` on an
  existing dataset, writes `depths/` (see [the format](FORMAT.md)). On the 21 s
  walking scan of 2026-12-02, 112 maps took 14 s and covered a median 86% of each
  image.
  - Gaps: below the Mid-360's −7° field, within 0.6 m, and behind glass, which the
    LiDAR sees through.
  - LichtFeld, 7,000 iterations, `--mask-mode ignore`, every 7th image held out:
    PSNR 20.49 with `--use-depth-loss --depth-loss-mode ssi-depth` against 20.54
    without. That is no gain on held-out views at trained positions, so depth maps
    stay off by default. Their effect on viewpoints away from the path is not
    measured.
  - Measured again on the phone scan of 2026-12-07 (69 positions, 79 held-out
    views, LichtFeld `db1fa62f2`, flags as above): PSNR 30.92 and 30.93 without
    depth maps, 30.20 and 30.26 with them.
    - The trainer first fits every depth map to the dataset's points. Only 279 of
      473 maps were fitted (mean correlation 0.71): the points name no image that
      sees them, so points behind walls are compared as well.
    - With the LiDAR points each image sees listed in the sparse model, 466 of 473
      were fitted (correlation 1.00). PSNR was 30.42, still 0.5 dB lower.
    - Solid splats 20 cm or more in front of the LiDAR surface: 9,339 without
      depth maps, 6,708 and 9,913 with them. The count includes a desk the LiDAR
      did not scan; there the depth map shows the wall behind it.
    - So depth maps stay off, and the sparse model keeps no observation lists.
- **Trainer check (2026-12-02 and 12-03).** LichtFeld Studio from commit
  `0350159a0` (2026-11-30) does not converge on these datasets. This is still the
  case at `bcc7f590a` (2026-12-03).
  - Training-view PSNR after 3,000 iterations: 14.0, against 21.1 for `fa05c8022`
    on the same data and flags. Held-out PSNR at 7,000 iterations: 12.1 against
    20.5.
  - Restoring every default that differs between the two builds (calibration
    correction, SH schedule and regularization, opacity learning rate) still gave
    14.4.
  - A bisect gave `0350159a0` as the first bad commit. It hands a PNG image decoded
    on the CPU to training before the upload to the GPU has finished, so training
    sees partly stale images. SplatRig writes PNG. JPEG is decoded on the GPU and
    is not affected.
  - Held-out PSNR after 3,000 iterations on the 30-panorama scan of 2026-12-02:

    | Build | PSNR |
    |---|---|
    | the commit before `0350159a0` | 26.6 |
    | `0350159a0` | 15.0 |
    | `0350159a0`, same images as JPEG | 26.5 |
    | `0350159a0` without the three lines it added in `src/io/pipelined_image_loader.cpp` | 26.6 |

  - Reported upstream as MrNeRF/LichtFeld-Studio#4345 and fixed in `edca66079`
    (2026-12-03, #4346). Use a build with that commit, or one before `0350159a0`.
  - Builds from 2026-11-19 turn on calibration correction by default, which fits
    a small warp per training image. Renders are scored without that warp, so the
    plain PSNR reads lower:
    - on the same scan after 30k iterations, 30.5 against 32.9 for `fa05c8022`;
    - LPIPS 0.157 against 0.167, and 34.7 PSNR after alignment.
  - Before a long run, check a short run's PSNR with `--eval`.
- **Point colours.** The map is built with 3 cm voxels, falling back to 5 cm if
  2 million voxels are reached; the fallback is reported. Each voxel remembers the
  time of its closest LiDAR return. Its colour is taken from the panorama nearest
  in time; if the point's direction is masked, or it is within 0.3 m of the camera,
  the next of up to four panoramas within 5 s is tried. Colours are sampled at
  2048 px width. `points.ply` and `points3D` carry the colours.
  - There is no occlusion test beyond choosing the panorama nearest in time.
  - Exposure differences between panoramas are not equalized.
  - `--no-colors` keeps the old gray.
  - On the 2026-11-16 rotation capture, 159,768 of 160,468 points were coloured
    (median 0.63 s from their panorama). The whole run took 70 s. Rendering the
    coloured cloud from two keyframe poses matched the photographs: lamps,
    monitors and partitions in place.

Re-run on the 26 s gyro-rotation capture with its calibration, the whole pipeline
took 41 s:
- 746 video frames: 88 outside the trajectory, 128 turning faster than 30°/s.
- 9 frames kept, at a median 2.7°/s, which gave 45 views.
- 595k points within 0.6 m dropped; this was a desk scene.
- No masks: the rig travelled 0.28 m.
- COLMAP's `model_analyzer` read 5 cameras, 45 images and 23k points.

Before the 1 m gate, masks from this capture covered monitors and partitions near
the desk as well as the operator, which is why the gate exists. Masks have not yet
been checked on a walking capture.

### Planned handheld rig (v3, one-piece print)

Measured from the rig STL (mm, Z up, LiDAR mounting surface at z = 0): the four M3
holes form a 48 × 36 pattern centered at (0, 0); the two locating pins sit at
(0, −16) and (0, 23); the MAX2 cradle's 1/4" hole is at (0, 0) with its seat at
z = 95, between lips 27.5 apart across X, so the MAX2 lenses face ±X. The cable
holder and column are at −X. The camera mount is therefore directly above the
LiDAR mount center. Assuming the Mid-360 point origin ~47 mm above its base and the
MAX2 optical center ~35 mm above its base (both to be confirmed from the device
drawings), the nominal `--camera-offset` is `0 0 0.083` in meters, independent of
which lens faces forward. Rotation and per-capture clock still come from
`calibrate-gyro` after mounting. The column lies inside the LiDAR field of view
near the sensor and the operator stays in every panorama, so self-points and
camera masks need handling before training.

## Gyro calibration of the MAX2 mount

### Guided calibration in the console

**Calibrate the rig** asks the operator to turn the rig and calibrates by itself.
The button is under the message when there is no calibration or a weak one, and
in **Devices** at all times. It needs the MAX2.

- **Start calibration** begins a recording named "Rig calibration …". A coach
  (`calcoach.py`) reads the LiDAR IMU's angular velocity live. A card shows one
  step at a time:
  1. hold still for 3 s (below 4°/s);
  2. turn (about LiDAR +Z), tilt (+Y) and roll (+X), in that order;
  3. hold still for 2 s.
- **When a step is done.** Each turn step is done once the gyro has seen 360° of
  swing about that axis with a peak of at least 90°/s. Bars show each axis.
  Swings count for any axis at any time.
- **Weak direction.** The coach sums w wᵀ over moving samples. If the smallest
  over the largest eigenvalue is still below 0.1, it asks for more about the
  weakest direction. This is the quantity the calibration reports as its weakest
  singular value ratio and flags below 0.05.
- **After the last hold** the console stops the recording itself and starts the
  same calibration job as **Use as calibration**. The result sheet follows.
  - It reads "Good calibration" when the gyro correlation is at least 0.99, no
    axis is weak and the camera offset was measured.
  - Otherwise it says what was weak and offers **Calibrate again**.
- **Stopping early.** Stop or **Cancel calibration** ends the guide without
  calibrating. The recording is kept and can still be used as a calibration.
  After 120 s without finishing, the console stops the recording.
- **While calibrating** the speed warnings, the red frame, the motion meter, the
  tool rail and the mini-map are hidden.
- **What it checks.** The coach only checks motion. The calibration still checks
  the gyro correlation, the residual and the lever arm offline, and it can still
  refuse the capture.

### Method

With the MAX2 and LiDAR rigidly fixed together, record ~30 s that starts and ends
still and rotates the rig about all three axes, then run
`tools/splatrig-ros calibrate-gyro <capture> --output <dir>`. The MAX2 GPMF gyro
(GYRO, ~790 Hz, ORIN `ZXY`) and the Mid-360S IMU (200 Hz) measure one rotation:
the clock offset maximizes the correlation of |ω| and is refined with the rotated
vector residual; the rotation is the orthogonal polar factor of Σ l cᵀ, with
reflections rejected and the weakest singular value reported. Each gyro is
averaged over a ±4 ms window; plain linear interpolation biased the offset by up
to 1.6 ms toward sample phases with less interpolated noise.

The image axes of the MAX2 relative to its GPMF axes were established once by
projecting LiDAR depth edges into a still panorama for the four horizontal
candidates: forward = −Y, down = −Z, right = −X (stored order Z, X, Y). IORI was
identity throughout, so the stored image orientation is fixed to the camera.

`process-capture --calibration calibration.json` uses that rotation and re-runs
the |ω| correlation on every capture for its own clock offset, falling back to
the record-command time (and saying so) when the correlation is below 0.9. A
recording of the LiDAR's datagrams, such as a phone bundle, is refused instead:
its video is known only by file name, which the MAX2 reuses after its card is
formatted or swapped, so a weak fit may mean the wrong video. On 2026-12-07 the
right videos of two phone scans gave 0.998 and 0.999; another scan's video gave
0.40 and was refused in 10 s, with no dataset written.
The camera offset comes from the same capture's accelerometers. On a rigid
mount, the specific forces at two points differ by α×r + ω×(ω×r); gravity and the
rig's own acceleration cancel. Both accelerometers are box-averaged over ±15 ms,
the MAX2's is rotated into LiDAR axes and shifted by the clock offset, α is a
central difference of the Mid-360 gyro, and r (MAX2 IMU minus Mid-360 IMU) is
solved by least squares with a constant bias difference. The camera offset is r
plus the Mid-360 IMU position in the LiDAR frame.

The fit is trusted only when:
- each half of the capture gives an r within 2 cm of the other,
- the residual is under half of the signal, and
- every direction was excited.

Otherwise `camera_offset_m` stays null with the reason in `lever_arm.reason`.
`process-capture` uses `camera_offset_m` when `--camera-offset` is not given. The
console fills it in after **Use as calibration**. Two things remain unmodeled and
keep output provisional:
- the MAX2 IMU stands in for the lens center, and their separation inside the camera
  (about 1–3 cm) is unknown;
- the Mid-360 IMU position is the published Mid-360 value, not verified for the
  Mid-360S.

Measured on the first mount: |ω| correlation 0.9996, residual 2.2% of the signal
RMS, camera media time 95.8 ms after the record-command acknowledgement; the
weakest axis was barely excited (singular value ratio 0.013). On synthetic data
the method recovers the offset within 0.2 ms and the rotation within 0.04°.
Reprojected LiDAR depth edges stayed on static structures across the rotation by
visual inspection; this is not a quantified accuracy.

Second mount (2026-11-16, 35 s rotation):
- Gyroscopes: |ω| correlation 0.998, residual 4.5%, weakest axis 0.081.
- Camera offset (−0.073, 0.020, 0.074) m: the MAX2 sits behind and above the LiDAR.
  - The two halves agree within 3.6 mm.
  - The accelerometer residual is 0.065 of 0.259 m/s² RMS.
  - Direction strength is 0.90.
- Independent check against the panoramas:
  - Method: LiDAR depth edges within 4 m were projected into all 14 keyframe
    panoramas, scoring image gradient at the edges.
  - Scores: 2.44 with this offset, 2.17 for "straight above" (0, 0, 0.083) and
    1.56 for zero.
  - A 2 cm grid search peaked at (−0.08, 0.02, 0.10). That agrees in X and Y; Z is
    2.6 cm higher, which is within the unmodeled IMU-to-lens separation.
- On a simulated rigid rotation the solver recovers r within 3 mm.

Third mount (2026-12-02, guided calibration, 73 s recording):
- Gyroscopes: |ω| correlation 0.9988, residual 4.2%, weakest axis 0.285.
  - The first mount's weakest axis was 0.013 and the second's 0.081: the
    guidance's extra-rotation step works.
  - Clock 97.8 ms after the record-command acknowledgement.
- Mount: the MAX2 stands upright, front lens toward LiDAR −Y, 90° from the second
  mount.
- Camera offset (0.012, −0.004, 0.128) m, almost straight above the LiDAR.
  - The two halves agree within 5.0 mm.
  - The accelerometer residual is 0.106 of 0.363 m/s² RMS.
  - Direction strength is 0.62.
- Independent check on a 21 s, 3 m walking scan (14 keyframe panoramas, 112
  images), using the same edge method with 5 m depth edges:
  - Scores: 2.24 with this offset, 1.97 for (0, 0, 0.083), 1.84 for the second
    mount's offset and 1.48 for zero.
  - The Z profile peaks at the measured 12.8 cm.
  - A 2 cm grid search, then 5 mm, peaked at (0.012, 0.016, 0.123): X agrees, Y is
    2 cm off and Z 0.5 cm.

## Primary references

- [Livox MID-360 specifications](https://www.livoxtech.com/mid-360)
- [Livox Driver 2](https://github.com/Livox-SDK/livox_ros_driver2)
- [Livox time synchronization](https://livox-wiki-en.readthedocs.io/en/latest/tutorials/new_product/common/time_sync.html)
- [GLIM sensor setup](https://github.com/koide3/glim/wiki/Sensor-setup-guide)
- [Open GoPro](https://gopro.github.io/OpenGoPro/) and [FAQ](https://gopro.github.io/OpenGoPro/docs/faq/)
- [Labs release notes](https://gopro.github.io/labs/control/notes/)
- [LiDAR/camera calibration toolbox](https://github.com/koide3/direct_visual_lidar_calibration)
- [AnyReplica photo/pose validation](https://github.com/KuoFengYuan/anyreplica/blob/main/docs/POSE_REFINEMENT.md)

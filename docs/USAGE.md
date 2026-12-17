# SplatRig user guide

**English** | [繁體中文](USAGE.zh-TW.md) · [Home](../README.md) · [Architecture](ARCHITECTURE.md)

Choose a path by **input**. You can start with any row for which you have the files.

| Input | Action | First file to inspect |
| --- | --- | --- |
| No recording | [Check the demo](#check-the-demo) | `replay/preview.html` |
| Timed LiDAR session, with or without photos | [Build a LiDAR mesh](#build-a-lidar-mesh) | `surface/surface-report.json` |
| Rig or raw capture folder | [Record and process a scan](#record-and-process-a-scan) | `process.json` |
| Exported SplatRig dataset | [Add depth](#add-depth-to-a-dataset) or [train](#train-and-evaluate) | `depth-report.json` for mesh depth or `train.json` for a scene |
| Trained scene and its source dataset | [Evaluate](#train-and-evaluate) | `evaluation/index.html` |

## Set up the shell

Run the examples from the repository root in Bash with Python 3.10 or later.
For an existing checkout with `.venv`, skip the first line.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
splatrig --help
```

The offline core installs without ROS or CUDA. Mesh commands use the optional
CPU packages. For the rig, complete the [hardware setup](HARDWARE.md#rig-installation)
and use `tools/splatrig-ros`. It loads the ROS environment, the Livox workspace
and machine settings from `~/.config/splatrig/env`. A direct `splatrig` command
uses the active shell. Export the needed variables there or use the launcher.

Use a **new output directory** for each run. The examples use `scan` and `rotation`
as example capture names. Replace them with your own names. Each section below
is an independent recipe, so skip commands that already produced the same output.

## Check the demo

```sh
splatrig demo --output runs/quickstart/session
splatrig validate runs/quickstart/session
splatrig replay runs/quickstart/session --output runs/quickstart/replay
splatrig export runs/quickstart/session --output runs/quickstart/dataset
```

Open `runs/quickstart/replay/preview.html` locally. Orbit, zoom and toggle the
cameras. Check `runs/quickstart/dataset/report.json` for `synthetic: true` and
eight frames. Both COLMAP text and binary files are under `dataset/sparse/0/`.

The first camera in this fixture faces the room centre. Project that known
point to check the coordinate convention.

```sh
printf 'image,x_m,y_m,z_m,u_px,v_px\n00000001.png,0,0,1.52,80,60\n' > runs/quickstart/landmarks.csv
splatrig check-alignment runs/quickstart/dataset runs/quickstart/landmarks.csv \
  --output runs/quickstart/check
```

Expect an RMSE below 0.001 pixels in `runs/quickstart/check/alignment.json`.
This checks the math on a synthetic fixture. For a real scan, use
[independently measured landmarks](DEPTH.md#measure-projection-error).

To try the CPU mesh worker without devices, use the exported point map.

```sh
python -m pip install -e '.[mesh]'
splatrig add-depth runs/quickstart/dataset --mesh-depth \
  --output runs/quickstart/mesh-depth
```

Inspect `surface.ply`, `depths/`, `depth-confidence/` and `depth-report.json`
inside `mesh-depth/`. The demo stores `points.jsonl`. This example uses the
exported map and camera centres. The standalone command below needs binary beams.

## Build a LiDAR mesh

For a processed scan, choose `runs/scan/session/`. A LiDAR-only session needs
these five files in one folder.

| File | Check before running |
| --- | --- |
| `capture-meta.json` | Schema 1, +Z up, metres, LiDAR point frame and pose revision |
| `trajectory.jsonl` | Increasing rig poses covering the point times, all at that revision |
| `rig.json` | Rig calibration status and `T_rig_lidar` |
| `clock.json` | Clock anchors, rate and status |
| `points.bin` | Per-return times and XYZ in the LiDAR frame |

An [imported recording](FORMAT.md#lidar-recordings) with just points and IMU
samples still needs a trajectory and session metadata. Keep the original
recording intact. Assemble the session with time coverage and gap limits
checked. The surface command does not need a MAX2 video or camera entries.

```sh
python -m pip install -e '.[mesh]'
splatrig build-surface runs/scan/session --voxel 0.03 --optimize \
  --output runs/scan/surface
```

- Open `surface.ply` to inspect triangles and `points.ply` to inspect the
  retained samples. Both use the original world coordinates.
- Read `surface-report.json` for `provisional`, `pose_revision`, `visibility`,
  `filled_holes` and `rejected_patches`. With `--optimize`, inspect
  `optimization.removed_faces`, `moved_vertices` and `max_shift_m`.
- Omit `--optimize` and use another output path for a baseline. The optional
  pass checks occlusion, adjusts supported vertices and tests small patches
  against through-rays. It keeps poses fixed. Openings can remain. See
  [the geometric tests](DEPTH.md#refine-a-standalone-mesh).

<details>
<summary>Try standalone fitting on the synthetic room without a recording</summary>

After [creating the demo](#check-the-demo), make a separate, camera-free copy
with the same synthetic clock, poses and time per return. This example uses
the project's Python API and the demo's known trajectory.

```sh
python -m pip install -e '.[mesh]'
python - <<'PY'
from pathlib import Path
from shutil import copyfile
from splatrig.export import new_output
from splatrig.pointlog import PointLogWriter
from splatrig.session import read_json, read_jsonl, write_json

src = Path("runs/quickstart/session")
with new_output(Path("runs/quickstart/beams"), src) as dst:
    for name in ("capture-meta.json", "clock.json", "trajectory.jsonl"):
        copyfile(src / name, dst / name)
    rig = read_json(src / "rig.json")
    write_json(dst / "rig.json", {**rig, "cameras": []})
    with PointLogWriter(dst / "points.bin", {"frame": "lidar", "units": "meters"}) as log:
        for row in read_jsonl(src / "points.jsonl"):
            log.write(row["timestamp_ns"], *row["xyz"])
PY
splatrig build-surface runs/quickstart/beams --voxel 0.03 --optimize \
  --output runs/quickstart/surface
```

Check `runs/quickstart/surface/surface-report.json` for `synthetic: true`,
`raw_points: 17280` and `optimization.fixed_poses: true`. The sparse fixture
tests the file and geometry pipeline. Expect gaps in the surface.

</details>

## Record and process a scan

### Live console

1. Rigidly mount the Mid-360S and MAX2. Connect LiDAR power and Ethernet, then
   connect the camera by USB and turn it on. Start the console from the menu
   or run the following commands.

   ```sh
   tools/splatrig-ros doctor
   tools/splatrig-ros start
   ```

2. Open [localhost](http://127.0.0.1:8090/). Hold still until the map appears
   and check **Devices**. `start` launches the driver when needed and runs
   GLIM by default. Use `--no-browser` to open the page yourself.
3. On first use and after any mount change, choose **Calibrate the rig** →
   **Start calibration**. Follow the still, yaw, pitch, roll and still prompts.
   The console stops and fits the calibration automatically.
   [Good calibration](HARDWARE.md#guided-calibration-in-the-console) describes
   the motion and offset checks. The resulting dataset still carries
   provisional timing.
4. Press the round record button. Hold still for three seconds, walk slowly
   with the rig in front of you and make gentle turns. Use **Coverage** to
   revisit surfaces from other angles. Return to the start, hold still for
   three seconds and stop recording.
5. Open **Scans**, select the recording and choose **Make 3DGS dataset**.
   Keep the camera and original recording available for download.
   **Preview dataset** lets you select a photo and inspect the projected points.
   Check several views near seams, desks and other nearby objects.
6. After jobs finish, use Ctrl+C in the launcher terminal to stop the console
   and the services that it started.

Frame selection happens during processing. By default a frame becomes due
when displacement from the last selected pose reaches 0.15 m or rotation
reaches 10°. The selector searches a 0.5 s window and limits turn speed
to 60°/s and predicted blur to 0.75 px. Without exposure times, the turn
limit drops to 30°/s. The live hints predict coverage.
Inspect `process.json` for actual selection and processing results.

With a configured [capture source](HARDWARE.md#scans-from-other-recorders),
use the import controls in **Scans** to copy selected or new recordings.
An adapter may supply its own calibration. Keep the matching camera media
available if the bundle only contains LiDAR, telemetry and metadata.

### Process existing captures

For captures recorded by the live console, use a rotation sequence for
calibration and a separate scan for the scene. Reuse a valid calibration
while the mounting stays unchanged.

```sh
tools/splatrig-ros calibrate-gyro "$HOME/captures/rotation" \
  --output runs/calibration
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json --output runs/scan
```

If the calibration lacks a camera centre, supply the measured `--camera-offset X Y Z`
in LiDAR metres. For a hand-entered mount use `--camera-ypr YAW PITCH ROLL`
in degrees together with the offset, omitting `--calibration`.
For a local video use the following alternative. The capture folder must
still supply the LiDAR data and a camera start time.

```sh
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json \
  --video "$HOME/videos/scan.360" --gopro none --output runs/scan-local
```

Inspect `process.json` for the clock fit, pose source, stages and timing.
A session with a provisional rig, clock or trajectory requires
`--allow-provisional` for diagnostic `validate`, `replay` or `export`.
That flag leaves the provisional status visible.

## Add depth to a dataset

Start from an exported dataset without `depths/`. Finish any
`refine-poses` step first. The commands below write two independent copies.

```sh
splatrig add-depth runs/scan/dataset --output runs/scan/projected
splatrig add-depth runs/scan/dataset --mesh-depth --output runs/scan/with-depth
```

The first projects voxel points. The second uses the `mesh` extra to cast
rays from each registered camera. For a standard processed scan it can
discover the adjacent timed session. If the dataset moved, pass
`--session runs/scan/session` with `--mesh-depth` to identify a matching
session. Without one, the worker uses the exported map. Both formats store
**camera Z in millimetres**, with zero for invalid pixels. A standalone
`surface.ply` alone cannot provide camera depth maps.

## Train and evaluate

Configure [LichtFeld Studio](HARDWARE.md#optional-tools) in the active shell
or pass `--trainer`. In **Scans**, check **Training settings** and select
**Train 3DGS scene**. Use **Open the scene** to inspect it and **Quality report**
to see scores. **Train again** creates a new scene. You can queue training
while the same scan's dataset is being built. The console remembers your last
settings. Check the holdout and depth fields before each comparison.
At the default cap of five million splats, the trainer launch checks for
5 GB of free disk space. Allow extra space for depth maps and training copies.

For a controlled comparison, install the `mesh` extra and use a dataset with at
least five distinct positive `capture_id` values. Keep **Origin** at
**as scanned**. Compare the same photos and check for skipped images.

```sh
splatrig train runs/scan/dataset --holdout-every 5 --output runs/scan/control
splatrig train runs/scan/dataset --holdout-every 5 --depth-mode mesh \
  --output runs/scan/mesh-trial
```

| Option | Default | Use |
| --- | --- | --- |
| `--iterations` / `--max-cap` | 15,000 / 5,000,000 | Steps and maximum splat count |
| `--depth-mode` | `off` | `dataset` uses existing depths. `mesh` builds them for this run. |
| `--depth-weight` | 0.05 | Weight of the metric loss when depth is enabled |
| `--holdout-every` | 0 | 5 reserves positions 5, 10, … in sorted capture order, including every view at each position |
| `--score-every` | 1 | Request every eligible photo. Use 0 to skip automatic scoring. |
| `--export` | `ply` | Also accepts `sog` and `spz` |

Read `evaluation/index.html` and `evaluation/photos.csv` inside each scene.
Higher PSNR and SSIM and lower LPIPS indicate closer image agreement. With
no holdout, evaluation measures fit to training photos. With a holdout,
the shared seed map and pose estimation can still use the recording as a
whole. See [depth and held-out views](DEPTH.md).

Scoring runs after the scene is saved. If it fails or was skipped, run
`splatrig evaluate runs/scan/control --dataset runs/scan/dataset`. The following
command replaces an existing report only after a successful re-evaluation.

```sh
splatrig evaluate runs/scan/control --dataset runs/scan/dataset --replace
```

## Find your results

The console defaults to `~/captures/` for original recordings and project
`runs/` for settings and outputs. Override with `--captures` or `--output-root`
on `start` or `live`. A standalone wheel outside a checkout falls back to
`runs/` under the working directory unless `SPLATRIG_REPO` is set. CLI commands
with `--output` use the path you give them.

```text
runs/
├── console.json
├── calibration-rotation/calibration.json
└── scan/
    ├── process.json
    ├── session/
    ├── dataset/
    │   ├── images/
    │   ├── sparse/0/
    │   ├── image-poses.jsonl
    │   ├── points.ply
    │   └── report.json
    └── splat/
        ├── splat.ply
        ├── train.json
        ├── train.log
        └── evaluation/
            ├── index.html
            ├── evaluation.json
            └── photos.csv
```

This example shows a successful console run with scoring. Masks, depth maps,
other intermediate folders and alternative scene formats depend on the job.
A repeated console job gets a new name such as `scan-2` or `splat-2`.
Deleting a dataset and deleting a trained scene are separate operations.
Keep the dataset to score the scene again. Deleting a scan moves the recording
and results to **Recently Deleted** for 30 days. The active calibration
capture is protected. Permanent deletion requires typing `DELETE`.

## Troubleshooting

| Symptom | Check |
| --- | --- |
| No PTP time sync | Run `tools/splatrig-ros doctor`. Check the LiDAR interface and a single `ptp4l` instance. |
| Tracking lost or turning too fast | Hold still, resume slowly and revisit a mapped area. Try at least three seconds per 90° turn. |
| Missing MAX2 file | Check recording status and the corresponding original on the camera. Use `--video` for a saved copy. |
| Pose gap or revision mismatch | Check the trajectory range and revision against the source. Rebuild the session and dataset together after a correction. |
| Missing mesh packages | Install `.[mesh]` in the worker environment. Check `SPLATRIG_MESH_PYTHON` when using the ROS launcher. |
| Voxel budget exceeded | Check units and scene extent. Retry with a larger `--voxel` for `build-surface` or `--voxel-size` for replay. |
| No training action or scores | Check trainer discovery, the dataset and `--score-every`. Inspect `train.log` and any failed job directory. |

# SplatRig user guide

**English** | [繁體中文](USAGE.zh-TW.md) · [Home](../README.md) · [Architecture](ARCHITECTURE.md)

[Demo](#check-the-demo) · [Mesh](#build-a-lidar-mesh) · [Record](#record-and-process-a-scan) · [Depth](#add-depth-to-a-dataset) · [Train](#train-and-evaluate) · [Outputs](#find-your-results) · [Troubleshooting](#troubleshooting)

## Set up the shell

Use Bash in the project root with Python 3.10+. Skip the first line if `.venv` exists.

```sh
python3 -m venv .venv
source .venv/bin/activate
python -m pip install -e .
```

Replace `scan` and `rotation` with your capture names. **Use a new output path for each run.**

## Check the demo

Run the [quick start](../README.md#quick-start). Expect eight images and
`synthetic: true` in `runs/quickstart/dataset/report.json`.

<details>
<summary>Check a known landmark or generate mesh depth</summary>

```sh
printf 'image,x_m,y_m,z_m,u_px,v_px\n00000001.png,0,0,1.52,80,60\n' > runs/quickstart/landmarks.csv
splatrig check-alignment runs/quickstart/dataset runs/quickstart/landmarks.csv \
  --output runs/quickstart/check
```

The synthetic point should give RMSE below 0.001 px in `check/alignment.json`.
Use [independent landmarks](DEPTH.md#measure-projection-error) for real scans.

```sh
python -m pip install -e '.[mesh]'
splatrig add-depth runs/quickstart/dataset --mesh-depth \
  --output runs/quickstart/mesh-depth
```

The demo uses `points.jsonl`, so this builds `mesh-depth/surface.ply` and
`depths/` from the exported map.

</details>

## Build a LiDAR mesh

Use a [binary session](FORMAT.md#session-files) with `points.bin`, `trajectory.jsonl`,
`capture-meta.json`, `rig.json` and `clock.json`. The poses must cover all returns.
Photos are optional. They only colour the mesh.

```sh
python -m pip install -e '.[mesh]'
splatrig build-surface runs/scan/session --voxel 0.03 --optimize \
  --output runs/scan/surface
```

Open `surface.ply` for triangles and `points.ply` for samples. Check `surface-report.json`
for `provisional` and `optimization`. For a [baseline](DEPTH.md#refine-a-standalone-mesh),
omit `--optimize` and change the output path.

The mesh carries vertex colours when the session has photos. A session from
`process-capture` uses the `dataset/` folder beside it. Name another one with
`--dataset`, or pass `--no-colors` for a mesh without colour.

- Each vertex takes the weighted mean of the photos that see it. Near and
  head-on photos count most.
- Masked pixels, hidden vertices and the back of a surface give no colour.
- Vertices no photo sees are mid grey. `colors` in the report counts them.
- A dataset with another pose revision is refused.

<details>
<summary>Try this on the synthetic room</summary>

After the [quick start](../README.md#quick-start), copy the timed returns into a camera-free session.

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

Expect `raw_points: 17280` and `optimization.fixed_poses: true` in
`runs/quickstart/surface/surface-report.json`. The sparse fixture leaves gaps.

</details>

## Record and process a scan

### Live console

Complete [rig setup](HARDWARE.md#rig-installation). Connect the Mid-360S via
Ethernet and the MAX2 via USB.

```sh
tools/splatrig-ros doctor
tools/splatrig-ros start
```

1. Open [the console](http://127.0.0.1:8090/). Hold still until the map appears and check **Devices**.
2. For a new or changed mount, choose **Calibrate the rig → Start calibration**. [Follow the prompts](HARDWARE.md#guided-calibration-in-the-console).
3. Press record. Walk a slow loop, checking **Coverage**. Hold still for three seconds at each end.
4. In **Scans**, select **Make 3DGS dataset**. Keep the camera connected for download.
5. Check point alignment in **Preview dataset**. Once jobs finish, Ctrl+C stops the launcher.

[Other recorders](HARDWARE.md#scans-from-other-recorders) can import through **Scans**.
An image dataset still needs the matching video.

### Process existing captures

Use separate calibration and scene recordings. Reuse the calibration while the mount stays fixed.

```sh
tools/splatrig-ros calibrate-gyro "$HOME/captures/rotation" \
  --output runs/calibration
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json --output runs/scan
```

<details>
<summary>Local video or manual mount</summary>

The recording must still supply the LiDAR data and camera start time.

```sh
tools/splatrig-ros process-capture "$HOME/captures/scan" \
  --calibration runs/calibration/calibration.json \
  --video "$HOME/videos/scan.360" --gopro none --output runs/scan-local
```

If the calibration lacks a camera centre, add `--camera-offset X Y Z` in LiDAR metres.
For a manual rotation, replace `--calibration` and its path with `--camera-ypr YAW PITCH ROLL`
in degrees and supply the offset. See [mount axes](HARDWARE.md#process-a-recording).

</details>

Check `process.json` for clock fit and pose source. MAX2 results stay `provisional`.
Use `--allow-provisional` with `validate`, `replay` or `export` for diagnostics only.

## Add depth to a dataset

Finish pose refinement first. Start with a dataset without `depths/`. The first command
projects points. The second casts rays through a mesh and requires `.[mesh]`.

```sh
splatrig add-depth runs/scan/dataset --output runs/scan/projected
splatrig add-depth runs/scan/dataset --mesh-depth --output runs/scan/with-depth
```

Depth maps store camera Z in millimetres, with 0 for invalid pixels.
For a moved dataset, see [matching a timed session](DEPTH.md#reconstruct-from-timed-beams).

## Train and evaluate

Configure [LichtFeld Studio](HARDWARE.md#optional-tools) in the active shell or pass `--trainer`.
In **Scans**, use **Training settings → Train 3DGS scene → Quality report**.

This example reserves every fifth position and all its views. It needs at least five
distinct positive `capture_id` values and **Origin** set to **as scanned**.

```sh
splatrig train runs/scan/dataset --holdout-every 5 --output runs/scan/splat
```

Open `runs/scan/splat/evaluation/index.html`. Without a holdout, scores use training photos.
Depth is off by default. [Compare depth modes](DEPTH.md#compare-two-training-runs).

<details>
<summary>Training settings and scoring again</summary>

- Defaults are 15,000 steps, up to 5 million splats and 5 GB free space before launch.
- `--depth-mode dataset` uses existing maps. `--depth-mode mesh` builds them for this run.
- `--score-every 0` skips scoring. To score later, keep the scene and dataset.

```sh
splatrig evaluate runs/scan/splat --dataset runs/scan/dataset
```

Add `--replace` to replace an existing report on success.

</details>

## Texture a mesh

Vertex colours are the default and need no extra tool. A texture is an optional
step for colour finer than the vertices hold. It needs `.[mesh]` and `texrecon` from
[mvs-texturing](HARDWARE.md#optional-tools). Finish pose refinement first.

```sh
splatrig texture-mesh runs/scan/dataset --surface runs/scan/mesh \
  --output runs/scan/textured
```

`texrecon` picks one photo for each face and levels the colour across seams. It
writes many texture pages. SplatRig packs them into one image, so the folder
holds `mesh.obj`, `mesh.mtl` and one `mesh.jpg`.

- Masked pixels of the photos are not used.
- Pages shrink together when they exceed `--max-texture` pixels on a side
  (default 16384). `texture.json` gives the scale as `page_scale`.
- Faces no photo shows stay in the mesh without colour.
- `--keep-pages` keeps the original pages and their OBJ in `pages/`.

The colours are as provisional as the dataset's poses and timing. Where the mesh
is wrong, such as glass, the photo lands on the wrong surface.

## Find your results

The console stores recordings in `~/captures/` and results in the project's `runs/`.
Use `--captures` and `--output-root` to change them. CLI jobs use `--output`.

```text
runs/
├── console.json
├── calibration-rotation/calibration.json
└── scan/
    ├── process.json
    ├── session/
    ├── dataset/          images/  sparse/0/  points.ply  report.json
    └── splat/            splat.ply  train.json  train.log  evaluation/
```

Repeated jobs get new names such as `splat-2`. Deleting a scan moves its recording
and results to **Recently Deleted** for 30 days. See [output reports](FORMAT.md#output-reports).

## Troubleshooting

| Symptom | Action |
| --- | --- |
| No PTP sync | Run `tools/splatrig-ros doctor`. Check the LiDAR interface and a single `ptp4l` process. |
| Lost tracking | Pause, then return slowly to a mapped area. |
| Missing video | Check the MAX2 original or use `--video`. |
| Pose gap or revision mismatch | Check time coverage. Rebuild the map and photo poses together. |
| Missing mesh packages | Install `.[mesh]` in the worker environment. Check `SPLATRIG_MESH_PYTHON`. |
| Voxel budget exceeded | Check units. Increase `--voxel` for meshing or `--voxel-size` for replay. |
| No scores | Check the trainer, `--score-every` and `train.log`. |

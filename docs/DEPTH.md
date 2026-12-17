# LiDAR depth and held-out views

**English** | [繁體中文](DEPTH.zh-TW.md)

Depth supervision and holdouts are off by default. Keep the source dataset
for comparisons. Mesh depth uses the latest registered camera poses with a
matching timed session or the exported LiDAR map. Calibration status stays
visible. The [standalone mesh](#refine-a-standalone-mesh) is a separate output.
See [architecture](ARCHITECTURE.md#two-uses-of-a-surface) for the two paths.

## Compare two training runs

Install the optional CPU geometry worker in the repository's virtual environment.
The ROS launcher looks for `.venv/bin/python`. To use a different interpreter,
set `SPLATRIG_MESH_PYTHON` in `~/.config/splatrig/env`. The offline core and
the original point projection still work without these packages.

```sh
python3 -m venv .venv  # for a new environment
.venv/bin/python -m pip install -e '.[mesh]'
```

In a scan's **Training settings**, keep **Origin** at **as scanned**.
Set **Hold out every Nth position** to 5 and **Score every Nth photo** to 1.
Train once with **LiDAR depth** set to **off**, then choose **build mesh** and
**Train again**. Compare the reports in the two scene folders. The console
shows the newest one. The equivalent commands use the same input and two new outputs.

```sh
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --output runs/control
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --depth-mode mesh --output runs/mesh
```

The split uses positions 5, 10, 15 and so on in sorted, distinct `capture_id` order.
All registered views of those positions stay out of the training model, image,
mask and depth folders. The initial map, its colours and the camera poses may still
use the full scan. This tests novel views at the **3DGS training stage**.
Nearby or revisited positions can show much of the same scene.

- A holdout interval of 0 trains on all photos. Otherwise use 2 to 1000, up to the
  number of positions. The scan must have a positive capture ID for each view.
- `--score-every` samples eligible photos after training. Setting it to 0 skips
  scoring and keeps the split. To score a scene without a report, run
  `splatrig evaluate runs/mesh`. It reuses the split recorded in `train.json`
  and checks the camera, image list and pose metadata. Add `--replace` to
  replace a previous report on success.
- Compare the same photos in `evaluation/photos.csv` and check for skipped images.
  Higher PSNR and SSIM and lower LPIPS indicate closer agreement. Inspect fine
  edges, reflections and missing objects as well. Depth can reduce image quality.
- `--keep-project` retains the filtered `input/` when one was used. Keep the
  source dataset and use that filtered folder if the trainer asks for its data.

## Generate depth once

For repeated training runs use a new dataset folder and **use dataset** in the
console or `--depth-mode dataset` on the command line. Finish pose refinement
before adding depth. Running `refine-poses` on a SplatRig dataset with depth
regenerates the maps in the new copy using the updated camera poses. The original `add-depth` without `--mesh-depth` projects points.

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --output runs/with-depth
tools/splatrig-ros train runs/with-depth --depth-mode dataset --holdout-every 5 --output runs/reuse
```

`process-capture --mesh-depth` also generates these files after pose refinement.
The automatic Poisson octree depth uses map extent and sample spacing, from 5 to
11 for a map and up to 12 when fine samples are available. Set `--poisson-depth`
to 5–12 to override it. More subdivisions cost memory and cannot restore missing
measurements.

## Reconstruct from timed beams

The standard processed scan contains `dataset/`, `session/` and `process.json`.
Mesh training and `add-depth` discover the matching binary session in this layout.
During processing the worker receives the session directly. For a detached
dataset, pass the matching session to `add-depth`. The worker checks revision,
clock, counts and spatial agreement with the exported map. It fails on a mismatch.
A standalone dataset without a timed session uses the voxel map and nearest
camera centres for normal orientation. Its report has `visibility: null`.

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --session runs/scan/session --output runs/verified
.venv/bin/splatrig build-surface runs/scan/session --voxel 0.03 --output runs/surface
```

`build-surface` also accepts a LiDAR-only session with `capture-meta.json`,
`clock.json`, `rig.json`, `trajectory.jsonl` and `points.bin` in the
[session format](FORMAT.md). It needs no camera entries or images. Trim returns
to the trajectory during session assembly. The output contains `surface.ply`,
the retained samples in `points.ply` and `surface-report.json` with calibration
status. The visibility grid is limited to 500 million cells, up to 2 GB for
the index alone. The point arrays, octree and triangles need additional memory.
If the budget is exceeded, increase the base voxel size for a new run.

1. Apply the interpolated rig pose and LiDAR mount at each return timestamp.
   Use half-second windows to count observations of each cell and rays passing
   through it. Cells are 1.5 voxels wide with a 4 cm minimum. Each ray stops
   voting at least 10 cm or 2.5 cells before its measured endpoint, whichever
   is larger. A surface observation wins within the same window.
2. Discard cells crossed in at least three windows and more than 70% as many
   windows as observed, or observed once and crossed at least twice.
   This targets transient geometry. Time windows can share a viewpoint.
   Grazing surfaces, moving objects and reflections still need inspection.
3. Remove isolated samples. In nonplanar regions with repeated support and at
   least three returns, resample the original returns at half the voxel size.
   Orient normals toward an observing LiDAR origin. Trim Poisson vertices farther
   than two voxels from retained samples, or three in map-only mode.
4. Repair only simple, nearly planar interior loops with perimeter up to ten
   voxels and radius up to two voxels. Reject folds and unsupported centres.
   Leave larger gaps open. Patch triangles are excluded from depth supervision.

### Refine a standalone mesh

```sh
.venv/bin/splatrig build-surface runs/scan/session --optimize --output runs/refined
```

This optional pass keeps the same pose revision, rig transform and clock. It
keeps the timed rays in memory during reconstruction. Compare with an ordinary
`build-surface` run in another folder. It does not change camera depth maps or
apply a new trajectory to an existing dataset.

- An open-edge triangle can be removed when at least three rays spanning
  200 ms hit it more than 1.5 voxels early and then meet another surface within
  one voxel of the measured range. Any first hit within one voxel protects it.
- Robust point-to-plane fitting moves vertices along their normals by at most
  one fifth of a voxel. Five smoothing steps average offsets over neighbours
  with similar normals. Boundaries remain fixed and large face rotations or
  collapses cause the algorithm to reduce the step.
- After fitting, a candidate patch needs at least three returns within two
  thirds of a voxel spanning 200 ms. One ray crossing the patch more than one
  voxel before its return vetoes the patch. A ray can check multiple patches.

Inspect `optimization`, `rejected_patches` and `filled_holes` in
`surface-report.json`. The counts describe geometric decisions on the input
rays. Reflections, missing surfaces and real openings still need inspection.

### Camera depth confidence

The depth worker tests the first intersection only. The whole triangle must
be within two voxels of a trusted sample. With multiple windows, trusted cells
have observations in at least two windows and no more than one crossing per
three observation windows. The absolute incidence cosine must be at least
0.15 and camera Z must lie in (0.3, 40] metres. Both sides of jumps exceeding
the larger of two voxels and 2% of the closer depth are excluded. The existing
people and rig masks also apply.

The outputs live in the dataset or, for **build mesh** during training, in
`splat/geometry/`. Allow extra disk space for the full-resolution PNGs.

| File | Contents |
| --- | --- |
| `surface.ply` | Reconstructed surface in the LiDAR world frame |
| `depths/<image>` | Filtered 16-bit camera Z in millimetres, 0 for invalid pixels |
| `depth-confidence/<image>` | Binary validity mask, 255 for accepted depth and 0 elsewhere |
| `depth-report.json` | Pose revision, thresholds, triangle count, per-view hit and valid fractions, and empty views |

Both depth modes convert only training images from millimetre PNGs to
single-channel float32 TIFFs in metres under `input/depths/`. A 2000 sample
becomes 2.0 and zero stays invalid. This avoids the trainer's integer image
normalization. Allow four bytes per training pixel for the temporary copy.
Automatic depth generation is disabled. RGB masks are unchanged. The coverage
tile summarizes all registered views, including held-out views.

The **Depth weight** setting (`--depth-weight`) defaults to 0.05 when depth
is enabled. This conservative starting value limits the influence of inconsistent
measurements. Compare against training without depth on the same holdout.
The `training_depth` field in `train.json` records the converted format and units.
Previously trained scenes require retraining to use the conversion.

## Measure projection error

Pick distinct features on independently measured geometry and mark them in the
original exported PINHOLE images. Keep these checks out of calibration.
Use CSV columns `image,x_m,y_m,z_m,u_px,v_px`. The image is a file name such as
`00000001.png`. XYZ is in metres in the exported world frame. Pixel coordinates
increase right and down from the top left, with the first centre at (0.5, 0.5).

```sh
.venv/bin/splatrig check-alignment runs/scan/dataset landmarks.csv --output runs/alignment
```

`residuals.csv` gives projected minus observed coordinates and Euclidean pixel
error for each observation. `alignment.json` gives the mean, median, maximum,
RMSE and signed bias overall and by camera. Compare at the same resolution.
The command does not change calibration. Physical accuracy requires independent
measurements on the actual rig.

## Optional IMU interpolation before replay

For a trajectory tracking the IMU frame, `splatrig.deskew.imu_intervals` can add
poses at IMU timestamps between the original anchors. It requires the mesh
extra. Both streams must share a reference clock and the gyro must be in rad/s.
Pass the recorded specific force unit explicitly as `g` or `m/s^2`. The function
rejects missing time coverage, IMU gaps above 20 ms by default, and trajectory
gaps beyond the configured limit.

```python
from splatrig.deskew import imu_intervals

timestamps_ns, xyz, wxyz = imu_intervals(
    track, imu_rows, acceleration_unit=recording["imu"]["linear_acceleration_unit"]
)
```

Here `track` is a `Trajectory` and `imu_rows` contains the IMU records described in
[the recording format](FORMAT.md#lidar-recordings). The interpolation integrates
body rates and specific force and distributes the endpoint corrections within each
interval. The original anchor poses are preserved. This step alone cannot remove
drift between visits. Write a new revision, retain the calibration and clock
status, and recompute the map and any photo poses with that revision before
building a mesh. The standard processing commands keep their existing interpolation.

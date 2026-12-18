# LiDAR depth and held-out views

**English** | [繁體中文](DEPTH.zh-TW.md)

Depth and holdouts default to off. [Standalone meshes](ARCHITECTURE.md#two-uses-of-a-surface) do not supply training depths.

## Compare two training runs

Use the same dataset, with at least five distinct positive `capture_id` values.
Configure [LichtFeld Studio and the mesh worker](HARDWARE.md#optional-tools).

```sh
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --output runs/control
tools/splatrig-ros train runs/scan/dataset --holdout-every 5 --depth-mode mesh --output runs/mesh
```

Compare the same photos in `evaluation/photos.csv`. Check skipped images, edges and
reflections. Higher PSNR and SSIM and lower LPIPS indicate closer agreement.

The split reserves positions 5, 10, … in sorted ID order. All their views stay out of
training. The initial map, colours and poses may still use the entire scan.

<details>
<summary>Console settings and split options</summary>

- In **Training settings**, keep **Origin** at **as scanned**. Hold out every fifth position and score every eligible photo.
- Set **LiDAR depth** to **off**, then **build mesh** for **Train again**.
- `--holdout-every` accepts 0 or 2–1000, up to the number of positions.
- `--keep-project` retains the filtered `input/` if one was used. Keep the original dataset for [scoring again](USAGE.md#train-and-evaluate).

</details>

## Generate depth once

Finish pose refinement first. Use `--depth-mode dataset` to reuse the maps.
`add-depth` alone projects points. Add `--mesh-depth` for ray casting.

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --output runs/with-depth
tools/splatrig-ros train runs/with-depth --depth-mode dataset --holdout-every 5 --output runs/reuse
```

`process-capture --mesh-depth` generates maps after refinement.
`refine-poses` regenerates existing maps with the new camera poses.

## Reconstruct from timed beams

Keep `dataset/`, `session/` and `process.json` together for automatic matching.
If the dataset moves, specify `--session`. A mismatch fails validation. With no timed
session, the worker uses the map and camera centres and reports `visibility: null`.

```sh
.venv/bin/splatrig add-depth runs/scan/dataset --mesh-depth --session runs/scan/session --output runs/verified
.venv/bin/splatrig build-surface runs/scan/session --voxel 0.03 --output runs/surface
```

[LiDAR-only sessions](USAGE.md#build-a-lidar-mesh) need no photos. If the grid exceeds
500 million cells, increase `--voxel`. The index alone can use 2 GB.

<details>
<summary>Visibility, sampling and hole repair</summary>

Poisson octree depth defaults to 5–11 for a map and up to 12 for fine samples.
`--poisson-depth` accepts 5–12. More subdivisions cost memory.

1. Apply the interpolated rig pose and LiDAR mount at each return timestamp.
   Use half-second windows to count observations of each cell and rays passing
   through it. Cells are 1.5 voxels wide with a 4 cm minimum. Each ray stops
   voting at least 10 cm or 2.5 cells before its measured endpoint, whichever
   is larger. A surface observation wins within the same window.
2. Discard cells crossed in at least three windows and more than 70% as many
   windows as observed, or observed once and crossed at least twice.
   This targets transient geometry. Time windows can share a viewpoint.
   Grazing surfaces, moving objects and reflections still need inspection.
3. Remove isolated samples. Range noise spreads a smooth surface over several
   layers of cells. Fit a plane and then a quadric to the cells within four
   voxels, weighted by their returns. Where the quadric bends less than a sixth
   of a voxel and the residual deviation is under three quarters of a voxel,
   move cells within 2.5 deviations, and at most one voxel, onto the quadric
   and merge them into one layer. Drop cells beyond that with under half of
   the neighbourhood's typical returns when they lie within two voxels of the
   quadric, and under a fifth farther away. Next to a wall or an object the
   neighbourhood is not smooth. There a cell joins the surface beside it when
   it lies within 1.5 deviations, and at most half a voxel, of the planes of
   three of its cells. Thin objects and cells with strong support off the
   surface keep their positions. Relief lower than these limits is flattened.
   The report counts `sheet_cells`, `sheet_samples` and `sheet_outlier_cells`.
4. In the remaining nonplanar regions with repeated support and at least three
   returns, resample the original returns at half the voxel size.
   Orient normals toward an observing LiDAR origin. Trim Poisson vertices farther
   than two voxels from retained samples, or three in map-only mode.
5. Repair only simple, nearly planar interior loops with perimeter up to ten
   voxels and radius up to two voxels. Reject folds and unsupported centres.
   Leave larger gaps open. Patch triangles are excluded from depth supervision.

</details>

### Refine a standalone mesh

```sh
.venv/bin/splatrig build-surface runs/scan/session --optimize --output runs/refined
```

Fitting keeps poses, mount and clock fixed. It holds the rays in memory.
Compare `optimization`, `rejected_patches` and `filled_holes` in `surface-report.json`
and inspect real openings and reflections.

<details>
<summary>Face removal, vertex offsets and patch tests</summary>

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

</details>

### Camera depth confidence

Look in the dataset or `splat/geometry/` for training-time mesh depth.
`--depth-weight` defaults to 0.05. Coverage includes reserved views.

| File | Contents |
| --- | --- |
| `surface.ply` | Reconstructed surface in the LiDAR world frame |
| `depths/<image>` | Filtered 16-bit camera Z in millimetres, 0 for invalid pixels |
| `depth-confidence/<image>` | Binary validity mask, 255 for accepted depth and 0 elsewhere |
| `depth-report.json` | Pose revision, thresholds, triangle count, per-view hit and valid fractions, and empty views |

The trainer reads float32 TIFFs in metres from `input/depths/` for training images
only. Allow four bytes per pixel. Zero stays invalid. Check `training_depth` in
`train.json`. Older scenes need retraining to use this conversion.

<details>
<summary>Ray hits and validity thresholds</summary>

The depth worker tests the first intersection only. The whole triangle must
be within two voxels of a trusted sample. With multiple windows, trusted cells
have observations in at least two windows and no more than one crossing per
three observation windows. The absolute incidence cosine must be at least
0.15 and camera Z must lie in (0.3, 40] metres. Both sides of jumps exceeding
the larger of two voxels and 2% of the closer depth are excluded. The existing
people and rig masks also apply.

</details>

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

## IMU interpolation before replay

`process-capture` adds poses at the LiDAR's IMU samples between the SLAM poses, so
points and photos follow the hand's motion inside each 0.1 s instead of a straight
line. The SLAM poses themselves do not move. The working trajectory keeps them in
`anchors.jsonl`, and `trajectory.jsonl` holds the denser poses under the same
revision. `steps.imu_poses` in `process.json` gives the number of poses and how far
they are from straight interpolation.

The step needs numpy and scipy from the mesh extra. Without them, or when the IMU
does not cover the trajectory, has a gap above 20 ms, or puts a pose more than 5 cm
or 5° from the straight path, the SLAM poses are used as before and
`steps.imu_poses.reason` says why. `--no-imu-poses` turns the step off.

<details>
<summary>Python API, units and trajectory requirements</summary>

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
building a mesh. `process-capture` runs the step on the trajectory it has just
imported, before anything reads it, so there the revision stays the same.

</details>

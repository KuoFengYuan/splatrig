# SplatRig architecture

**English** | [繁體中文](ARCHITECTURE.zh-TW.md) · [Home](../README.md) · [User guide](USAGE.md)

SplatRig separates **recording**, **session assembly**, **reconstruction** and
**training**. The files at each boundary determine where you can resume.
A recording preserves sensor data. A session adds the trajectory, transforms
and clocks needed to replay it. A dataset adds registered images and an initial
3D map for training.

## From sensors to a session

```mermaid
flowchart TD
    A["Import adapter"] --> R
    L["Mid-360S · points and IMU"] --> R["Recording"]
    R --> G["Offline GLIM · IMU trajectory"]
    R --> B["Timed LiDAR returns"]
    G --> K
    R --> K
    C["MAX2 · video and telemetry"] --> V["Camera media"]
    V --> K["Clock fit and frame selection"]
    K --> S["Panoramas and PINHOLE views"]
    B --> T["Session · one pose revision"]
    G --> T
    S --> T
    M["Rig calibration"] --> T
    L --> P["Live GLIM preview"]
    P -.-> UI["Browser · motion and coverage"]
    C -.-> UI
    classDef file fill:#dcf5ea,stroke:#18745a,color:#0c483b
    class R,V,T file
```

- [`cli.py`](../src/splatrig/cli.py) dispatches commands. `start` uses
  [`startup.py`](../src/splatrig/startup.py) to start the driver if needed
  and enable live GLIM by default. `live` can attach to a running driver
  and opts into GLIM with `--slam`.
- [`live.py`](../src/splatrig/live.py) serves the [console](../src/splatrig/assets/live.html).
  `liveslam.py`, `scanguide.py` and `calcoach.py` provide the map, motion
  hints and calibration prompts. The operator uses the live map for guidance.
  Offline processing recomputes the trajectory from the saved recording.
- [`processing.py`](../src/splatrig/processing.py) runs one console job at a
  time. `library.py` handles the scan library. `sources.py` adapts other
  recorders. `livox.py` and `datagrams.py` recover timed points and IMU data.
- [`pipeline.py`](../src/splatrig/pipeline.py) coordinates `process-capture`.
  It runs GLIM in a separate process, imports `traj_imu.txt` via `glim.py`
  and uses the original MAX2 file from the camera or `--video`.
  `gpmf.py` and `gyrocal.py` align the gyro streams. `keyframes.py` uses
  trajectory motion and exposure to select frames. `max2.py` and `panorama.py`
  handle decoding and view projection. See [hardware integration](HARDWARE.md).

A LiDAR-only session can enter the next stage directly with a timed binary
point log, trajectory, metadata, rig and clock. A raw point log and IMU stream
still need pose estimation. The [synthetic demo](USAGE.md#check-the-demo)
supplies poses and images and bypasses the devices and GLIM.

## Reconstruction and training

```mermaid
flowchart TD
    S["Session"] -->|points.bin| B["build-surface"]
    B -->|optional --optimize| M["Standalone mesh and report"]
    S -->|with images| R["Replay and associate poses"]
    R --> P["Local preview"]
    R --> D["Export COLMAP dataset"]
    D --> F["Optional COLMAP refinement"]
    D --> I["Registered photos and map"]
    F --> I
    I --> Z["Optional camera Z depth"]
    I --> H["Training split"]
    Z --> H
    H --> T["LichtFeld Studio"]
    T --> E["Saved scene"]
    E --> Q["Optional photo evaluation"]
    I --> Q
    classDef file fill:#dcf5ea,stroke:#18745a,color:#0c483b
    class S,M,P,D,E,Q file
```

| Stage | Implementation and boundary |
| --- | --- |
| Replay | [`session.py`](../src/splatrig/session.py) checks input and associates returns and photos. `clock.py`, `geometry.py` and `pointlog.py` handle clocks, poses and binary records. `preview.py` embeds a sample of the map. |
| Export | [`export.py`](../src/splatrig/export.py) writes the COLMAP seed. In capture processing, `colorize.py` samples panoramas, `selfmask.py` estimates rig occlusions and `personmask.py` can add people masks. |
| Camera refinement | [`refine.py`](../src/splatrig/refine.py) can align a COLMAP solution to the LiDAR world. Check `pose_source` and registered views before generating depth. `alignment.py` independently projects measured landmarks. |
| Geometry | [`depthmaps.py`](../src/splatrig/depthmaps.py) projects points or calls the optional [`meshdepth.py`](../src/splatrig/meshdepth.py) CPU worker. `visibility.py` checks timed rays, `surfaces.py` reconstructs and repairs the mesh, and `beamfit.py` implements optional standalone fitting. |
| Training | [`train.py`](../src/splatrig/train.py) prepares inputs for an external trainer. `subsets.py` keeps all views from a reserved capture together. [`evaluate.py`](../src/splatrig/evaluate.py) renders eligible photos and writes the HTML, CSV and JSON reports. |

### Two uses of a surface

- **Standalone geometry** — `build-surface --optimize` uses timed beams to
  test occlusions, fit vertices and check repairs while holding poses fixed.
  Inspect `surface.ply` and `surface-report.json`. This job ends at the mesh.
- **Depth supervision** — `add-depth --mesh-depth`, `process-capture --mesh-depth`
  and `train --depth-mode mesh` reconstruct for registered camera views. The
  worker can use a matching timed session or fall back to the exported map
  when no session is available. A mismatched supplied session fails validation.
  It filters ray hits and writes camera Z and confidence masks. `--depth-mode dataset`
  reuses existing depth maps. Training defaults to depth off.

See [depth and held-out views](DEPTH.md) for thresholds, units and the effect of
a shared map on evaluation. No per-scene floor or wall model is required.

## Time, poses and corrections

`T_A_B` maps B into A. At reference time `t` the transforms are

```text
T_world_lidar(t)  = T_world_rig(t) × T_rig_lidar
T_world_camera(t) = T_world_rig(t) × T_rig_camera
```

The tracked frame can be the IMU. Points use their own timestamps. Photos use
the camera clock mapped to reference time. Keep integer nanoseconds, subtract
anchors before floating point operations and preserve the source times and
clock status. The world uses metres and +Z up. Cameras use OpenCV axes and
quaternions use wxyz. See the [data format](FORMAT.md).

Replay rejects extrapolation and excessive pose gaps. After a trajectory
correction, create a new revision and rebuild the map **and** photo poses.
Regenerate dependent depth and training inputs. `deskew.imu_intervals` is an
optional Python helper for IMU interpolation between anchors. The standard
CLI does not run it automatically. A final GLIM trajectory can still accompany
provisional camera timing and an unverified mount. `--allow-provisional`
allows diagnostic output and preserves those warnings.

## Process and storage boundaries

The offline core requires no ROS, CUDA or SLAM imports. The
[ROS launcher](../tools/splatrig-ros) loads device settings. External processes
handle GLIM, media decoding, COLMAP and training. The mesh worker can use a
separate Python environment selected by `SPLATRIG_MESH_PYTHON`.

Keep original captures unchanged. Console jobs use distinct directories under
the project’s `runs/` by default. `process-capture` publishes its directory on
success and preserves a failed run as `.<name>-failed`. Training saves the scene
before optional scoring, so evaluation can be retried independently. See
[output paths](USAGE.md#find-your-results), [validation](LOCAL_TESTS.md) and
[remaining work](ROADMAP.md).

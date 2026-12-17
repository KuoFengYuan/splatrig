# SplatRig architecture

**English** | [繁體中文](ARCHITECTURE.zh-TW.md) · [Home](../README.md) · [User guide](USAGE.md)

## From sensors to a session

The live GLIM map guides the operator. `process-capture` recomputes the trajectory
offline, aligns the MAX2 video to it and selects frames along the route.

```mermaid
---
config:
  flowchart: {curve: linear, padding: 8, nodeSpacing: 20}
---
flowchart TD
    lidar["Mid-360S"] -->|Import| points["points.bin"]
    lidar -->|Offline GLIM| poses["trajectory.jsonl"]
    camera["MAX2"] -->|Extract views| views["images/"]
    points --> session["session/"]
    poses --> session
    views --> session
    classDef default fill:none,stroke:#8c959f
```

`session/` also stores sensor transforms, clock parameters and image timestamps.

## Reconstruction and training

A [binary LiDAR session](USAGE.md#build-a-lidar-mesh) supports meshing without
photos. With photos, preview and export can run independently.

```mermaid
---
config:
  flowchart: {curve: linear, padding: 8, nodeSpacing: 20}
---
flowchart TD
    session["session/"] -->|build-surface| mesh["surface.ply"]
    session -->|export| dataset["dataset/"]
    session -->|replay| preview["preview.html"]
    dataset -->|train| scene["splat.ply"]
    scene -->|evaluate| report["evaluation/"]
    classDef default fill:none,stroke:#8c959f
```

`train` saves the scene before scoring. Keep the dataset to [repeat evaluation](USAGE.md#train-and-evaluate).

### Two uses of a surface

- `build-surface --optimize` fits the mesh to timed returns with poses fixed.
- [Mesh depth](DEPTH.md) casts rays from registered cameras to produce depth and validity masks. Training defaults to depth off.

## Time, poses and corrections

`T_A_B` maps B to A. The rig frame may be the IMU.

```text
T_world_lidar(t)  = T_world_rig(t) × T_rig_lidar
T_world_camera(t) = T_world_rig(t) × T_rig_camera
```

Use integer nanoseconds and subtract clock anchors before floating point math.
Reject extrapolation and excessive pose gaps. After a trajectory correction,
rebuild the map and photo poses from **one revision**, then regenerate depth.
See [coordinates and calibration](FORMAT.md#coordinates-and-calibration).

## Process and storage boundaries

The offline core runs without ROS or CUDA. GLIM, COLMAP and LichtFeld Studio
run as external programs. Each job writes to a [separate directory](USAGE.md#find-your-results).

<details>
<summary>Source files by task</summary>

| Task | Modules |
| --- | --- |
| Console and jobs | [startup.py](../src/splatrig/startup.py), [live.py](../src/splatrig/live.py), [processing.py](../src/splatrig/processing.py) |
| Recording and import | [sources.py](../src/splatrig/sources.py), [pipeline.py](../src/splatrig/pipeline.py), [glim.py](../src/splatrig/glim.py) |
| Timing and views | [gyrocal.py](../src/splatrig/gyrocal.py), [keyframes.py](../src/splatrig/keyframes.py), [panorama.py](../src/splatrig/panorama.py) |
| Replay and export | [session.py](../src/splatrig/session.py), [export.py](../src/splatrig/export.py), [refine.py](../src/splatrig/refine.py) |
| Geometry | [depthmaps.py](../src/splatrig/depthmaps.py), [meshdepth.py](../src/splatrig/meshdepth.py), [beamfit.py](../src/splatrig/beamfit.py) |
| Training and scoring | [subsets.py](../src/splatrig/subsets.py), [train.py](../src/splatrig/train.py), [evaluate.py](../src/splatrig/evaluate.py) |

</details>

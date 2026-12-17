# Local test record

**English** | [繁體中文](LOCAL_TESTS.zh-TW.md)

The entries below combine software fixtures and separate hardware trials
starting in November 2026. Measurements apply to the listed setup and input.
For current commands see the [user guide](USAGE.md).

## Standalone mesh and offline checks, 2026-12-17

With the mesh extra installed, 266 tests passed on
[the mesh refinement revision](https://github.com/KuoFengYuan/splatrig/pull/20).
The [hosted offline checks](https://github.com/KuoFengYuan/splatrig/actions/runs/49958275646)
passed on Python 3.10, 3.12 and 3.14. Optional tests depend on installed packages.

- The quick start produced eight views, 17,280 returns and 14,806 voxels.
  The known landmark projected within 0.001 px. Point projection and mesh
  ray casting each produced eight depth images.
- A separate binary copy of the synthetic returns with no cameras exercised
  `build-surface --optimize` at 0.03 m. It produced a surface, retained points
  and a report with `optimization.fixed_poses` set to true.
- A separate offline trial used a recorded LiDAR session with provisional
  inputs. The standalone mesh pipeline completed. Independent dimensions
  and camera image quality were outside that test.

## Earlier software and device checks

The demo generated a virtual room, rendered eight small PINHOLE images, supplied
a known camera/rig trajectory and synthesized timed LiDAR points. The processing
code then associated images with that trajectory, replayed the points and wrote
a COLMAP initialization dataset. It did not estimate the trajectory using SLAM.

| Check | Result |
| --- | --- |
| Geometry, timing, export and ROS-message conversion | 70 unit tests passed (panorama, LiDAR import, live console, GLIM bridge) |
| Python runtimes | Unit tests and CLI smoke passed on Python 3.12 and 3.14 |
| End-to-end CLI | Demo → validate → replay → export and clock fit passed |
| Distribution | Wheel built and installed into a clean environment; CLI smoke passed without runtime dependencies |
| Demo data | 8 images, 165 poses, 17,280 source points, 14,806 voxels at 0.05 m |
| COLMAP native reader | Read 8 registered images and 14,806 points |
| Panorama views | Synthetic 2:1 panoramas → cube views; 48 frames from 6 cameras validated and exported |
| Panorama geometry | Each view matched a direct render of the same scene; ±1° rotations never matched better |
| ffmpeg convention probe, panoramas | ffmpeg 6.1.1: 0.02 input pixels maximum error, 0.00/0.00 pixels mean bias; 0.39 and −0.09/0.11 when read without the stated field, which is refused |
| ffmpeg convention probe, MAX2 cube faces | ffmpeg 6.1.1: 0.02 face pixels maximum error with the border added; 1.73 without it, which is refused |
| COLMAP native reader, panorama views | Read 6 cameras, 48 registered images and 14,806 points |
| Physical Mid-360S, stationary 59.3 s | No frame/IMU gaps; clock `ptp_inferred` (boundary 0.9996, frame steps 0.9932) |
| Live console with Mid-360S + MAX2 | LiDAR 10 Hz, IMU 200 Hz, clock `ptp_inferred`, MAX2 preview ~15 fps served; clean camera release on exit |
| Live console browser check | Headless Chrome 1280×900 and 390×844: layout, status and no console errors. Points rendered only with virtual time; the MJPEG preview did not render headless although the server stream was verified. See the subsequent interactive check below |
| GLIM bag | Static bag → 592 PointCloud2 frames, 5,672,997 points, 11,854 IMU messages; GLIM CPU 1.2.2 ran it in 4.4 s; stationary drift ≤ 7.9 mm and 0.31° over 56 s |
| End-to-end version 1 | 21 s desk capture → GLIM → MAX2 decode → 198 views → provisional COLMAP model in 72 s; camera mount not yet measured |
| Live console in a real browser | The MAX2 preview first showed a broken image because cache-busting query strings were not routed; after the fix the user confirmed the live cloud and preview in an interactive desktop browser (narrow width checked headless only) |
| Gyro calibration, rotation capture | Angular speed correlation 0.9996, residual 2.2%, offset +95.8 ms vs command; 264-view provisional dataset with gyro clock; reprojection checked visually only |
| Guided calibration, third mount (2026-12-02) | The console stepped through hold/turn/tilt/roll/hold from the live IMU, stopped and calibrated by itself: correlation 0.9988, weakest axis 0.285, offset (1.2, −0.4, 12.8) cm; a walking scan's depth edges peaked at Z 12.8 cm |
| COLMAP pose refinement | 184 views of a 21 s scan: all registered, 1.09 px, median 3.9 mm / 1.0° from the LiDAR poses, 57 s; LichtFeld held-out PSNR 20.4 with LiDAR poses, 28.5 with COLMAP poses |
| Live SLAM map view | Rotation bag replayed in domain 76: 10 Hz odometry, 23k voxels, clean GLIM shutdown; headless 1280×900 and 390×844 with no console errors; this trial used recorded messages |
| Live map between scans (2026-12-03) | Before, the idle console downloaded the whole map to the page every second (1.1 MB/s at 68k voxels). Now the map and route grow only while recording, stay frozen after stop, and the page downloads them only when they changed: 1 request in 8 s, headless 1280×900 and 390×844, no console errors. On the rig, idle console memory 238 → 99 MB; CPU unchanged at about 40% of a core (39% → 41%), nearly all in the ROS callback thread |
| Console CPU (2026-12-03) | rclpy deserialization of a 20k-point CustomMsg: 33.4 ms; packing for GLIM, the page and the clock check: 6.6 ms. Reading the serialized frame with numpy and packing whole arrays: 0.52 ms, byte-identical on 100 frames of a real scan. Idle console with live SLAM on the rig: 41% → 7.5% of a core; LiDAR 10 Hz, clock `ptp_inferred`, SLAM 10 Hz |
| Weaker operator detections (2026-12-03) | 30-panorama scan of 2026-12-02: 11 operator detections between 0.3 and 0.5 outlined, 33 s for 240 images; masks only gained pixels |
| LichtFeld bisect (2026-12-03) | First bad commit `0350159a0`: PNG datasets 15.0 vs 26.6 held-out PSNR at 3,000 iterations; JPEG 26.5; three-line removal 26.6 at `0350159a0` and `bcc7f590a`; reported as MrNeRF/LichtFeld-Studio#4345 |
| Mid-360S import fidelity | All 5,672,997 returned points matched the bag in time, float32 xyz, reflectivity, tag and line |
| Observation tracks | Zero, intentionally: this is an initialization model |
| Browser | Desktop 1280×900 and narrow 390×844 viewport checked |
| Browser controls | Pointer/keyboard orbit, wheel zoom, cameras and reset passed |
| Offline preview | No external HTTP(S) requests or browser script errors |
| Documentation | Local links, language counterparts and source syntax checked |
| Repository skill | Skill format validator passed |

Native COLMAP was 4.3.0.dev0, commit 3c1a1b95. Browser checks used headless Google
Chrome 151.0.7922.137. Synthetic reprojection checks use independent analytic
coordinates; the native reader's zero-observation reprojection value is not an
accuracy measurement.

## Mesh depth and held-out positions, 2026-12-16

The [depth and holdout workflow](DEPTH.md) ran on the synthetic panoramic room.
Eight positions with eight 128 × 128 views each gave 48 training views and 16 test
views at positions 4 and 8. Open3D CPU 0.20 produced a surface and 64 depth maps
with binary masks. LichtFeld Studio `9157af335` used all 48 training depth maps
in metric mode with automatic generation off. At 300 iterations, one comparison
on those same 16 test photos gave 18.40 dB PSNR with depth off and 18.28 dB with
mesh depth. This short run checks data flow. It establishes no image quality gain.

A rotated camera, a plane and an occluding plate checked Z depth, first hits and
invalid regions analytically. COLMAP read six training images from a separate
eight-image fixture. The console started a mesh training run and opened its
quality report in Chrome. The controls, report and preview were checked at
1280 × 880 and 390 × 844. Real landmark measurements remain pending.

## Limits of the evidence

Short device trials and recorded playback do not establish sustained live
throughput, loop accuracy, physical sync fault detection, MAX2 exposure
synchronization or general mesh and 3DGS quality. The optional ROS odometry
recorder has separate constructed-message tests. See the [roadmap](ROADMAP.md)
for real-world landmarks, walking routes, USB import, thermals and battery checks.

## Reproduce locally

Follow the [quick start](../README.md#quick-start) to create the preview.
Install `.[mesh]` to include the CPU geometry tests, then run the checks.

    python -m unittest discover -s tests -v
    python tools/smoke.py
    python tools/check_project.py

Panorama tests and the panorama smoke step need ffmpeg and ffprobe on PATH;
without them the conversion tests are skipped and the smoke report says so.

For the optional browser check, install Chrome or Chromium and the dev extra.

    python -m pip install -e '.[dev]'
    python tools/check_viewer.py runs/quickstart/replay/preview.html

The browser checker also accepts --browser with a compatible executable path.
The tests create new temporary captures; the existing scans stay unchanged.

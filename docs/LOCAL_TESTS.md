# Local test record

**English** | [繁體中文](LOCAL_TESTS.zh-TW.md)

Each measurement applies to the listed setup. See the [user guide](USAGE.md) for current commands.

## Vertex colours on the mesh, 2026-12-18

With the mesh extra installed, 287 tests passed. `build-surface` now colours the
vertices from the photos of the dataset beside the session.

- On the rerun session below, `build-surface --optimize` with colours took 159 s
  and 4.6 GB. It used 1,088 photos and coloured 1.50 of 1.94 million vertices.
- In a sample of the vertices left grey, half are hidden behind other surface in
  every photo, 30% are only seen from behind, 18% only at under 9 degrees from
  the surface and 1% only on masked pixels.
- Seen from 68 photo positions, 1.8% of the mesh pixels touch a triangle with a
  grey vertex and 0.3% lie on an all-grey triangle.
- Rendered from the poses of four photos, the colours differ from the photos by
  18.8 to 24.1 dB PSNR. The textured mesh below gave 15.7 to 19.2 dB on the
  same four views, with finer detail.

The mesh has 48 fewer triangles than the earlier build of the same session, so
the build is not exactly repeatable. Colour accuracy was not measured apart from
these four views.

## Textured mesh, 2026-12-18

With the mesh extra and `texrecon` installed, 282 tests passed. One of them runs
`texrecon` on a synthetic plane seen by two cameras and finds the photos'
colours on it. Without `texrecon` that test is skipped.

- `texture-mesh` ran on the rerun dataset and mesh below: 1,088 photos, 422 of
  them with masked pixels, and 3.74 million triangles. `texrecon` took 198 s
  and wrote 433 texture pages. Packing them into one 15,196 by 16,384 image
  took 12 s, with the pages scaled by 0.93.
- Rendered from the poses of four photos, the textured mesh covers 98% to 100%
  of each view. Ceiling tiles and lights fall where the photos have them.
- Around frosted glass the mesh itself is broken, and the photos land on the
  fragments. Texturing does not repair geometry.

Only four views were compared with their photos, by eye. No independent
measure of texture alignment was made.

## IMU-rate poses and fewer bumps, 2026-12-18

With the mesh extra installed, 275 tests passed. The same recorded session was
used, with its stored SLAM trajectory and LiDAR recording. The complete
processing was then rerun from the recorded datagrams and video.

- The IMU step turned 1,725 SLAM poses into 36,315. The added poses differ from
  straight interpolation by 0.5 mm at the median and 2.6 mm at most, and by
  0.16° at the median and 1.19° at most. The SLAM poses are unchanged.
- With these poses and the earlier surface step, returns within a 5 s block lie
  thinner on the floor (8.1 mm to 7.1 mm) and the ceiling (10.6 mm to 9.8 mm).
  The held-out median range error went from 18.5 mm to 17.7 mm overall and from
  24.4 mm to 20.4 mm on the floor. The 90th percentile went from 148 mm to 134 mm.
- The surface step then gained the stricter rule for weak cells and the
  continuation next to walls and objects. Cells on a surface rose from 609,479
  to 758,756 of 1,093,887, dropped cells from 108,952 to 130,955. Fine samples
  fell from 640,488 to 165,707 and triangles from 5.47 million to 3.87 million.
- The area-weighted median face tilt fell from 5.0° to 2.8° on the floor, from
  9.3° to 3.4° on the ceiling and from 29.3° to 19.9° at desk height. The floor
  area tilted more than 15° fell from 26% to 17%.
- Bumps were counted on height maps with a 5 mm grid: patches more than 6 mm
  from the median height within 15 cm, in open parts of a 6 m square. They fell
  from 22.2 to 6.7 per m² on the floor and from 39.5 to 11.3 per m² on the ceiling.
- Held out as before, the median range error went from 17.7 mm to 16.6 mm
  overall and from 20.9 mm to 18.0 mm on the ceiling. Objects and walls stayed
  at 12.2 mm and 12.1 mm, with the 90th percentile at 141 mm and 145 mm. Just
  above the floor, rays within 3 cm went from 48.1% to 47.3%.

- The rerun took 498 s with the frame spacing of the first dataset. GLIM gave
  1,725 poses up to 12 mm from the first run's, and the IMU step again made
  36,315. COLMAP registered 1,088 of 1,088 views at 0.84 px, against 0.85 px.
  The coloured map has 1,716,261 voxels of 3 cm, against 1,815,416.
- `build-surface --optimize` on the new session gave 3.74 million triangles.
  Against the mesh of the first run, built before both surface changes, the
  median tilt went from 15.1° to 2.8° on the floor and from 32.2° to 2.7° on
  the ceiling, and bumps from 144 to 7 per m² and from 200 to 12 per m².
- A scene trained for 30,000 steps on all 1,088 photos scored 30.58 dB PSNR,
  0.949 SSIM and 0.212 LPIPS on those photos. The first dataset gave 30.53 dB,
  0.949 and 0.213 with the same settings. Each was trained once and other
  frames were selected, so this shows no difference.

Low relief next to a surface is flattened, which the held-out figures show. Part of
the ceiling has returns about 3 cm apart between passes with either set of
poses, and the surface keeps that step. This is one scan checked against its
own returns. Independent dimensions remain pending.

## Thinned smooth surfaces, 2026-12-18

With the mesh extra installed, 272 tests passed. One recorded LiDAR session with
provisional inputs (27.8 million returns, first pose revision) was rebuilt with
`build-surface --voxel 0.03 --optimize`, with the step switched off and on.

- 581,593 of 1,103,802 cells moved onto local quadrics and merged into 325,093
  samples. 113,836 weakly supported cells were dropped. Fine samples fell
  from 3.05 million to 0.63 million and triangles from 8.24 million to 5.06 million.
- Inside a 10 m square around the path, the area-weighted median face tilt
  fell from 15.0° to 5.6° on the floor and from 31.9° to 5.8° on the ceiling.
  27% of the floor area still tilts more than 15°. Isolated bumps remain.
- Surfaces built from alternate 5 s blocks were scored on rays from the other
  blocks. The median range error went from 19.9 mm to 18.5 mm overall, from
  23.9 mm to 25.3 mm on the floor and from 14.9 mm to 12.6 mm on objects and
  walls. The 90th percentile went from 143 mm to 148 mm.

This is one scan checked against its own returns. It shows a smoother surface
and no measured gain in accuracy. Independent dimensions remain pending.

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

<details>
<summary>Software, hardware and browser results since November 2026</summary>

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

</details>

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

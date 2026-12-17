# Development roadmap

**English** | [繁體中文](ROADMAP.zh-TW.md)

Product goal: walk indoors or outdoors with one MAX2 and one MID-360, inspect
live geometry and camera trajectory, then export images and final poses for 3DGS.
This repository is currently developed and tested locally.

## Foundation — implemented

CPU-only synthetic room, timestamped point replay, rigid-pose interpolation,
affine clock fitting, independent sensor extrinsics, consistent pose revisions,
COLMAP binary/text initialization export, local preview and automated checks.
The optional ROS recorder's message conversion is tested; its live runtime is not.
Equirectangular panoramas convert to fixed PINHOLE views with a measured ffmpeg
convention check; this is tested on synthetic panoramas, not MAX2 media.

## M1 — real sensor acquisition

- Record original MID-360 points/IMU with timestamp types and per-point offsets.
  A Mid-360S bag importer with inferred PTP status exists; one stationary bag passed.
  Recordings of the LiDAR's own datagrams are imported with the clock and the loss
  read from their headers; one phone-recorded walking scan converts, GLIM not yet
  run on it.
- Run GLIM alongside capture; preserve local odometry and final corrected history.
- Control MAX2 recording and collect preview frames, original chapters and metadata.
- Identify preview projection and original-media decoding on the intended OS.
- Record packet/frame loss, clock resets and interrupted writes explicitly.

Acceptance: a stationary run, a controlled rotation run and a 30-minute walking
run can be replayed from preserved originals. Report measured rates/latency and
all loss; make no throughput claim before this test.

## M2 — calibration and image association

- Estimate rig/LiDAR/camera transforms and retain calibration provenance.
- Extract matched timing events or gyro sequences from the actual media.
- Validate clock rate/offset across the full capture, including chapter boundaries.
- Convert 360 imagery to fixed PINHOLE views, retaining exposure groups and masks.
  Equirectangular conversion and .360 decoding exist. Operator masks are estimated
  from LiDAR returns that move with the rig; they are not yet checked on a walking capture.
- Test output orientation, near-object stitching and rolling shutter.

Acceptance: known geometry projects consistently during stationary, translating
and rotating sequences at a declared image resolution. Retain independent checks;
clock-fit residuals alone do not establish exposure synchronization.

## M3 — indoor/outdoor training dataset

- Recompute points and image poses from the final trajectory revision.
- Add frame selection using measured image sharpness and coverage.
  Frames are chosen by trajectory spacing and predicted rotation blur; measured
  image sharpness and coverage remain.
- Export camera Z by point projection or optional Poisson surface ray casting
  with validity masks. See [depth and held-out views](DEPTH.md).
- The console and `splatrig train` record the trainer version, command and
  optional capture split. Scores cover the training photos by default or only
  reserved positions when a split is requested.
- `check-alignment` measures independent landmark reprojection error. Real
  indoor and outdoor measurements and comparisons remain pending.

Acceptance: one room, corridor, exterior and mixed indoor/outdoor dataset produce
reproducible exports and actual trained models. Publish measured results only
after agreeing on what capture data can be released.

## M4 — capture experience and broader release

- Live point cloud, camera route, preview-frame poses and coverage feedback.
  A localhost console shows the live cloud, MAX2 preview and status and records
  both devices; with `--slam` it adds a live GLIM route, pose, camera axis and voxel
  map preview. Calibration and dataset processing start from the same page.
  Coverage feedback, motion warnings and revisit prompts follow the dataset's photo
  rule; they are predictions, not measured image quality. A scan library lists,
  renames, deletes (Recently Deleted) and previews datasets. Capture sources add
  other recorders' scans, such as phone bundles, with their own calibration and a
  device import; checked with a temporary adapter, not yet over USB.
- Bounded map storage, status/recovery and reproducible installation.
- AnyReplica external-scan adapter for review/training, with explicit axes/units.
- Demonstration footage from physical hardware, calibration records and a sample.

Release readiness requires the hardware demo and a fresh-machine quick start.
Synthetic previews remain useful tests and stay labeled.

## Next task

Implement and test the MID-360 raw recording adapter against a device or a real
recorded fixture. Keep SLAM in an external process and adapt its output at the
[documented data boundary](FORMAT.md).

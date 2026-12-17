# Capture data format

**English** | [繁體中文](FORMAT.zh-TW.md)

Schema version 1 connects [capture adapters and offline processing](ARCHITECTURE.md).
`process-capture` decodes MAX2 `.360` recordings and creates PINHOLE views.
For separate steps, `max2-frames` extracts panoramas and `panorama-views` converts
an assembled panorama session. Replay and export read rectified PINHOLE PNGs.

## Session files

```text
capture/
├── capture-meta.json
├── rig.json
├── clock.json
├── trajectory.jsonl
├── frames.jsonl
├── points.jsonl   (or points.bin)
└── images/
```

The tree above describes an image session. `demo` creates a complete example.
[Standalone LiDAR reconstruction](USAGE.md#build-a-lidar-mesh) uses `points.bin`,
the three JSON files and the trajectory. It needs no `frames.jsonl`, camera
entries or images. Keep captures unchanged. Replay and export require new
output directories.

`capture-meta.json`:

```json
{
  "schema_version": 1,
  "source": "gopro_max2_mid360",
  "world_up": "+Z",
  "units": "meters",
  "camera_convention": "opencv",
  "point_frame": "lidar",
  "trajectory_status": "final",
  "pose_revision": 1,
  "max_pose_gap_ns": 200000000
}
```

Sources are synthetic, gopro_max2_mid360 or external. The trajectory status is live
or final. A final trajectory must come from the actual corrected history; changing
the status label alone does not finalize SLAM.

## Coordinates and calibration

`T_A_B` maps a point from B into A. World is +Z up. Camera coordinates follow
OpenCV: +X right, +Y down, +Z forward. All translations are meters. Quaternions
are unit-length wxyz, not ROS/SciPy's usual xyzw serialization.

`rig.json` contains status (uncalibrated or calibrated), T_rig_lidar and cameras:

```json
{
  "status": "uncalibrated",
  "T_rig_lidar": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]},
  "cameras": [{
    "id": 1,
    "model": "PINHOLE",
    "width": 1536,
    "height": 1536,
    "params": [768, 768, 768, 768],
    "T_rig_camera": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
  }]
}
```

These identity transforms are placeholders, not MAX2/MID-360 calibration.
The rig frame is the frame tracked by the supplied trajectory, often the IMU.
A virtual camera's transform includes its fixed view rotation and physical offset.
The current schema assumes a fixed output orientation. Time-varying stabilization
must be removed or explicitly modeled before using it.

## Equirectangular panoramas

`splatrig panorama-views` converts a panorama source into an ordinary schema 1
capture with fixed PINHOLE views. The source keeps the usual metadata, clock,
trajectory and points, has no frames.jsonl, and declares an empty camera list and
a panorama entry in `rig.json`:

```json
{
  "status": "uncalibrated",
  "T_rig_lidar": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]},
  "cameras": [],
  "panorama": {
    "projection": "equirectangular",
    "T_rig_sphere": {"translation": [0, 0, 0], "quaternion_wxyz": [1, 0, 0, 0]}
  }
}
```

`panoramas.jsonl` lists positive id, timestamp_ns in the camera clock and
image_path. Images must be 2:1 equirectangular files that ffmpeg can decode.

Sphere frame S uses OpenCV axes: +Z is the image's center column on the horizon,
+X is 90° to its right (three-quarter width) and +Y points down. Pixel center
(u+0.5, v+0.5) of a W×H image has longitude (u+0.5)/W·360° − 180° and latitude
90° − (v+0.5)/H·180°.

```text
R_sphere_view = Ry(yaw) · Rx(pitch) · Rz(roll)
T_rig_camera  = T_rig_sphere · R_sphere_view
fx = fy = size / 2 / tan(fov / 2),  cx = cy = size / 2
```

Positive yaw turns right, positive pitch looks up, and positive roll turns the
view's +X axis toward +Y. Presets are `cube` (front, right, back, left, up, down)
and `ring8` (yaw every 45°); `--views` accepts a JSON list of name, yaw_deg,
pitch_deg and optional roll_deg. Each view becomes one camera. Frame IDs are
(panorama id − 1) × view count + view index, capture_id is the panorama id and
source_panorama_path records provenance. The rig status carries over, so an
uncalibrated T_rig_sphere still blocks final export.

A dual-lens camera sees each half of the panorama from its own lens. The optional
`panorama.lens_baseline_m` is the distance between the two lens centres in metres
(0.0342 on a GoPro MAX2). The lenses sit on the sphere's Z axis, the front one
at +Z, and the sphere origin is midway between them:

```text
T_rig_camera = T_rig_sphere · (0, 0, ±lens_baseline_m / 2) · R_sphere_view
```

The sign is + for a view that lies wholly in the front half (z > 0) and − for one
wholly in the back half. A view that crosses the seam z = 0 is seen from both
lenses and stays at the origin. `panorama-views.json` names each view's `lens`
as front, back or both. Without the field every view sits at the origin.

ffmpeg's v360 filter resamples pixels after converting input to 8-bit RGB;
ffmpeg 6.1 overflows 16-bit bilinear samples at full white. A panorama's pixel
centres sit at +0.5: column 0 spans the first 360/width degrees. v360 writes
panoramas that way but reads them as if the first and last pixel centres were the
edges of the field, which moves what a view shows by up to half a panorama pixel,
most at the back and near the poles and in opposite directions either side of the
back. SplatRig therefore states the input field as one pixel short of 360 by 180
degrees, which puts every centre where it belongs. Before each run it resamples a
panorama whose pixels encode their own ray direction and refuses to convert if
the installed ffmpeg exceeds 0.1 input pixels of maximum error or 0.05 pixels of
mean bias. `panorama-views.json` records the ffmpeg version and probe result. All
views share their panorama's timestamp. Rolling shutter, per-view exposure time,
lens masks and time-varying stabilization are not modeled. `splatrig
panorama-views` does not decode original .360/EAC media; `process-capture` cuts
its views from the recording's cube faces (see
[hardware integration](HARDWARE.md)) and `panorama-views.json` then says
`"pixels_from": "cube faces of the recording"`. Stitching parallax is
modeled only by the lens baseline above, for views inside one lens;
`not_modeled` in `panorama-views.json` lists what applies to a conversion.

## Time

All timestamps are nonnegative integer nanoseconds. Camera times and reference
times may have very different origins. `clock.json` defines:

```text
reference_ns = reference_anchor_ns
             + round((camera_ns - camera_anchor_ns) * rate)
```

Fields: camera_anchor_ns, reference_anchor_ns, rate and status (provisional or
calibrated). Subtract anchors before floating point math to retain epoch precision.
`fit-clock` estimates an affine model from at least three increasing paired
physical events and rejects excessive residuals. Its default maximum residual is
5 ms, a software acceptance setting, not measured MAX2 synchronization accuracy.
Record time span and residuals; events clustered at one end do not establish drift
over a long capture. The tool does not extract these events from GPMF yet.

Preview arrival time and a shared recording command are not exposure timestamps.
Device-specific PTS, exposure midpoint and rolling-shutter timing remain adapter
responsibilities.

## Trajectory, images and points

Each trajectory line contains timestamp_ns in the reference clock, revision,
translation and quaternion_wxyz, representing T_world_rig. Times must increase
strictly, and every revision must equal capture-meta.json's pose_revision.

Each frame line contains positive integer id and camera_id, timestamp_ns in the
camera clock and image_path relative to the capture folder. An optional capture_id
can group virtual views from one source exposure. Paths must remain inside the
capture. PNG header dimensions must match the camera calibration. The header
check is not a complete image decoder.

Each point line contains timestamp_ns in the reference clock, xyz in the LiDAR
frame and optional integer rgb in [0, 255]. Missing color defaults to gray.
An adapter must preserve each point's acquisition time rather than assigning one
packet-receipt time to an entire moving scan.

Instead of points.jsonl, a session may contain the binary `points.bin` (never both).
It starts with the 8-byte magic `SRPOINT1`, a little-endian uint32 header length,
a UTF-8 JSON header and zero padding to an 8-byte boundary. Fixed 24-byte records
follow: int64 timestamp_ns, float32 x/y/z in meters in the LiDAR frame, uint8
reflectivity, tag and line, and one reserved byte. The header lists these fields;
readers reject other layouts and truncated records. Binary points use the default
gray color.

```text
T_world_camera(t) = T_world_rig(t) · T_rig_camera
p_world(t)        = T_world_rig(t) · T_rig_lidar · p_lidar(t)
```

Translation is linearly interpolated and rotation uses shortest-path SLERP.
No extrapolation is allowed. Interpolation across a gap above max_pose_gap_ns is
rejected. Querying an exact recorded pose does not require interpolation.
Both photos and points are recomputed from the same revision after loop correction.

## LiDAR recordings

`splatrig import-livox BAG --output DIR` converts a livox_ros_driver2 rosbag2
recording (CustomMsg points and sensor_msgs/Imu) into a LiDAR recording, an input
for later session assembly rather than a complete session:

```text
recording/
├── recording.json   source, counts, gaps, clock evidence and limitations
├── points.bin       per-point time = timebase + offset_time; no-return (0, 0, 0) excluded
└── imu.jsonl        timestamp_ns, angular_velocity_rad_s, linear_acceleration
```

The IMU acceleration unit is recorded from the mean magnitude (`g` or `m/s^2`);
values are not rescaled. Excluded no-return points, frame and IMU gaps, overlapping
frames and non-increasing IMU stamps are counted, never dropped silently.

CustomMsg does not carry the device's timestamp type, and an unsynchronized driver
substitutes host packet-arrival time. The importer therefore classifies the clock
from timing structure. Synchronized stamps place packet boundaries at one fixed
point spacing and frame steps on a few discrete values; arrival stamps inherit
jitter. Status `ptp_inferred` needs a boundary concentration of at least 0.9 and
two-window frame-step concentration of at least 0.8, with no backwards offsets.
Other statuses (`host_arrival_suspected`, `indeterminate`) stop the import unless
`--allow-unsynced` writes a recording marked provisional. This is an inference
from data, not the device's own report; record the PTP setup separately.

The importer needs ROS 2 and the driver's message package at run time, so run it
with the system Python after sourcing both environments. The offline core does
not import ROS.

### From the LiDAR's own datagrams

A recorder that keeps a Mid-360 series LiDAR's UDP datagrams unchanged, with no ROS
driver in between, gives the same recording through `splatrig.datagrams`. The
caller supplies `(kind, receive_ns, payload)` in arrival order, `kind` being
`point` or `imu`; a phone app's capture bundle is read this way by its own server
tool. Nothing in this path imports ROS.

- Point datagrams are gathered into 100 ms frames as the driver publishes them:
  per-point time = the datagram's timestamp + index × (time interval ÷ points),
  coordinates in meters from the Cartesian 32-bit (mm) or 16-bit (cm) layout.
  Spherical points are refused. IMU acceleration stays in g, as the driver reports it.
- The clock is read, not inferred: each header names its time type, recorded as
  `clock.status` `device_power_on`, `ptp` or `gps`. A recording whose time type
  changes is refused. A power-on clock is a consistent acquisition clock for points
  and IMU and is not marked provisional; tying a camera to it is the camera clock's
  business and stays provisional there.
- `recording.json` gains `datagrams`: per kind, the datagrams used, those missing by
  the header counter, and those left out as malformed, failing their checksum or
  not advancing their stream's clock. A hole leaves its frame short; no point is
  invented.
- `receive_ns` should already be in the LiDAR's clock. `receive_offset()` gives the
  recorder's clock minus the LiDAR's from the datagram that waited least, a first
  guess that includes the quickest transit.

`process_capture` accepts such a recording in place of a capture folder
(`datagrams.DatagramCapture`); the GLIM input bag is then written from the same
frames, which still needs ROS 2.

Checked on one phone-recorded walking scan of a Mid-360S (24 s, no datagram lost):
245 frames, 3.9 million returns, IMU at 200.0 Hz. Placed with the phone's own
odometry poses, the points form the sharpest map at the recorded timestamps, and a
50 ms shift either way spreads it over a third more voxels. That timing comparison used the phone trajectory alone.

## Outputs and limits

`replay` writes `points.ply`, `image-poses.jsonl`, `report.json` and
`preview.html`. Its `source_image_path` is relative to the session. `export`
copies images and writes COLMAP text and binary models under `sparse/0/`.
The pose log adds `image_path` relative to the dataset and keeps the source
path. This log stores camera-to-world poses. COLMAP stores world-to-camera
poses. The world-up axis stays unchanged.

The initial LiDAR seed has empty observation tracks and empty image POINTS2D
arrays. Bundle adjustment needs feature correspondences. The report records
the seed type and the provisional and synthetic flags.
See the [COLMAP format](https://colmap.github.io/format.html).

Replay loads trajectory and image records into memory and stops if it exceeds
the occupied-voxel budget. The preview embeds up to 20,000 sampled points.
During `process-capture`, a budget exception triggers a retry at 0.05 m.
Check `steps.voxel_fallback` in `process.json` if the map spacing changed.

By default, `process-capture` samples panorama colours and creates rig and
operator masks. `--no-colors` keeps grey LiDAR points and `--no-masks` skips
mask generation. `masks/<image>` is an 8-bit grayscale image at photo resolution,
with 0 for ignored pixels and 255 for usable pixels. See
[dataset quality steps](HARDWARE.md#dataset-quality-steps).

With successful COLMAP refinement, `sparse/0/` contains the registered views
and a combined COLMAP and LiDAR point set. `image-poses.jsonl` also omits
unregistered views and records `pose_source: colmap_rig_sfm_aligned_to_lidar`.
The solution stays in the LiDAR world frame. Use `--no-refine` during processing
to keep the LiDAR poses. `refine-poses` can refine a separate copy later.

`--depth` projects the voxel map as discs in a z-buffer. `--mesh-depth` casts
camera rays at a reconstructed surface. Both store `depths/<image>` as 16-bit
PNG at photo resolution, with camera Z in millimetres and 0 for invalid depth.
Mesh depth also writes `surface.ply` and binary `depth-confidence/` images.
See the [depth guide](DEPTH.md) for validity tests and conversion to metres.

## Output reports

| Job | File | What to inspect |
| --- | --- | --- |
| `process-capture` | `process.json` | Provisional status and reasons, `pose_source`, `steps` and `seconds_by_stage` |
| `build-surface` | `surface-report.json` | Pose revision, visibility, triangles, patches and optional `optimization` statistics |
| Mesh depth | `depth-report.json` | Geometry, thresholds and valid fraction for each image |
| `check-alignment` | `alignment.json` and `residuals.csv` | Per-camera and per-landmark error in pixels |
| `train` | `train.json` | Trainer settings, dataset, capture split and depth conversion |
| Scoring | `evaluation/evaluation.json` and `evaluation/photos.csv` | Scores and photo coverage alongside `evaluation/index.html` |

The [user guide](USAGE.md#find-your-results) shows how these directories fit together.

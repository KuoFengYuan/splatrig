# Development roadmap

**English** | [繁體中文](ROADMAP.zh-TW.md) · [Home](../README.md) · [Architecture](ARCHITECTURE.md)

SplatRig supports a handheld Mid-360S and MAX2 workflow from recording to a
mesh or a trained 3DGS scene. Use the [user guide](USAGE.md) for current
commands and the [test record](LOCAL_TESTS.md) for the scope of each trial.

## Available today

| Area | Implemented | Current limit |
| --- | --- | --- |
| Acquisition | Local console, device checks, recording, MAX2 preview, live GLIM route, map and coverage hints | Live motion and coverage are predictions. The preview has its own timing. |
| Import | Livox bags, timed binary returns, datagram conversion and a capture source interface | Available media, clock evidence and calibration depend on the recorder. |
| Processing | Offline GLIM, guided gyro calibration, MAX2 decoding, motion and exposure based selection, PINHOLE views and masks | The processed dataset retains provisional timing and mount status. |
| Geometry | Pose-aware replay, COLMAP export and optional refinement, LiDAR-only mesh, visibility filtering and fixed-pose mesh fitting | Fitting can leave openings. IMU interpolation runs in `process-capture`. Other sessions use the Python API. |
| Training | External LichtFeld Studio, optional projected or mesh depth, position holdouts, scoring and a local report | Depth is off by default. A shared map can include data from held-out positions. |

## Next validation work

### Capture reliability

- Replay stationary, controlled rotation and 30-minute walking sequences from
  preserved originals. Report packet and frame loss, timestamp resets, PTP
  evidence, latency, drift, storage and recovery after interruption.
- Compare live odometry with offline poses and check loop corrections across
  revisits. Exercise USB import on target devices and check camera media
  matching across chapter boundaries.
- Verify network setup, cold start, bounded map storage, temperature and
  portable power on a fresh installation. See [hardware checks](HARDWARE.md).

### Independent geometry and image checks

- Measure the rig extrinsics and exposure timing independently. Check
  preview projection, near-field seams, rolling shutter and mask coverage
  at a stated resolution during stationary, translating and rotating runs.
- Use [landmarks](DEPTH.md#measure-projection-error) outside the calibration
  set. Report residuals by camera. Compare meshes before and after fitting
  against measured planes, edges and openings. Check both missing surfaces
  and geometry added in empty space.
- Compare selected frames with measured image sharpness and actual coverage.
  Check whether additional IMU samples improve alignment with the same
  trajectory anchors. Rebuild map and photo poses together for each revision.

### Reproducible 3DGS comparisons

Run a room, corridor, exterior and mixed indoor/outdoor route. Keep the capture
split, training budget, poses and scoring views fixed when comparing [depth
options](DEPTH.md). Report skipped images, PSNR, SSIM, LPIPS and visible
artifacts. A successful export or an improvement on a single scan cannot
establish a general image quality gain.

### Distribution and interoperability

Verify the quick start on a clean machine, document a repeatable hardware demo
and obtain permission before releasing any sample capture or calibration
record. A possible AnyReplica exchange adapter would need explicit units and
axis conventions at the [data boundary](FORMAT.md).

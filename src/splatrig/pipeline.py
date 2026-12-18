# SPDX-License-Identifier: MIT
"""Assemble a panorama session from a LiDAR recording, a SLAM trajectory and MAX2 frames.

Version 1 uses provisional inputs that stay visibly marked: a hand-measured
camera mount (rig status "uncalibrated") and a camera clock anchored to the host
time at which the camera acknowledged the record command (clock "provisional").
Final export therefore refuses this session unless --allow-provisional is given.
"""

from __future__ import annotations

import math
import os
from pathlib import Path
import shutil
import time

from .clock import Clock
from .export import new_output
from .geometry import Pose, multiply
from .glim import MID360_T_LIDAR_IMU
from .pointlog import PointLogWriter, iter_points, read_header
from .session import local_file, read_json, read_jsonl, write_json, write_jsonl

# OpenCV sphere frame S looking along LiDAR +X with image-up along LiDAR +Z:
# S +Z -> LiDAR +X, S +X -> LiDAR -Y, S +Y -> LiDAR -Z.
SPHERE_FORWARD = (0.5, -0.5, 0.5, -0.5)


def axis_angle(axis: int, degrees: float):
    half = math.radians(degrees) / 2
    q = [math.cos(half), 0.0, 0.0, 0.0]
    q[axis] = math.sin(half)
    return tuple(q)


def lidar_sphere(offset, yaw_deg=0.0, pitch_deg=0.0, roll_deg=0.0) -> Pose:
    """T_lidar_sphere for a camera whose front is turned from LiDAR +X.

    Positive yaw turns the front toward LiDAR +Y, positive pitch tilts it up and
    positive roll turns it about its own forward axis (right-handed about +X).
    """
    q = multiply(axis_angle(3, yaw_deg), multiply(axis_angle(2, -pitch_deg),
                                                  multiply(axis_angle(1, roll_deg),
                                                           SPHERE_FORWARD)))
    return Pose(offset, q)


def build_session(destination: Path, *, recording: Path, trajectory: Path, panoramas: Path,
                  camera_start_ns: int, camera_offset=(0.0, 0.0, 0.0), camera_ypr=(0.0, 0.0, 0.0),
                  camera_rotation_wxyz=None, clock_method="record-command acknowledgement",
                  t_lidar_imu=MID360_T_LIDAR_IMU, max_pose_gap_ns=200_000_000,
                  min_range_m=0.0, lens_baseline_m=None) -> dict:
    """Session from a recording, trajectory and panoramas; points closer than
    min_range_m to the LiDAR (the operator, the mount) are left out and counted.
    lens_baseline_m is the distance between the camera's two lens centres, when
    the recording states it; the camera offset then names the point midway."""
    source = read_json(trajectory / "trajectory-source.json")
    poses = list(read_jsonl(trajectory / "trajectory.jsonl"))
    first, last = poses[0]["timestamp_ns"], poses[-1]["timestamp_ns"]
    revision = source["revision"]
    T_lidar_imu = Pose(t_lidar_imu[:3], (t_lidar_imu[6], *t_lidar_imu[3:6]))
    T_rig_lidar = T_lidar_imu.inverse()  # the rig frame is the IMU tracked by SLAM
    T_lidar_sphere = (Pose(camera_offset, camera_rotation_wxyz) if camera_rotation_wxyz
                      else lidar_sphere(camera_offset, *camera_ypr))
    T_rig_sphere = T_rig_lidar.compose(T_lidar_sphere)
    clock = Clock(0, camera_start_ns, 1.0, "provisional")
    lidar_report = read_json(recording / "recording.json")
    for source_dir in (trajectory, panoramas):
        resolved = destination.resolve()
        if resolved == source_dir.resolve() or resolved.is_relative_to(source_dir.resolve()):
            raise ValueError("Output must be outside every input directory")
    with new_output(destination, recording) as root:
        before = after = kept = near = 0
        near_squared = min_range_m ** 2
        header, _, _ = read_header(recording / "points.bin")
        with PointLogWriter(root / "points.bin", {**{k: v for k, v in header.items()
                                                     if k not in {"record_bytes", "fields"}},
                                                  "trimmed_to_trajectory": [first, last],
                                                  "min_range_m": min_range_m}) as out:
            for point in iter_points(recording / "points.bin"):
                if point[0] < first:
                    before += 1
                elif point[0] > last:
                    after += 1
                elif point[1] * point[1] + point[2] * point[2] + point[3] * point[3] < near_squared:
                    near += 1
                else:
                    out.write(*point)
                    kept += 1
        (root / "images").mkdir()
        frames, outside = [], []
        for item in read_jsonl(panoramas / "panoramas.jsonl"):
            reference = clock.map(item["timestamp_ns"])
            if not first <= reference <= last:
                outside.append(item["id"])
                continue
            image = local_file(panoramas, item["image_path"])
            name = f"images/{image.name}"
            shutil.copyfile(image, root / name)
            frames.append({**item, "image_path": name})
        if not frames:
            raise ValueError("No panorama falls inside the trajectory; check the camera clock")
        write_jsonl(root / "panoramas.jsonl", frames)
        write_jsonl(root / "trajectory.jsonl", poses)
        write_json(root / "clock.json", clock.to_dict())
        write_json(root / "capture-meta.json", {
            "schema_version": 1, "source": "gopro_max2_mid360", "world_up": "+Z",
            "units": "meters", "camera_convention": "opencv", "point_frame": "lidar",
            "trajectory_status": source["trajectory_status"], "pose_revision": revision,
            "max_pose_gap_ns": max_pose_gap_ns,
            "note": "Version-1 assembly: hand-measured camera mount and command-time clock."})
        write_json(root / "rig.json", {
            "status": "uncalibrated", "T_rig_lidar": T_rig_lidar.to_dict(), "cameras": [],
            "panorama": {"projection": "equirectangular", "T_rig_sphere": T_rig_sphere.to_dict(),
                         **({"lens_baseline_m": lens_baseline_m} if lens_baseline_m else {})}})
        report = {"rig_frame": source.get("tracked_frame", "imu"),
                  "T_lidar_imu": list(t_lidar_imu), "camera_offset_m": list(camera_offset),
                  "camera_rotation": ("gyro calibration" if camera_rotation_wxyz
                                      else {"hand_entered_ypr_deg": list(camera_ypr)}),
                  "T_lidar_sphere": T_lidar_sphere.to_dict(),
                  "lens_baseline_m": lens_baseline_m or None, "rig_status": "uncalibrated",
                  "clock_status": "provisional", "clock_method": clock_method,
                  "camera_start_ns": camera_start_ns,
                  "trajectory_ns": [first, last], "lidar_clock": lidar_report["clock"]["status"],
                  "points_kept": kept, "points_before_trajectory": before,
                  "min_range_m": min_range_m, "points_near_sensor": near,
                  "points_after_trajectory": after, "panoramas_kept": len(frames),
                  "panoramas_outside_trajectory": outside}
        write_json(root / "assembly.json", report)
    return report


def run_glim(bag: Path, config: Path, dump: Path, log: Path, domain_id: int):
    """Run GLIM offline on an otherwise unused ROS domain so live topics stay out."""
    import os
    import subprocess
    env = {**os.environ, "ROS_DOMAIN_ID": str(domain_id)}
    command = ["ros2", "run", "glim_ros", "glim_rosbag", str(bag), "--ros-args",
               "-p", f"config_path:={config}", "-p", f"dump_path:={dump}",
               "-p", "auto_quit:=true"]
    with log.open("xb") as stream:
        try:
            code = subprocess.run(command, env=env, stdout=stream, stderr=subprocess.STDOUT,
                                  timeout=7200).returncode
        except FileNotFoundError as error:
            raise ValueError("ros2 is unavailable; source ROS 2 and install GLIM") from error
    if code or not (dump / "traj_imu.txt").is_file():
        raise ValueError(f"GLIM failed (exit {code}); see {log.name}")


STANDARD_GRAVITY = 9.80665


class BagCapture:
    """A capture folder from `splatrig live`: a Livox bag and capture-log.json.

    Anything with these attributes and methods can be processed in its place;
    datagrams.DatagramCapture is the one for a recording of the LiDAR's own
    datagrams. camera_start_ns is the first guess of when the camera began, in
    the clock of the LiDAR timestamps.
    """

    start_method = "record-command acknowledgement"

    def __init__(self, folder: Path):
        self.folder = Path(folder).resolve()
        gopro = read_json(self.folder / "capture-log.json").get("gopro", {})
        self.camera_start_ns = gopro.get("start_ack_ns")
        self.media = [name for name in gopro.get("new_media", []) if name.endswith(".360")]

    def messages(self, points: bool = True):
        from .livox import IMU_TYPE, LIDAR_TYPE, read_bag
        topics = {"/livox/lidar": LIDAR_TYPE, "/livox/imu": IMU_TYPE}
        if not points:
            del topics["/livox/lidar"]
        return read_bag(self.folder / "lidar", topics)

    def import_lidar(self, destination: Path) -> dict:
        from .livox import import_livox
        return import_livox(self.folder / "lidar", destination)


def capture_source(capture):
    return capture if hasattr(capture, "import_lidar") else BagCapture(capture)


def read_imus(capture, video: Path) -> tuple[dict, dict]:
    """MAX2 GPMF GYRO/ACCL and the Mid-360 IMU (gyro rad/s, accelerometer m/s^2)."""
    from .gpmf import read_imu
    from .max2 import probe
    metadata = probe(video)["metadata"]
    if not metadata:
        raise ValueError(f"{video.name}: no GPMF metadata track")
    camera = read_imu(video, metadata[0])
    lidar = {"times_ns": [], "gyro": [], "accel": []}
    for _, _, message in capture_source(capture).messages(points=False):
        lidar["times_ns"].append(message.header.stamp.sec * 1_000_000_000 +
                                 message.header.stamp.nanosec)
        g, a = message.angular_velocity, message.linear_acceleration
        lidar["gyro"].append((g.x, g.y, g.z))
        # The Mid-360(S) driver reports linear acceleration in g.
        lidar["accel"].append((a.x * STANDARD_GRAVITY, a.y * STANDARD_GRAVITY,
                               a.z * STANDARD_GRAVITY))
    return camera, lidar


def gyro_clock(capture, video: Path, guess_ns: int, rotation=None, imus=None) -> dict:
    """Per-capture camera clock (and optionally rotation) from both gyroscopes."""
    from .gyrocal import calibrate
    camera, lidar = imus or read_imus(capture, video)
    return calibrate(camera["GYRO"]["times_ns"], camera["GYRO"]["samples"], lidar["times_ns"],
                     lidar["gyro"], guess_ns, rotation)


def camera_start(source, fit, video: Path, min_correlation: float, required: bool):
    """(camera start ns, how it was found, report) from a gyro fit or the recorder's guess.

    fit is what gyro_clock returned, or the ValueError it raised. Without a usable fit
    the recorder's guess is used, unless the fit is required: a video known only by its
    file name may be another recording, and only the gyro shows that it is this one.
    """
    if isinstance(fit, ValueError):
        report, problem = {"unused": str(fit)}, f"cannot be timed against this scan ({fit})"
    else:
        report = {k: fit[k] for k in ("offset_ns", "magnitude_correlation")}
        if fit["magnitude_correlation"] >= min_correlation:
            return fit["offset_ns"], "gyro |w| correlation", report
        report["unused"] = "correlation too low (too little rotation?)"
        problem = (f"does not follow this scan's motion (gyro correlation "
                   f"{fit['magnitude_correlation']:.2f}, needs {min_correlation:.2f})")
    if required:
        raise ValueError(f"The MAX2 video {Path(video).name} {problem}. It may be another "
                         "recording with the same name, after the camera's card was formatted "
                         "or swapped, or the rig hardly turned during the scan.")
    return source.camera_start_ns, source.start_method, report


def camera_offset_from_imus(camera: dict, lidar: dict, result: dict,
                            t_lidar_imu=MID360_T_LIDAR_IMU, max_half_difference_m=0.02,
                            max_residual_ratio=0.5, min_strength=0.1) -> dict:
    """MAX2 position in the LiDAR frame from both accelerometers (see solve_lever_arm).

    The MAX2's IMU stands in for its lens center; their separation inside the
    camera is unknown (about 1-3 cm). Returns the lever-arm diagnostics with
    camera_offset_m, or with a reason when the fit is not trusted.
    """
    from .gyrocal import solve_lever_arm
    if "ACCL" not in camera:
        return {"camera_offset_m": None, "reason": "no MAX2 accelerometer stream"}
    if camera["ACCL"].get("orin") != camera["GYRO"].get("orin"):
        return {"camera_offset_m": None, "reason": "MAX2 gyro and accelerometer axes differ"}
    try:
        lever = solve_lever_arm(camera["ACCL"]["times_ns"], camera["ACCL"]["samples"],
                                lidar["times_ns"], lidar["gyro"], lidar["accel"],
                                result["offset_ns"], result["R_lidar_gpmf"])
    except ValueError as error:
        return {"camera_offset_m": None, "reason": str(error)}
    # The IMU axes are the LiDAR axes (identity rotation in T_lidar_imu).
    offset = [round(a + b, 4) for a, b in zip(t_lidar_imu[:3], lever["r_m"])]
    problems = []
    if lever["half_difference_m"] > max_half_difference_m:
        problems.append(f"the two halves of the capture disagree by "
                        f"{lever['half_difference_m'] * 100:.1f} cm")
    if lever["residual_rms_m_s2"] > max_residual_ratio * lever["signal_rms_m_s2"]:
        problems.append("the accelerometers do not fit a rigid mount")
    if lever["weakest_direction_ratio"] < min_strength:
        problems.append("one direction was barely excited; rotate about all three axes")
    return {**lever, "camera_offset_m": None if problems else offset,
            "estimate_m": offset, "reason": "; ".join(problems) or None,
            "note": "MAX2 IMU position used for the lens center; their separation inside "
                    "the camera (about 1-3 cm) is not modeled"}


def imu_poses(trajectory: Path, recording: Path) -> dict:
    """IMU-rate poses between the SLAM anchors, or why the anchors stay as they are."""
    try:
        from .deskew import imu_rate_poses
    except ImportError:
        return {"used": False, "reason": "numpy and scipy are not installed"}
    try:
        return imu_rate_poses(trajectory, recording)
    except (OSError, KeyError, TypeError, ValueError) as error:
        return {"used": False, "reason": str(error) or type(error).__name__}


def process_capture(capture, output: Path, *, camera_offset=None,
                    camera_ypr=None, calibration: Path | None = None,
                    video: Path | None = None, gopro_host: str | None = None, every=None,
                    spacing_m=0.15, spacing_deg=10.0, window_s=0.5, max_turn_dps=60.0,
                    max_blur_px=0.75, width=7680,
                    view_size=1600, layout="lens", min_range_m=0.6, masks=True,
                    max_mask_fraction=0.25, colors=True, refine=True, depth=False, voxel_m=0.03,
                    mesh_depth=False, poisson_depth=0,
                    max_voxels=2_000_000,
                    rig_radius_m=0.08, person_python=None,
                    glim_domain=73, min_clock_correlation=0.9, require_clock_fit=None,
                    imu_rate=True, progress=None) -> dict:
    """Capture folder from `splatrig live`, or another capture source (see BagCapture)
    -> provisional COLMAP dataset.

    Frames are chosen along the trajectory (every=None: one is due after spacing_m
    or spacing_deg, and the least smeared of the next window_s is kept) or every Nth
    frame; points within min_range_m of the LiDAR are dropped; masks/ marks the rig (from the
    calibrated offset) and people (with person_python or $SPLATRIG_TORCH_PYTHON);
    depths/ holds LiDAR depth maps for depth-supervised training (depth=True);
    refine=True replaces the LiDAR poses with COLMAP rig SfM poses put into the
    LiDAR frame, when COLMAP is installed and registers the views (see refine.py).
    The camera clock comes from both gyroscopes when their correlation reaches
    min_clock_correlation, else from the recorder's start time; with
    require_clock_fit (default: the source's clock_fit_required) the capture is
    refused instead, since the video may not be this capture's.
    imu_rate=True adds poses at the LiDAR's IMU samples between the SLAM poses, so
    points and photos follow the hand's motion inside each 0.1 s; without numpy and
    scipy, or when the IMU does not fit, the SLAM poses are interpolated as before
    and the reason is recorded.
    progress, if given, is called with the name of each step as it starts.
    """
    from .colorize import colorize, session_panoramas
    from .depthmaps import write_depth_maps, write_mesh_depth
    from .refine import refine_poses
    from .export import export_colmap
    from .geometry import Trajectory
    from .glim import import_trajectory, write_glim_bag, write_glim_config
    from .gopro import GoPro
    from .keyframes import select_keyframes
    from .max2 import exposure_times_s, extract, frame_times_ns, probe
    from .panorama import PRESET_FOV, View, panorama_views, pinhole_params, seam_margin_deg
    from .personmask import TORCH_PYTHON, run as run_person_masks
    from .selfmask import any_rule, estimate, in_bins, rig_rule, write_masks
    from .session import VoxelBudget, prepare

    if depth and mesh_depth:
        raise ValueError("Choose either --depth or --mesh-depth")
    if poisson_depth and not mesh_depth:
        raise ValueError("--poisson-depth needs --mesh-depth")
    timing, clock_started = {}, [None, time.monotonic()]

    def step(name):
        now = time.monotonic()
        if clock_started[0] is not None:
            timing[clock_started[0]] = round(now - clock_started[1], 1)
        clock_started[:] = [name, now]
        if progress:
            progress(name)

    source = capture_source(capture)
    capture, output = source.folder, output.resolve()
    if output.exists():
        raise ValueError(f"Output already exists: {output}")
    if output.is_relative_to(capture):
        raise ValueError("Output must be outside the capture")
    if (camera_ypr is None) == (calibration is None):
        raise ValueError("Give exactly one of a hand-entered camera rotation or a calibration")
    rotation = read_json(calibration) if calibration else None
    if camera_offset is None:
        camera_offset = (rotation or {}).get("camera_offset_m")
        if camera_offset is None:
            raise ValueError("No camera offset: give --camera-offset, or a calibration whose "
                             "accelerometer fit estimated it")
        offset_source = "estimated from both accelerometers during calibration"
    else:
        offset_source = "entered by hand"
    camera_offset = tuple(camera_offset)
    work = output.with_name(f".{output.name}-work")
    if work.exists():
        raise ValueError(f"Working directory already exists: {work}")
    work.mkdir(parents=True)
    steps = {}
    try:
        step("lidar")
        steps["lidar"] = source.import_lidar(work / "lidar")
        step("slam")
        steps["glim_bag"] = write_glim_bag(source.messages(), work / "glim-input", capture)
        write_glim_config(work / "glim-config")
        run_glim(work / "glim-input/bag", work / "glim-config", work / "glim-dump",
                 work / "glim.log", glim_domain)
        steps["trajectory"] = import_trajectory(work / "glim-dump/traj_imu.txt",
                                                work / "trajectory", revision=1,
                                                status="final", frame="imu")
        if imu_rate:
            steps["imu_poses"] = imu_poses(work / "trajectory", work / "lidar")
        trajectory = Trajectory(read_jsonl(work / "trajectory/trajectory.jsonl"))
        step("video")
        if video is None:
            media = source.media
            if len(media) != 1:
                raise ValueError(f"Expected one new MAX2 .360 file, found {media}; "
                                 "pass --video for other cases")
            if not gopro_host:
                raise ValueError("No GoPro connected to download the recording; pass --video")
            (work / "media").mkdir()
            video = work / "media" / Path(media[0]).name
            GoPro(gopro_host, timeout=60).download(media[0], video)
        if source.camera_start_ns is None:
            raise ValueError("The capture has no MAX2 start time for the provisional clock")
        try:
            fit = gyro_clock(source, video, source.camera_start_ns,
                             rotation["R_lidar_gpmf"] if rotation else None)
        except ValueError as error:
            fit = error
        required = getattr(source, "clock_fit_required", False) \
            if require_clock_fit is None else require_clock_fit
        camera_start_ns, method, steps["gyro_clock"] = camera_start(
            source, fit, video, min_clock_correlation, required)
        step("frames")
        frames = times = None
        if every is None:
            track = probe(video)["video"][0]
            times = frame_times_ns(video, track["index"], track["time_base"])
            # Smear is judged in pixels of a dataset view, from each frame's exposure.
            chosen = select_keyframes(times, camera_start_ns, trajectory, spacing_m=spacing_m,
                                      spacing_deg=spacing_deg, window_s=window_s,
                                      max_turn_dps=max_turn_dps,
                                      exposure_s=exposure_times_s(video, len(times)),
                                      focal_px=pinhole_params(
                                          view_size, PRESET_FOV.get(layout, 90.0))[0],
                                      max_blur_px=max_blur_px)
            steps["keyframes"] = chosen["report"]
            if not chosen["frames"]:
                raise ValueError("No video frame is inside the trajectory and turning slowly "
                                 "enough; check the camera clock or pass --every")
            frames = chosen["frames"]
        steps["panoramas"] = extract(video, work / "panoramas", every=every or 1, frames=frames,
                                     width=width, times=times)
        step("assembly")
        steps["assembly"] = build_session(
            work / "session-panorama", recording=work / "lidar", trajectory=work / "trajectory",
            panoramas=work / "panoramas", camera_start_ns=camera_start_ns,
            camera_offset=camera_offset, camera_ypr=camera_ypr or (0.0, 0.0, 0.0),
            camera_rotation_wxyz=rotation["q_lidar_sphere_wxyz"] if rotation else None,
            clock_method=method, min_range_m=min_range_m,
            lens_baseline_m=steps["panoramas"].get("lens_baseline_m"))
        step("views")
        steps["views"] = panorama_views(work / "session-panorama", work / "session",
                                        layout=layout, size=view_size, video=video)
        for view in steps["views"]["views"]:  # MAX2 lens seam: negative means crossed
            view["seam_margin_deg"] = round(seam_margin_deg(
                View(view["name"], view["yaw_deg"], view["pitch_deg"], view["roll_deg"]),
                steps["views"]["fov_deg"]), 1)
        rig = read_json(work / "session-panorama/rig.json")
        T_rig_sphere = Pose.from_dict(rig["panorama"]["T_rig_sphere"])
        bins = None
        if masks:
            step("masks")
            found = estimate(work / "lidar/points.bin", trajectory,
                             Pose.from_dict(steps["assembly"]["T_lidar_sphere"]))
            steps["self_mask"] = {k: v for k, v in found.items() if k != "bins"}
            plausible = found["sphere_fraction"] <= max_mask_fraction
            if found["bins"] and plausible:
                bins = found["bins"]
            else:
                steps["self_mask"]["masks"] = 0
                steps["self_mask"]["reason"] = (
                    f"rig travelled {found['motion_extent_m']} m while moving, under "
                    f"{found['min_extent_m']} m" if not found["estimated"] else
                    f"mask would cover {found['sphere_fraction']:.0%} of the sphere, more than "
                    f"{max_mask_fraction:.0%}; nearby scene was probably taken for the rig"
                    if not plausible else "no LiDAR direction returned mostly near points")
        step("colors")
        try:
            data = prepare(work / "session", allow_provisional=True, voxel_size=voxel_m,
                           max_voxels=max_voxels)
        except VoxelBudget:
            data = prepare(work / "session", allow_provisional=True, voxel_size=0.05,
                           max_voxels=max_voxels)
            steps["voxel_fallback"] = (f"{max_voxels} voxels reached at {voxel_m} m; "
                                       "the map uses 0.05 m voxels")
        if colors:
            shots = session_panoramas(work / "session-panorama", trajectory,
                                      Clock.from_dict(read_json(work / "session-panorama/clock.json")),
                                      T_rig_sphere,
                                      read_jsonl(work / "session-panorama/panoramas.jsonl"))
            data.points, steps["colors"] = colorize(data.points, data.point_times, shots,
                                                    masked=bins)
            data.report["point_colors"] = "from panoramas nearest in time to each closest return"
        step("export")
        export_colmap(data, work / "dataset")
        steps["dataset"] = data.report
        if masks:
            records = list(read_jsonl(work / "dataset/image-poses.jsonl"))
            people = bool(person_python or os.environ.get(TORCH_PYTHON))
            rig_mask = rig_rule(Pose.from_dict(steps["assembly"]["T_lidar_sphere"]),
                                radius_m=rig_radius_m)

            def static_masks(with_lidar):
                # The LiDAR operator estimate also takes in nearby scene, so it is used
                # only when person masks are not available.
                rule = any_rule(rig_mask, in_bins(bins) if bins and with_lidar else None)
                shutil.rmtree(work / "dataset/masks", ignore_errors=True)
                return {"rig": {"model": "cylinder under the LiDAR", "radius_m": rig_radius_m},
                        "operator_from_lidar": bool(bins and with_lidar),
                        **write_masks(work / "dataset", records, data.cameras, T_rig_sphere,
                                      rule)}
            steps["masks"] = static_masks(not people)
            if people:
                step("people")
            turned = [index for index, view in enumerate(steps["views"]["views"], 1)
                      if abs(view["pitch_deg"]) >= 60]
            try:
                sphere = {"root": str(work / "session-panorama"), "cameras": {
                    str(number): {"q_sphere_camera": list(T_rig_sphere.inverse().compose(
                        camera.T_rig_camera).quaternion_wxyz), "params": list(camera.params)}
                    for number, camera in data.cameras.items()}}
                steps["masks"]["people"] = run_person_masks(work / "dataset", person_python,
                                                            turned, sphere=sphere)
            except ValueError as error:
                steps["masks"] = static_masks(True)
                steps["masks"]["people"] = {"masks": 0, "failed": str(error)}
        refined = False
        if refine:
            step("refine")
            steps["refine"] = refine_poses(work / "dataset", work / "colmap")
            refined = steps["refine"]["refined"]
            for name in ("database.db", "images", "masks"):  # keep the log and models
                path = work / "colmap" / name
                if path.is_dir():
                    shutil.rmtree(path)
                elif path.exists():
                    path.unlink()
        if mesh_depth:
            step("depth")
            timed = work / "session" if (work / "session/points.bin").is_file() else None
            steps["depth"] = write_mesh_depth(work / "dataset", work / "dataset",
                                              poisson_depth=poisson_depth, session=timed)
        elif depth:
            step("depth")
            steps["depth"] = write_depth_maps(work / "dataset")
        poses = ("camera poses refined by COLMAP from the images; scale and gravity from "
                 "the LiDAR trajectory" if refined else
                 f"camera translation {offset_source}, not verified against the images "
                 "(rig uncalibrated)")
        summary = {"capture": str(capture), "provisional": True,
                   "dataset": str(output / "dataset"),
                   "camera_offset_m": list(camera_offset), "camera_offset_source": offset_source,
                   "pose_source": "colmap_rig_sfm_aligned_to_lidar" if refined else "lidar_slam",
                   "reasons": [poses,
                               f"camera clock from {method}; exposure timing not verified"],
                   "steps": steps}
        step(None)  # closes the last stage's timer
        summary["seconds_by_stage"] = timing
        write_json(work / "process.json", summary)
    except BaseException:
        work.rename(output.with_name(f".{output.name}-failed"))
        raise
    work.rename(output)
    return summary


def calibrate_capture(capture: Path, output: Path, *, video: Path | None = None,
                      gopro_host: str | None = None, min_correlation=0.95,
                      max_residual_ratio=0.1, progress=None) -> dict:
    """Write calibration.json: rotation, camera offset (from the accelerometers when
    the fit is trusted), this capture's clock offset and diagnostics."""
    from .export import new_output
    from .gopro import GoPro
    capture = capture.resolve()
    log = read_json(capture / "capture-log.json")
    gopro = log.get("gopro", {})
    if "start_ack_ns" not in gopro:
        raise ValueError("capture-log.json has no MAX2 recording")
    with new_output(output, capture) as root:
        if progress:
            progress("video")
        if video is None:
            media = [name for name in gopro.get("new_media", []) if name.endswith(".360")]
            if len(media) != 1 or not gopro_host:
                raise ValueError("Pass --video, or connect the MAX2 with exactly one new .360 file")
            video = root / Path(media[0]).name
            GoPro(gopro_host, timeout=60).download(media[0], video)
        if progress:
            progress("fit")
        imus = read_imus(capture, video)
        result = gyro_clock(capture, video, gopro["start_ack_ns"], imus=imus)
        fit = result["fit"]
        ratio = fit["residual_rms_rad_s"] / fit["signal_rms_rad_s"]
        if result["magnitude_correlation"] < min_correlation or ratio > max_residual_ratio:
            raise ValueError(f"Gyro fit too weak (|w| correlation "
                             f"{result['magnitude_correlation']:.3f}, residual ratio {ratio:.3f}); "
                             "rotate the rig about all three axes")
        lever = camera_offset_from_imus(*imus, result)
        if video.parent == root:
            video.unlink()
        report = {"format": "splatrig-gyro-calibration", "version": 1,
                  "capture": str(capture), "video": video.name, **result,
                  "offset_vs_command_ack_ms": (result["offset_ns"] - gopro["start_ack_ns"]) / 1e6,
                  "residual_ratio": ratio,
                  "weak_axis": fit["singular_value_ratios"][2] < 0.05,
                  "camera_offset_m": lever["camera_offset_m"], "lever_arm": lever,
                  "scope": "rotation and camera offset valid while the mount is unchanged; "
                           "the clock offset applies to this capture only",
                  "not_determined": ["MAX2 IMU-to-lens separation inside the camera",
                                     "exposure/rolling-shutter timing"]}
        write_json(root / "calibration.json", report)
    return report

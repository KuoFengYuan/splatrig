# SPDX-License-Identifier: MIT
"""Small command-line entry point shared by local use and continuous checks."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
import sys

from . import __version__
from .clock import fit_clock
from .demo import create_demo, create_panorama_demo
from .export import export_colmap, replay
from .glim import import_trajectory, to_glim_bag, write_glim_config
from .livox import import_livox
from .max2 import extract as extract_max2
from .rosview import run as view_pointcloud
from .panorama import INTERPOLATIONS, PRESETS, panorama_views
from .paths import default_output_root
from .ros import record_poses
from .session import prepare, write_json


def parser():
    root = argparse.ArgumentParser(
        prog="splatrig", description="Pose-aware capture datasets for Gaussian splatting.")
    root.add_argument("--version", action="version", version=__version__)
    commands = root.add_subparsers(dest="command", required=True)
    demo = commands.add_parser("demo", help="Create a synthetic room capture; no hardware needed")
    demo.add_argument("--output", type=Path, required=True)
    demo.add_argument("--panorama", action="store_true",
                      help="Write equirectangular panoramas instead of PINHOLE frames")
    for name, help_text in [
            ("validate", "Validate session geometry, images, calibration and timing"),
            ("replay", "Replay timestamped points and image poses into a local preview"),
            ("export", "Write a COLMAP initialization dataset")]:
        command = commands.add_parser(name, help=help_text)
        command.add_argument("session", type=Path)
        command.add_argument("--voxel-size", type=float, default=0.05, metavar="METERS")
        command.add_argument("--max-voxels", type=int, default=1_000_000)
        command.add_argument("--allow-provisional", action="store_true",
                             help="Diagnostic output with unfinalized poses or calibration")
        if name != "validate":
            command.add_argument("--output", type=Path, required=True)
    views = commands.add_parser(
        "panorama-views", help="Cut fixed PINHOLE views from equirectangular panoramas "
                               "(ffmpeg required)")
    views.add_argument("session", type=Path)
    views.add_argument("--output", type=Path, required=True)
    layout = views.add_mutually_exclusive_group()
    layout.add_argument("--layout", choices=sorted(PRESETS), default="cube")
    layout.add_argument("--views", type=Path, metavar="JSON",
                        help="List of {name, yaw_deg, pitch_deg, roll_deg}")
    views.add_argument("--size", type=int, default=1024, metavar="PIXELS")
    views.add_argument("--fov-deg", type=float,
                       help="Field of view of every view (default: the layout's, 90 for cube)")
    views.add_argument("--interp", choices=INTERPOLATIONS, default="lanczos")
    views.add_argument("--ffmpeg", default="ffmpeg")
    views.add_argument("--ffprobe", default="ffprobe")
    livox = commands.add_parser(
        "import-livox", help="Convert a Livox rosbag2 recording (ROS 2 required)")
    livox.add_argument("bag", type=Path)
    livox.add_argument("--output", type=Path, required=True)
    livox.add_argument("--lidar-topic", default="/livox/lidar")
    livox.add_argument("--imu-topic", default="/livox/imu")
    livox.add_argument("--allow-unsynced", action="store_true",
                       help="Write a provisional recording when PTP sync is not evident")
    view = commands.add_parser(
        "ros-pointcloud", help="Republish Livox CustomMsg as PointCloud2 for viewers (ROS 2)")
    view.add_argument("--input", default="/livox/lidar")
    view.add_argument("--output", default="/splatrig/points")
    start = commands.add_parser(
        "start", help="Check the machine, start the Livox driver, live console and GLIM, "
                      "and open the console in a browser (ROS 2)")
    start.add_argument("--port", type=int, default=8090)
    start.add_argument("--captures", type=Path, default=Path.home() / "captures")
    start.add_argument("--gopro", default="auto", help="Camera IP, 'auto' or 'none'")
    start.add_argument("--no-slam", action="store_true", help="Do not run GLIM")
    start.add_argument("--no-browser", action="store_true", help="Do not open a browser")
    start.add_argument("--calibration", type=Path,
                       help="calibration.json from calibrate-gyro, to show the camera pose")
    start.add_argument("--camera-offset", type=float, nargs=3, metavar=("X", "Y", "Z"),
                       help="MAX2 center in the LiDAR frame, meters (default: the last one used)")
    start.add_argument("--driver-launch", default="msg_MID360s_launch.py",
                       help="livox_ros_driver2 launch file for this LiDAR model")
    doctor = commands.add_parser(
        "doctor", help="Report whether this machine is ready for a live capture")
    doctor.add_argument("--port", type=int, default=8090)
    doctor.add_argument("--gopro", default="auto", help="Camera IP, 'auto' or 'none'")
    doctor.add_argument("--no-slam", action="store_true", help="Do not require GLIM")
    live = commands.add_parser(
        "live", help="Local live console: LiDAR cloud, MAX2 preview and recording (ROS 2)")
    live.add_argument("--port", type=int, default=8090)
    live.add_argument("--captures", type=Path, default=Path.home() / "captures")
    live.add_argument("--gopro", default="auto", help="Camera IP, 'auto' or 'none'")
    live.add_argument("--no-preview", action="store_true",
                      help="Do not start the MAX2 preview automatically")
    live.add_argument("--slam", action="store_true",
                      help="Run GLIM live and show the route, camera pose and a voxel map")
    live.add_argument("--calibration", type=Path,
                      help="calibration.json from calibrate-gyro, to show the camera pose")
    live.add_argument("--camera-offset", type=float, nargs=3, metavar=("X", "Y", "Z"),
                      help="MAX2 center in the LiDAR frame, meters (default: the last one used)")
    output_root = default_output_root()
    for command in (start, live):
        command.add_argument("--output-root", type=Path, default=output_root,
                             help="Console results and settings (default: %(default)s)")
    live.add_argument("--lidar-topic", default="/livox/lidar")
    live.add_argument("--imu-topic", default="/livox/imu")
    glim = commands.add_parser(
        "glim-bag", help="Copy a Livox bag as PointCloud2 with per-point time for GLIM (ROS 2)")
    glim.add_argument("bag", type=Path)
    glim.add_argument("--output", type=Path, required=True)
    glim.add_argument("--lidar-topic", default="/livox/lidar")
    glim.add_argument("--imu-topic", default="/livox/imu")
    glim.add_argument("--points-topic", default="/livox/points")
    glim_config = commands.add_parser(
        "glim-config", help="Write a GLIM configuration for a Livox Mid-360(S)")
    glim_config.add_argument("--output", type=Path, required=True)
    glim_config.add_argument("--gpu", action="store_true", help="Use GLIM's GPU modules")
    max2 = commands.add_parser(
        "max2-frames", help="Decode GoPro MAX2 .360 frames to equirectangular panoramas")
    max2.add_argument("video", type=Path)
    max2.add_argument("--output", type=Path, required=True)
    max2.add_argument("--every", type=int, default=15, help="Keep every Nth original frame")
    max2.add_argument("--width", type=int, default=3840)
    max2.add_argument("--format", choices=["jpg", "png"], default="jpg")
    process = commands.add_parser(
        "process-capture", help="Capture folder from `live` -> provisional COLMAP dataset (ROS 2, GLIM)")
    process.add_argument("capture", type=Path)
    process.add_argument("--output", type=Path, required=True)
    process.add_argument("--camera-offset", type=float, nargs=3, metavar=("X", "Y", "Z"),
                         help="MAX2 center in the LiDAR frame, meters (default: the "
                              "calibration's accelerometer estimate)")
    rotation = process.add_mutually_exclusive_group(required=True)
    rotation.add_argument("--camera-ypr", type=float, nargs=3, metavar=("YAW", "PITCH", "ROLL"),
                          help="Hand-entered MAX2 front relative to LiDAR +X, degrees")
    rotation.add_argument("--calibration", type=Path, help="calibration.json from calibrate-gyro")
    process.add_argument("--video", type=Path, help="Local .360 file instead of downloading")
    process.add_argument("--gopro", default="auto", help="Camera IP, 'auto' or 'none'")
    process.add_argument("--every", type=int,
                         help="Keep every Nth frame instead of choosing frames along the route")
    process.add_argument("--spacing", type=float, default=0.15,
                         help="Take a frame each time the rig moved this far, meters")
    process.add_argument("--spacing-deg", type=float, default=10.0,
                         help="... or turned this far, degrees")
    process.add_argument("--window", type=float, default=0.5,
                         help="Once a frame is due, keep the least smeared of the frames in "
                              "this many seconds; shorter gives more frames")
    process.add_argument("--max-turn", type=float, default=60.0,
                         help="Never keep a frame turning faster than this, degrees/s "
                              "(30 at most when the recording gives no exposure times)")
    process.add_argument("--max-blur", type=float, default=0.75,
                         help="Never keep a frame whose turn smears it further than this "
                              "during its exposure, pixels of a view")
    process.add_argument("--min-range", type=float, default=0.6,
                         help="Drop LiDAR points closer than this to the sensor, meters")
    process.add_argument("--no-masks", action="store_true",
                         help="Do not write masks/ for the operator and the mount")
    process.add_argument("--rig-radius", type=float, default=0.08,
                         help="Radius of the rig masked under the LiDAR, meters")
    process.add_argument("--person-python",
                         help="Python with torch and torchvision for person masks "
                              "(default: $SPLATRIG_TORCH_PYTHON)")
    process.add_argument("--no-colors", action="store_true",
                         help="Keep map points gray instead of colouring them from the panoramas")
    process.add_argument("--no-imu-poses", action="store_true",
                         help="Interpolate between SLAM poses without the LiDAR's IMU")
    process.add_argument("--no-refine", action="store_true",
                         help="Keep the LiDAR poses instead of refining them with COLMAP")
    depths = process.add_mutually_exclusive_group()
    depths.add_argument("--depth", action="store_true",
                        help="Write depths/ by projecting LiDAR points")
    process.add_argument("--voxel", type=float, default=0.03,
                         help="Map point spacing for 3DGS initialization, meters")
    process.add_argument("--width", type=int, default=7680,
                         help="Panorama width; 7680 keeps the MAX2's full resolution")
    process.add_argument("--size", type=int, default=1600, help="View size in pixels")
    process.add_argument("--layout", choices=sorted(PRESETS), default="lens",
                         help="lens: views inside one MAX2 lens each, clear of the seam")
    refine = commands.add_parser(
        "refine-poses", help="Copy a dataset into a new folder with COLMAP-refined poses")
    refine.add_argument("dataset", type=Path, help="A dataset/ folder from process-capture")
    refine.add_argument("--output", type=Path, required=True, help="New dataset folder")
    train = commands.add_parser(
        "train", help="Train a 3DGS scene from a dataset with LichtFeld Studio")
    train.add_argument("dataset", type=Path, help="A dataset/ folder from process-capture")
    train.add_argument("--output", type=Path, required=True, help="New folder for the scene")
    train.add_argument("--iterations", type=int, default=15000, help="Training steps")
    train.add_argument("--steps-scaler", type=float,
                       help="Scale the trainer's whole 30,000-step schedule instead of "
                            "--iterations (0.5 gives 15,000 steps)")
    train.add_argument("--sh-degree", type=int, default=3, choices=(0, 1, 2, 3),
                       help="Colour detail by viewing direction")
    train.add_argument("--max-cap", type=int, default=5_000_000, help="Most splats")
    train.add_argument("--resize", default="auto", choices=("auto", "1", "2", "4", "8"),
                       help="Reduce the images by this factor")
    train.add_argument("--max-width", type=int, default=3840,
                       help="Widest image in pixels; 0 for no limit")
    train.add_argument("--centralize", default="off",
                       choices=("off", "by_pointcloud", "by_cameras"),
                       help="off keeps the scene in the dataset's coordinates")
    train.add_argument("--export", default="ply", choices=("ply", "sog", "spz"),
                       help="File format of the scene")
    train.add_argument("--appearance", default="exposure",
                       choices=("exposure", "ppisp", "bilateral", "none"),
                       help="How exposure and colour differences between photos are absorbed")
    train.add_argument("--mip", action="store_true", help="Anti-aliasing filter")
    train.add_argument("--no-cpu-cache", action="store_true",
                       help="Do not keep decoded images in memory")
    train.add_argument("--mask-mode", default="ignore",
                       choices=("ignore", "none", "segment", "segment_and_ignore",
                                "alpha_consistent"),
                       help="What the dataset's masks do; ignore leaves masked pixels out")
    train.add_argument("--no-calibration-correction", action="store_true",
                       help="No per-photo warp for what the poses and timing missed")
    train.add_argument("--score-every", type=int, default=1,
                       help="After training, score the scene against every Nth photo; "
                       "0 skips the scoring (default: 1, every photo)")
    train.add_argument("--holdout-every", type=int, default=0, metavar="N",
                       help="Reserve all views of every Nth capture for scoring (0 disables)")
    train.add_argument("--depth-mode", choices=("off", "dataset", "mesh"), default="off",
                       help="Use existing dataset depths or build mesh depth for this run")
    train.add_argument("--depth-weight", type=float, default=0.05,
                       help="Metric depth loss weight when depth is enabled (default: 0.05)")
    train.add_argument("--trainer", help="LichtFeld Studio program "
                                         "(default: $SPLATRIG_LICHTFELD, then PATH)")
    train.add_argument("--keep-project", action="store_true",
                       help="Keep the trainer's project file, about as large as the scene")
    evaluate = commands.add_parser(
        "evaluate", help="Score a trained scene against its dataset's photos and write "
                         "the report into the scene's folder")
    evaluate.add_argument("scene", type=Path, help="A scene folder from train (holds splat.ply)")
    evaluate.add_argument("--dataset", type=Path,
                          help="The dataset it was trained from (default: the dataset/ "
                          "beside the scene, else the one its train.json names)")
    evaluate.add_argument("--every", type=int, default=1,
                          help="Score every Nth photo (default: 1, every photo)")
    evaluate.add_argument("--worst", type=int, default=12,
                          help="How many of the lowest photos to picture beside their "
                          "renders; 0 for no pictures")
    evaluate.add_argument("--replace", action="store_true",
                          help="Replace the scene's earlier evaluation")
    evaluate.add_argument("--trainer", help="LichtFeld Studio program "
                                            "(default: $SPLATRIG_LICHTFELD, then PATH)")
    surface = commands.add_parser("build-surface", help="Build a mesh from a timed LiDAR session")
    surface.add_argument("session", type=Path, help="Session folder with points.bin and rig poses")
    surface.add_argument("--output", type=Path, required=True, help="New mesh folder")
    surface.add_argument("--voxel", type=float, default=0.03, help="Base voxel size in metres")
    surface.add_argument("--poisson-depth", type=int, default=0, choices=[0, *range(5, 13)])
    surface.add_argument("--optimize", action="store_true",
                         help="Refit the surface and verify openings against timed LiDAR rays")
    surface.add_argument("--dataset", type=Path,
                         help="Dataset whose photos colour the vertices (default: the "
                              "dataset beside a process-capture session)")
    surface.add_argument("--no-colors", action="store_true",
                         help="Leave the mesh without vertex colours")
    texture = commands.add_parser(
        "texture-mesh", help="Texture a mesh from a dataset's photos (needs texrecon)")
    texture.add_argument("dataset", type=Path, help="A dataset/ folder from process-capture")
    texture.add_argument("--surface", type=Path, required=True,
                         help="Mesh folder from build-surface, or a mesh file in the "
                              "dataset's coordinates")
    texture.add_argument("--output", type=Path, required=True, help="New folder for the mesh")
    texture.add_argument("--max-texture", type=int, default=16384,
                         help="Largest side of the one texture image, pixels; the pages "
                              "shrink together to fit")
    texture.add_argument("--texrecon",
                         help="mvs-texturing's texrecon program (default: "
                              "$SPLATRIG_TEXRECON, then PATH)")
    texture.add_argument("--threads", type=int, help="Threads for texrecon (default: all)")
    texture.add_argument("--keep-pages", action="store_true",
                         help="Keep texrecon's own OBJ with its separate texture pages")
    depth = commands.add_parser(
        "add-depth", help="Copy a dataset into a new folder with LiDAR depth maps in depths/")
    depth.add_argument("dataset", type=Path, help="A dataset/ folder from process-capture")
    depth.add_argument("--output", type=Path, required=True, help="New dataset folder")
    depth.add_argument("--session", type=Path,
                       help="Matching timed session for mesh depth outside a processed scan")
    for command, group in ((process, depths), (depth, depth)):
        group.add_argument("--mesh-depth", action="store_true",
                           help="Ray cast a Poisson surface and reject unsupported depths")
        command.add_argument("--poisson-depth", type=int, default=0, choices=[0, *range(5, 13)],
                             help="Octree depth for --mesh-depth (default: 0, automatic)")
    alignment = commands.add_parser("check-alignment",
                                    help="Measure reprojection error on independent landmarks")
    alignment.add_argument("dataset", type=Path)
    alignment.add_argument("landmarks", type=Path,
                           help="CSV containing image,x_m,y_m,z_m,u_px,v_px")
    alignment.add_argument("--output", type=Path, required=True, help="New results folder")
    gyro = commands.add_parser(
        "calibrate-gyro", help="MAX2-to-LiDAR rotation and clock offset from a rotation capture")
    gyro.add_argument("capture", type=Path)
    gyro.add_argument("--output", type=Path, required=True, help="New calibration directory")
    gyro.add_argument("--video", type=Path, help="Local .360 file instead of downloading")
    gyro.add_argument("--gopro", default="auto", help="Camera IP, 'auto' or 'none'")
    trajectory = commands.add_parser(
        "import-trajectory", help="Convert a TUM trajectory (e.g. GLIM traj_imu.txt)")
    trajectory.add_argument("tum", type=Path)
    trajectory.add_argument("--output", type=Path, required=True)
    trajectory.add_argument("--revision", type=int, required=True)
    trajectory.add_argument("--status", choices=["live", "final"], required=True)
    trajectory.add_argument("--frame", default="imu", help="Tracked frame, e.g. imu")
    clock = commands.add_parser("fit-clock", help="Fit paired physical-event timestamps")
    clock.add_argument("events", type=Path, help="CSV columns: camera_ns,reference_ns")
    clock.add_argument("--output", type=Path, required=True)
    clock.add_argument("--max-residual-ms", type=float, default=5.0)
    poses = commands.add_parser("record-poses", help="Record live ROS 2 Odometry (ROS required)")
    poses.add_argument("--output", type=Path, required=True)
    poses.add_argument("--topic", required=True)
    poses.add_argument("--world-frame", required=True)
    poses.add_argument("--rig-frame", required=True)
    return root


def main(argv=None):
    args = parser().parse_args(argv)
    try:
        if args.command == "demo":
            report = (create_panorama_demo if args.panorama else create_demo)(args.output)
        elif args.command == "panorama-views":
            report = panorama_views(args.session, args.output, layout=args.layout,
                                    views_file=args.views, size=args.size,
                                    fov_deg=args.fov_deg, interp=args.interp,
                                    ffmpeg=args.ffmpeg, ffprobe=args.ffprobe)
        elif args.command == "import-livox":
            report = import_livox(args.bag, args.output, lidar_topic=args.lidar_topic,
                                  imu_topic=args.imu_topic,
                                  allow_unsynced=args.allow_unsynced)
        elif args.command == "ros-pointcloud":
            view_pointcloud(args.input, args.output)
            report = {"input": args.input, "output": args.output}
        elif args.command == "doctor":
            from .startup import checks, format_checks
            results = checks(args.port, args.gopro, not args.no_slam)
            print("SplatRig start-up check\n" + format_checks(results))
            return 1 if any(c.level == "fail" for c in results) else 0
        elif args.command == "start":
            from .startup import start as start_console
            start_console(args.port, args.captures, args.gopro, slam=not args.no_slam,
                          browser=not args.no_browser, calibration=args.calibration,
                          camera_offset=tuple(args.camera_offset) if args.camera_offset else None,
                          launch=args.driver_launch, output_root=args.output_root)
            return 0
        elif args.command == "live":
            from .gopro import detect_camera
            from .live import serve
            host = {"none": None, "auto": None}.get(args.gopro, args.gopro)
            if args.gopro == "auto":
                host = detect_camera()
            serve(args.port, args.captures, host, args.lidar_topic, args.imu_topic,
                  preview=not args.no_preview, live_slam=args.slam,
                  calibration=args.calibration,
                  camera_offset=tuple(args.camera_offset) if args.camera_offset else None,
                  output_root=args.output_root)
            report = {"live": "stopped"}
        elif args.command == "glim-bag":
            report = to_glim_bag(args.bag, args.output, lidar_topic=args.lidar_topic,
                                 imu_topic=args.imu_topic, points_topic=args.points_topic)
        elif args.command == "glim-config":
            report = write_glim_config(args.output, gpu=args.gpu)
        elif args.command == "process-capture":
            from .gopro import detect_camera
            from .pipeline import process_capture
            host = detect_camera() if args.gopro == "auto" else (
                None if args.gopro == "none" else args.gopro)
            report = process_capture(args.capture, args.output,
                                     camera_offset=tuple(args.camera_offset)
                                     if args.camera_offset else None,
                                     camera_ypr=tuple(args.camera_ypr) if args.camera_ypr else None,
                                     calibration=args.calibration, video=args.video,
                                     gopro_host=host, every=args.every, spacing_m=args.spacing,
                                     spacing_deg=args.spacing_deg, window_s=args.window,
                                     max_turn_dps=args.max_turn,
                                     max_blur_px=args.max_blur,
                                     min_range_m=args.min_range, masks=not args.no_masks,
                                     colors=not args.no_colors, refine=not args.no_refine,
                                     imu_rate=not args.no_imu_poses,
                                     depth=args.depth, mesh_depth=args.mesh_depth,
                                     poisson_depth=args.poisson_depth,
                                     voxel_m=args.voxel,
                                     rig_radius_m=args.rig_radius,
                                     person_python=args.person_python,
                                     width=args.width, view_size=args.size, layout=args.layout,
                                     progress=lambda name: print(f"[{name}]", file=sys.stderr,
                                                                 flush=True))
        elif args.command == "refine-poses":
            from .refine import refine_dataset
            report = refine_dataset(args.dataset, args.output, progress=lambda name: print(
                f"[{name}]", file=sys.stderr, flush=True))
        elif args.command == "train":
            from .train import train_dataset
            report = train_dataset(
                args.dataset, args.output, trainer=args.trainer,
                options={"iterations": args.iterations, "steps_scaler": args.steps_scaler,
                         "sh_degree": args.sh_degree, "max_cap": args.max_cap,
                         "resize": args.resize, "max_width": args.max_width,
                         "centralize": args.centralize, "export": args.export,
                         "appearance": args.appearance, "mip": args.mip,
                         "cpu_cache": not args.no_cpu_cache, "mask_mode": args.mask_mode,
                         "calibration_correction": not args.no_calibration_correction,
                         "score_every": args.score_every, "holdout_every": args.holdout_every,
                         "depth_mode": args.depth_mode, "depth_weight": args.depth_weight},
                keep_project=args.keep_project,
                progress=lambda name: print(f"[{name}]", file=sys.stderr, flush=True))
        elif args.command == "evaluate":
            from .evaluate import evaluate_scene
            report = evaluate_scene(
                args.scene, dataset=args.dataset, trainer=args.trainer, every=args.every,
                worst=args.worst, replace=args.replace,
                progress=lambda name: print(f"[{name}]", file=sys.stderr, flush=True))
        elif args.command == "build-surface":
            from .depthmaps import build_surface
            report = build_surface(args.session, args.output, voxel=args.voxel,
                                   poisson_depth=args.poisson_depth, optimize=args.optimize,
                                   dataset=args.dataset, colors=not args.no_colors)
        elif args.command == "texture-mesh":
            from .texture import texture_mesh
            report = texture_mesh(
                args.dataset, args.surface, args.output, texrecon=args.texrecon,
                limit=args.max_texture, threads=args.threads, keep_pages=args.keep_pages,
                progress=lambda name: print(f"[{name}]", file=sys.stderr, flush=True))
        elif args.command == "add-depth":
            from .depthmaps import add_depth
            report = add_depth(args.dataset, args.output, mesh=args.mesh_depth, session=args.session,
                               poisson_depth=args.poisson_depth)
        elif args.command == "check-alignment":
            from .alignment import check_alignment
            report = check_alignment(args.dataset, args.landmarks, args.output)
        elif args.command == "calibrate-gyro":
            from .gopro import detect_camera
            from .pipeline import calibrate_capture
            host = detect_camera() if args.gopro == "auto" else (
                None if args.gopro == "none" else args.gopro)
            report = calibrate_capture(args.capture, args.output, video=args.video,
                                       gopro_host=host)
        elif args.command == "max2-frames":
            report = extract_max2(args.video, args.output, every=args.every, width=args.width,
                                  image_format=args.format)
        elif args.command == "import-trajectory":
            report = import_trajectory(args.tum, args.output, revision=args.revision,
                                       status=args.status, frame=args.frame)
        elif args.command == "fit-clock":
            if args.output.exists():
                raise ValueError(f"Clock output already exists: {args.output}")
            with args.events.open(newline="", encoding="utf-8") as stream:
                pairs = [(int(row["camera_ns"]), int(row["reference_ns"]))
                         for row in csv.DictReader(stream)]
            clock, residuals = fit_clock(pairs, round(args.max_residual_ms*1_000_000))
            args.output.parent.mkdir(parents=True, exist_ok=True)
            report = {**clock.to_dict(), "fit": residuals}
            write_json(args.output, report)
        elif args.command == "record-poses":
            record_poses(args.output, args.topic, args.world_frame, args.rig_frame)
            report = {"output": str(args.output), "trajectory_status": "live"}
        else:
            data = prepare(args.session, allow_provisional=args.allow_provisional,
                           voxel_size=args.voxel_size, max_voxels=args.max_voxels)
            report = data.report
            if args.command == "replay":
                replay(data, args.output)
            elif args.command == "export":
                export_colmap(data, args.output)
        print(json.dumps(report, indent=2, allow_nan=False))
        return 0
    except (OSError, ValueError, KeyError, TypeError, OverflowError) as error:
        print(f"splatrig: {error}", file=sys.stderr)
        return 2

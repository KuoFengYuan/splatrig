# SPDX-License-Identifier: MIT
"""How closely a trained scene reproduces the photos of its dataset.

The scene is rendered from the camera of each scored photo and compared with the
photo (ground truth against prediction). SplatRig does not render: the trainer's own
`eval` command does, with the image size, masks and filter the scene was trained
with, and reports PSNR, SSIM and LPIPS for every photo. Masked pixels (people, the
rig) are left out of the scores as they were left out of the training.

The scene and the dataset are read only. The result is a new folder in the scene's
folder that appears only when the scoring succeeded:

    evaluation/
      index.html        the report: scores, PSNR along the capture, its spread, each
                        lens, and the worst and typical photos beside their renders
      evaluation.json   the scores of the whole set and of each lens, the pictured photos
      photos.csv        one row per scored photo
      views/            ground truth | render pictures of the worst and typical photos
      evaluation.log    the trainer's own output

What the scores mean. The scene is scored as it was exported, without the per-photo
exposure and warp models the trainer fits beside it, so differences in exposure
between photos count against it. By default the scores measure fit. When training
reserved captures, only those captures are scored. Poses and the seed map can
still come from all photos.

every scores each Nth photo in name order. When that would always land on the same
lenses of a rig, the next N that reaches every lens is used instead.
"""

from __future__ import annotations

import csv
import json
import os
from pathlib import Path
import shutil
import time

from .session import write_json
from .subsets import holdout_plan, photo_records, subset_dataset
from .train import DEFAULTS, last_lines, running, summary, trainer_program

SCENES = ("splat.ply", "splat.sog", "splat.spz")
FOLDER = "evaluation"
METRICS = ("psnr", "ssim", "lpips", "psnr_aligned", "ssim_aligned", "lpips_aligned")
WORST = 12
TYPICAL = (25, 50, 75, 95)  # percentiles of PSNR whose photos are pictured as typical


def scene_file(folder: Path) -> Path | None:
    for name in SCENES:
        if (folder / name).is_file():
            return folder / name
    return None


def scoring_step(records: list[dict], every: int) -> int:
    """every, or the next step from which each lens still has photos among those scored."""
    cameras = {record["camera"] for record in records}
    for step in range(every, every + len(cameras) + 1):
        if {record["camera"] for record in records[::step]} == cameras:
            return step
    return every


def spread(values: list[float]) -> dict:
    ordered = sorted(values)
    rank = lambda percent: ordered[min(len(ordered) - 1, int(percent / 100 * len(ordered)))]
    return {"mean": round(sum(ordered) / len(ordered), 4), "median": round(rank(50), 4),
            "min": round(ordered[0], 4), "max": round(ordered[-1], 4),
            "p5": round(rank(5), 4), "p95": round(rank(95), 4)}


def read_scores(folder: Path, records: list[dict]) -> tuple[list[dict], list[dict]]:
    """The trainer's per-photo scores joined to the dataset's records; and the records
    of the photos it listed but could not score (it skips a view when the GPU has no
    memory left for it)."""
    try:
        stored = json.loads((folder / "per_image_metrics.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as failure:
        raise ValueError(f"The trainer left no per-photo scores: {failure}") from None
    rows, missed = [], []
    for record in records:
        if record["image"] not in stored:
            continue
        runs = (stored[record["image"]] or {}).get("evaluations") or []
        scores = runs[-1] if runs else {}
        if not all(isinstance(scores.get(name), (int, float)) for name in METRICS[:3]):
            missed.append(record)
            continue
        rows.append({**record, **{name: round(float(scores[name]), 5) for name in METRICS
                                  if isinstance(scores.get(name), (int, float))},
                     "scored_fraction": scores.get("evaluated_pixel_fraction")})
    return rows, missed


def choose_pictures(rows: list[dict], worst: int) -> tuple[list[dict], list[dict]]:
    """The photos to picture: the lowest PSNR first, then those at the TYPICAL percentiles."""
    ordered = sorted(rows, key=lambda row: row["psnr"])
    low = ordered[:max(0, min(worst, len(ordered)))]
    taken = {row["image"] for row in low}
    typical = []
    for percent in TYPICAL if worst else ():
        row = ordered[min(len(ordered) - 1, int(percent / 100 * len(ordered)))]
        if row["image"] not in taken:
            taken.add(row["image"])
            typical.append({**row, "percentile": percent})
    return low, typical


def write_report(folder: Path, report: dict, rows: list[dict]):
    with (folder / "photos.csv").open("w", newline="", encoding="utf-8") as stream:
        names = ["image", "camera", "lens", "frame", *METRICS, "scored_fraction"]
        writer = csv.DictWriter(stream, names, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(rows)
    write_json(folder / "evaluation.json", report)
    columns = {name: [row.get(name) for row in rows]
               for name in ("image", "camera", "lens", "frame", *METRICS)}
    template = (Path(__file__).parent / "assets/evaluation.html").read_text(encoding="utf-8")
    encoded = json.dumps({"report": report, "photos": columns}, separators=(",", ":"),
                         allow_nan=False)
    encoded = encoded.replace("<", "\\u003c").replace(">", "\\u003e").replace("&", "\\u0026")
    (folder / "index.html").write_text(template.replace("__SPLATRIG_DATA__", encoded),
                                       encoding="utf-8")


def evaluate_scene(scene: Path, *, dataset: Path | None = None, trainer=None, every=1,
                   worst=WORST, replace=False, progress=None, poll_s=1.0) -> dict:
    """Score a trained scene's folder against the photos of the dataset it was trained
    from and write evaluation/ into it. dataset defaults to the one beside the scene,
    else the one its train.json names. progress, if given, is called with "score" and
    "pictures" as each starts. worst is how many of the lowest photos are pictured (0
    for no pictures). replace swaps an earlier evaluation for the new one once the new
    one succeeded.
    """
    scene = scene.resolve()
    splat = scene_file(scene) if scene.is_dir() else None
    if splat is None:
        raise ValueError(f"{scene} is not a scene folder (no splat.ply, .sog or .spz)")
    try:
        trained = json.loads((scene / "train.json").read_text(encoding="utf-8"))
        if not isinstance(trained, dict):
            raise ValueError("Invalid train.json. Cannot determine which views to score")
    except FileNotFoundError:
        trained = {}
    options = {**DEFAULTS, **(trained.get("options") if isinstance(trained.get("options"), dict)
                              else {})}
    if dataset is None:
        dataset = scene.parent / "dataset"
        if not dataset.is_dir() and trained.get("dataset"):
            dataset = Path(trained["dataset"])
    dataset = dataset.resolve()
    if not (dataset / "sparse/0/images.txt").is_file() or not (dataset / "images").is_dir():
        raise ValueError(f"{dataset} is not a dataset folder (no sparse/0/images.txt or images)")
    if isinstance(every, bool) or not isinstance(every, int) or not 1 <= every <= 1000:
        raise ValueError("Score every Nth photo: N must be a whole number from 1 to 1000")
    output = scene / FOLDER
    if output.exists() and not replace:
        raise ValueError(f"This scene is already scored: {output}")
    program = trainer or trainer_program()
    if not program:
        raise ValueError("Scoring needs the trainer, and LichtFeld-Studio was not found "
                         "(set SPLATRIG_LICHTFELD or put it on PATH)")
    if not os.access(program, os.X_OK):
        raise ValueError(f"{program} is not a program that can be run")
    work = scene / f".{FOLDER}-work"
    if work.exists():
        raise ValueError(f"Work folder already exists: {work}")
    records = photo_records(dataset)
    if not records:
        raise ValueError("The dataset lists no photos")
    total = len(records)
    plan = trained.get("holdout")
    if options["holdout_every"] or plan is not None:
        if not plan or holdout_plan(dataset, records, options["holdout_every"]) != plan:
            raise ValueError("The dataset or capture split differs from the training holdout")
        reserved = set(plan["held_out_images"])
        records = [record for record in records if record["image"] in reserved]
    step = scoring_step(records, every)
    masks = (dataset / "masks").is_dir() and options["mask_mode"] != "none"
    aligned = bool(options["calibration_correction"])
    settings = ["-r", str(options["resize"]), "--max-width", str(options["max_width"]),
                "--centralize", str(options["centralize"]),
                *(["--enable-mip"] if options["mip"] else []),
                *([] if aligned else ["--no-calibration-correction"]),
                *(["--mask-mode", options["mask_mode"]] if masks else [])]
    started = time.monotonic()
    work.mkdir()
    log = work / "evaluation.log"

    def run(name: str, command: list, partial: Path):
        part = work / f"{name}.log"
        with running(command, part, partial) as process:
            while process.poll() is None:
                time.sleep(poll_s)
        with log.open("ab") as stream:
            stream.write(part.read_bytes())
        said = summary(part).get("trainer_version")
        part.unlink()
        if process.returncode != 0:
            words = last_lines(log)
            raise ValueError(f"The trainer stopped with code {process.returncode}" +
                             (f": {words}" if words else "") + f"; see {log.name} in the "
                             f"{scene.name}/.{FOLDER}-failed folder")
        return said

    try:
        if progress:
            progress("score")
        source = dataset
        if plan:
            source = work / "holdout"
            records = records[::step]
            subset_dataset(dataset, source, {r["image"] for r in records})
        score = [program, "eval", str(splat), "-d", str(source), "-o", str(work / "scores"),
                 *(["--eval-all"] if plan or step == 1 else ["--test-every", str(step)]),
                 "--no-save-eval-images", *settings]
        version = run("scores", score, work / "scores")
        rows, missed = read_scores(work / "scores", records)
        shutil.rmtree(work / "scores")
        if plan:
            shutil.rmtree(source)
            received = {r["image"] for r in rows + missed}
            missed.extend(r for r in records if r["image"] not in received)
        commands, pictures_note, retried = [score], None, len(missed)
        if missed and rows:  # once more, those photos alone
            subset_dataset(dataset, work / "missed", {record["image"] for record in missed})
            again = [program, "eval", str(splat), "-d", str(work / "missed"),
                     "-o", str(work / "rescored"), "--eval-all", "--no-save-eval-images",
                     *settings]
            try:
                run("rescored", again, work / "rescored")
                commands.append(again)
                more, _ = read_scores(work / "rescored", missed)
                recovered = {r["image"] for r in more}
                missed = [r for r in missed if r["image"] not in recovered]
                order = {record["image"]: at for at, record in enumerate(records)}
                rows = sorted(rows + more, key=lambda row: order[row["image"]])
            except ValueError:  # the first run's scores stand
                pass
            shutil.rmtree(work / "missed", ignore_errors=True)
            shutil.rmtree(work / "rescored", ignore_errors=True)
        if not rows:
            raise ValueError("The trainer scored no photo of this dataset; see "
                             f"{log.name} in the {scene.name}/.{FOLDER}-failed folder")
        low, typical = choose_pictures(rows, worst)
        if low:
            if progress:
                progress("pictures")
            names = {row["image"] for row in low + typical}
            subset_dataset(dataset, work / "subset", names)
            picture = [program, "eval", str(splat), "-d", str(work / "subset"),
                       "-o", str(work / "pictured"), "--eval-all", *settings]
            try:
                run("pictures", picture, work / "pictured")
                commands.append(picture)
                made = {path.name: path for path in (work / "pictured").glob("eval_step_*/*")
                        if path.is_file()}
                (work / "views").mkdir()
                for row in low + typical:
                    source = made.get(Path(row["image"]).with_suffix(".png").name)
                    if source is not None:
                        row["picture"] = f"views/{source.name}"
                        source.rename(work / "views" / source.name)
            except ValueError as failure:  # the scores stand without their pictures
                pictures_note = str(failure)
            shutil.rmtree(work / "subset", ignore_errors=True)
            shutil.rmtree(work / "pictured", ignore_errors=True)
        cameras = []
        for camera in sorted({row["camera"] for row in rows}):
            own = [row for row in rows if row["camera"] == camera]
            psnr = spread([row["psnr"] for row in own])
            cameras.append({"camera": camera, "lens": own[0]["lens"], "photos": len(own),
                            "psnr": psnr["mean"], "psnr_p5": psnr["p5"], "psnr_p95": psnr["p95"],
                            "ssim": spread([row["ssim"] for row in own])["mean"],
                            "lpips": spread([row["lpips"] for row in own])["mean"]})
        report = {"format": "splatrig-evaluation", "version": 1, "scene": splat.name,
                  "scene_run": scene.parent.name, "dataset": str(dataset),
                  "trainer": program, "trainer_version": version or trained.get("trainer_version"),
                  "commands": commands, "photos": len(rows), "dataset_photos": total,
                  "every": step, "trained_on": plan is None, "masks": masks,
                  "depth_mode": options["depth_mode"], "mesh_depth": trained.get("mesh_depth"),
                  "skipped": [record["image"] for record in missed], "retried": retried,
                  **{name: spread([row[name] for row in rows]) for name in METRICS
                     if all(name in row for row in rows)},
                  "cameras": cameras, "worst": low, "typical": typical,
                  "pictures_note": pictures_note,
                  "iterations": trained.get("iterations"), "gaussians": trained.get("gaussians"),
                  "seconds": round(time.monotonic() - started, 1)}
        if plan:
            report["holdout"] = plan
        for key in ("synthetic", "provisional", "pose_revision", "clock_status"):
            if key in trained:
                report[key] = trained[key]
        write_report(work, report, rows)
    except BaseException:
        failed = scene / f".{FOLDER}-failed"
        shutil.rmtree(failed, ignore_errors=True)
        for part in ("scores", "missed", "rescored", "subset", "pictured", "holdout"):
            shutil.rmtree(work / part, ignore_errors=True)
        work.rename(failed)
        raise
    if output.exists():
        old = scene / f".{FOLDER}-old"
        shutil.rmtree(old, ignore_errors=True)
        output.rename(old)
        try:
            work.rename(output)
        except OSError:
            old.rename(output)
            raise
        shutil.rmtree(old)
    else:
        work.rename(output)
    shutil.rmtree(scene / f".{FOLDER}-failed", ignore_errors=True)
    return {**report, "output": str(output), "report": str(output / "index.html")}


def headline(report) -> dict | None:
    """The few figures a list shows of an evaluation; why there are none when it failed."""
    if not isinstance(report, dict):
        return None
    if report.get("error"):
        return {"error": str(report["error"])}
    try:
        return {"psnr": report["psnr"]["mean"], "ssim": report["ssim"]["mean"],
                "lpips": report["lpips"]["mean"], "photos": report["photos"],
                "psnr_aligned": (report.get("psnr_aligned") or {}).get("mean"),
                "trained_on": bool(report.get("trained_on", True))}
    except (KeyError, TypeError):
        return None


def stored_scores(scene: Path) -> dict | None:
    """The headline scores of a scene's evaluation; None when it has none."""
    try:
        return headline(json.loads(report_file(scene, "evaluation.json").read_text(encoding="utf-8")))
    except (OSError, ValueError):
        return None


def report_file(scene: Path, name: str) -> Path:
    """A file of a scene's evaluation by its path inside it, for a server to send."""
    folder = scene.resolve() / FOLDER
    path = (folder / name).resolve()
    if folder.is_symlink() or not path.is_relative_to(folder) or not path.is_file():
        raise ValueError("No such file in the evaluation")
    return path

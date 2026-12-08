# SPDX-License-Identifier: MIT
"""Choose which video frames become dataset images, from the SLAM trajectory.

Gaussian splatting needs views spread through space and free of motion blur, not
every Nth frame: standing still repeats one view and a quick turn smears it. A
frame becomes due once the rig has moved `spacing_m` or turned `spacing_deg` since
the previous keyframe; of the frames in the following `window_s`, the one that
smears least is kept.

How much a frame smears is its turn rate times its exposure time, in pixels of a
dataset view: `turn (rad/s) × exposure (s) × focal length (px)`. A frame is never
kept when that exceeds `max_blur_px`, or when it turns faster than `max_turn_dps`.
The exposure time comes from the recording, one value per frame. Without it the
smear is unknown, and frames turning faster than `UNKNOWN_EXPOSURE_TURN_DPS` are
not kept.

Where the limits come from (a MAX2 at 1/960 to 1/1315 s, 953 px focal length,
capture of 2026-12-03): panoramas turning at 45 to 60°/s reprojected 0.05 px worse
than those under 15°/s, and the two above 60°/s were 0.16 px worse with a third
fewer matches. At that exposure 60°/s smears 0.8 px. No rolling-shutter offset
between the views was found (under 0.6 ms), and nothing faster than 66°/s was
tried, hence the cap.

The turn rate is that of the trajectory around the frame time. Defocus and
translation blur are not predicted.
"""

from __future__ import annotations

from dataclasses import dataclass
import math

from .geometry import Pose, Trajectory

HALF_SPAN_NS = 50_000_000
# Turn limit when the recording does not give its exposure times.
UNKNOWN_EXPOSURE_TURN_DPS = 30.0


def rotation_deg(a, b) -> float:
    """Angle between two wxyz unit quaternions, degrees."""
    dot = abs(sum(x * y for x, y in zip(a, b)))
    return math.degrees(2 * math.acos(min(1.0, dot)))


def turn_rate_dps(trajectory: Trajectory, timestamp_ns: int, half_ns=HALF_SPAN_NS) -> float:
    """Mean turn rate over ±half_ns, clipped to the trajectory ends."""
    start = max(trajectory.times[0], timestamp_ns - half_ns)
    end = min(trajectory.times[-1], timestamp_ns + half_ns)
    if end <= start:
        return 0.0
    angle = rotation_deg(trajectory.at(start).quaternion_wxyz,
                         trajectory.at(end).quaternion_wxyz)
    return angle / ((end - start) / 1e9)


@dataclass
class Candidate:
    index: int  # video frame index
    timestamp_ns: int  # reference (trajectory) time
    pose: Pose
    turn_dps: float
    exposure_s: float | None = None
    blur_px: float | None = None  # predicted smear in a dataset view


def spread(values, digits):
    """Smallest, middle and largest of a list, rounded; None when it is empty."""
    ordered = sorted(values)
    if not ordered:
        return None
    return {"min": round(ordered[0], digits), "median": round(ordered[len(ordered) // 2], digits),
            "max": round(ordered[-1], digits)}


def select_keyframes(media_times_ns, camera_start_ns: int, trajectory: Trajectory, *,
                     spacing_m=0.15, spacing_deg=10.0, max_turn_dps=60.0,
                     window_s=0.5, exposure_s=None, focal_px=None, max_blur_px=0.75) -> dict:
    """Frame indices to extract and a report of what was skipped and why.

    exposure_s lists every video frame's exposure time and focal_px is the focal
    length of the dataset views; both are needed to predict the smear.
    """
    if spacing_m <= 0 or spacing_deg <= 0 or max_turn_dps <= 0 or window_s < 0 or \
            max_blur_px <= 0:
        raise ValueError("Keyframe spacing, turn limit, blur limit and window must be positive")
    timed = exposure_s is not None and focal_px is not None
    if timed and (len(exposure_s) != len(media_times_ns) or focal_px <= 0 or
                  any(not 0 < value < 1 for value in exposure_s)):
        raise ValueError("Exposure times must be one per video frame, each under a second")
    turn_limit = max_turn_dps if timed else min(max_turn_dps, UNKNOWN_EXPOSURE_TURN_DPS)
    first, last = trajectory.times[0], trajectory.times[-1]
    candidates, outside, gaps = [], 0, 0
    for index, media_ns in enumerate(media_times_ns):
        reference = camera_start_ns + media_ns
        if not first <= reference <= last:
            outside += 1
            continue
        try:
            candidate = Candidate(index, reference, trajectory.at(reference),
                                  turn_rate_dps(trajectory, reference))
        except ValueError:  # pose gap: no pose may be interpolated here
            gaps += 1
            continue
        if timed:
            candidate.exposure_s = exposure_s[index]
            candidate.blur_px = math.radians(candidate.turn_dps) * exposure_s[index] * focal_px
        candidates.append(candidate)

    def usable(c):
        return c.turn_dps <= turn_limit and (c.blur_px is None or c.blur_px <= max_blur_px)

    def smear(c):
        return c.turn_dps if c.blur_px is None else c.blur_px

    window_ns = round(window_s * 1e9)
    chosen, previous, blurred_windows, i = [], None, 0, 0
    while i < len(candidates):
        due = candidates[i]
        if previous is not None and \
                math.dist(due.pose.translation, previous.pose.translation) < spacing_m and \
                rotation_deg(due.pose.quaternion_wxyz,
                             previous.pose.quaternion_wxyz) < spacing_deg:
            i += 1
            continue
        best, j = None, i
        while j < len(candidates) and candidates[j].timestamp_ns <= due.timestamp_ns + window_ns:
            if usable(candidates[j]) and \
                    (best is None or smear(candidates[j]) < smear(candidates[best])):
                best = j
            j += 1
        if best is None:  # the whole window smears too much; stay due and look further
            blurred_windows += 1
            i = j
            continue
        previous = candidates[best]
        chosen.append(previous)
        i = best + 1
    rates = sorted(c.turn_dps for c in chosen)
    path = sum(math.dist(a.pose.translation, b.pose.translation)
               for a, b in zip(candidates, candidates[1:]))
    # The turn rate a frame may have: the cap, or less where its exposure is long.
    limits = [min(turn_limit, math.degrees(max_blur_px / (c.exposure_s * focal_px)))
              for c in candidates] if timed else []
    report = {"method": "trajectory spacing with the least-smeared frame per window",
              "video_frames": len(media_times_ns), "outside_trajectory": outside,
              "pose_gaps": gaps, "candidates": len(candidates),
              "too_fast": sum(not usable(c) for c in candidates),
              "blurred_windows": blurred_windows, "selected": len(chosen),
              "spacing_m": spacing_m, "spacing_deg": spacing_deg,
              "max_turn_dps": turn_limit, "window_s": window_s,
              "max_blur_px": max_blur_px if timed else None,
              "exposure_s": spread([c.exposure_s for c in candidates], 6) if timed else None,
              "turn_limit_dps": spread(limits, 1),
              "path_m": round(path, 3),
              "span_m": round(max((math.dist(a.pose.translation[:2], b.pose.translation[:2])
                                   for k, a in enumerate(chosen) for b in chosen[k + 1:]),
                                  default=0.0), 3),
              "selected_turn_dps": {"median": round(rates[len(rates) // 2], 2),
                                    "max": round(rates[-1], 2)} if rates else None,
              "selected_blur_px": spread([c.blur_px for c in chosen], 2) if timed else None,
              "limits": ["smear predicted from the trajectory's rotation and the recorded "
                         "exposure time; defocus and translation are not predicted" if timed else
                         "the recording gave no exposure times, so the turn limit is a fixed "
                         f"{turn_limit:g}°/s; defocus and translation are not predicted"]}
    return {"frames": [c.index for c in chosen], "report": report}


# What a scan needs before its dataset is worth training on; see quality_notes.
MIN_SPAN_M = 2.0
MIN_POSITIONS = 30
MAX_TOO_FAST_SHARE = 0.4
# Below this turn limit the exposure, not the operator, is what loses the frames.
DARK_TURN_DPS = 20.0


def quality_notes(report: dict) -> list:
    """[level, text] notes on how a scan was walked, from select_keyframes' report.

    Gaussian splatting reconstructs what was seen from different places. A scan
    whose photo positions lie close together, or has few of them, trains to
    blurred surfaces and floaters away from those positions; the phone scan of
    2026-12-07 had 13 positions within 1 m, with 58% of the video turning too fast.
    Reports written before span_m was recorded get no note about the span.
    """
    notes = []
    selected, span = report.get("selected"), report.get("span_m")
    candidates, too_fast = report.get("candidates"), report.get("too_fast")
    if span is not None and selected and span < MIN_SPAN_M:
        notes.append(["warn", f"All {selected} photo positions lie within {span:.1f} m of each "
                              "other. Walk through the space next time: what is seen from one "
                              "spot only comes out blurred or with floating specks."])
    if selected is not None and selected < MIN_POSITIONS:
        notes.append(["warn", f"Only {selected} photo positions. Scan for a minute or more, "
                              "moving slowly, so each surface is seen from several places."])
    limit = (report.get("turn_limit_dps") or {}).get("median") or report.get("max_turn_dps", 30)
    exposure = (report.get("exposure_s") or {}).get("median")
    if candidates and too_fast is not None and too_fast / candidates >= MAX_TOO_FAST_SHARE:
        share = round(100 * too_fast / candidates)
        if exposure and limit < DARK_TURN_DPS:
            notes.append(["warn", f"{share}% of the video would be smeared and was skipped: the "
                                  f"camera exposed for 1/{round(1 / exposure)} s, so only frames "
                                  f"turning slower than {limit:.0f}°/s are sharp. Scan with more "
                                  "light, or turn very slowly."])
        else:
            notes.append(["warn", f"{share}% of the video was turning faster than {limit:.0f}°/s "
                                  "and was skipped. Turn the rig more slowly."])
    elif too_fast:
        notes.append(["", f"{too_fast} video frames were turning too fast and were skipped"])
    return notes

"""The standalone tare calibration: measured once with the chair empty, reused by every later run.

The free-move tasks subtract a resting force, the tare, from the arm's force reading (helpers/tare_check.py).
It was measured at each run's Start, so a task switch with the monkey in the room meant measuring with him
able to reach the apple. Now the dashboard's Calibrate runs the selected task's own launch in a
calibration-only mode (launch argument tare_calibration_only:=true): the same first move, the same start
pose, CLIK posture and SmartPad settings, the same hold and checks as the in-run calibration; then the arm
parks, the result is saved here and the launch ends. Later runs read the newest valid one at Start.

WHAT A CALIBRATION IS VALID FOR. The tare is the joint torque sensors' reading minus the cabinet's model
(gravity, tool load data), mapped to a force at the apple. With nothing touching the arm that difference is
the model's error, which depends on the arm's posture, so the tare belongs to one START POSE. The cabinet's
stiffness does not change it, but the resting sag (how far the arm rests from the commanded pose under that
error, rest_offset_mm) is the error divided by the stiffness, so a calibration also belongs to one STIFFNESS
PROFILE. The key is therefore (start pose, stiffness profile), and the tool the cabinet reports when both
the calibration and the run know it. Today's free-move tasks share two start poses and two profiles, so
three calibrations cover them all: the maze start (Cued Reaches Horizontal, Restricted Move Horizontal,
Color Rule, Generated Maze; Z lock), 5 cm lower (Cued Reaches Vertical, Rails and Free, N-Choice, Foraging,
Reach Map, Restricted Move Vertical; Z lock), and Free Move (the maze start under Uniform 1000). Every one
of them parks at the elbow-positive park; the park does not enter the tare, which is measured at the start
pose.

STALENESS. The sensors drift as the arm warms up and over the day, so a calibration counts for max_age_h
(tare_calibration.max_age_h) after it was measured: 12 h by default, so one Calibrate all at room set-up lasts the
work day and the next day starts with a new one. Each session's quiet window still records how far the reading is
from the calibration (tare.off_n in the sidecar), so drift within the day shows in the data.

WHERE. <data>/tare_calibrations/<run folder>/tare_calibration.json, where <data> is the recordings folder
(outcome_tables.data_dir: $SINTHLAB_DATA_DIR, else the analysis folder), and the run folder is the
calibration launch's own (its run_launch.json, smartpad.json, experiment_start.json). One file per
calibration, never overwritten: a run records the id (the folder name) of the one it used, in its
experiment_start.json and every trial sidecar (tare.calibration), so the analysis can find it. The folder
sits one level below the recordings, so the run tables never list it.

Pure (no ROS): tested in test/test_tare_store.py.
"""
from __future__ import annotations

import json
import math
import os
import tempfile
import time
from pathlib import Path
from typing import Iterable, List, Optional, Tuple

SUBDIR = "tare_calibrations"
RECORD = "tare_calibration.json"
SCHEMA = 1
POSE_TOL_DEG = 0.2          # a start pose this close on every joint is the same pose
SOURCES = ("saved", "saved_or_here", "here")   # tare_calibration.source


def folder(data_dir) -> Path:
    """Where the calibrations are kept, under the recordings folder."""
    return Path(data_dir) / SUBDIR


def _pose(start_pose_deg) -> List[float]:
    pose = [float(v) for v in start_pose_deg]
    if len(pose) != 7 or not all(math.isfinite(v) for v in pose):
        raise ValueError(f"a start pose is 7 finite joint angles, got {start_pose_deg!r}")
    return pose


def mismatch(rec: dict, start_pose_deg, profile: str, tool: Optional[str] = None) -> Optional[str]:
    """Why `rec` does not fit a run at this start pose, stiffness profile and tool (None: it fits). The tool is
    compared only when both are known."""
    try:
        pose, theirs = _pose(start_pose_deg), _pose(rec.get("start_pose_deg") or [])
    except ValueError as exc:
        return str(exc)
    off = max(abs(a - b) for a, b in zip(pose, theirs))
    if off > POSE_TOL_DEG:
        return f"it was measured at another start pose (up to {off:.1f} deg away)"
    if str(rec.get("stiffness_profile")) != str(profile):
        return f"it was measured under {rec.get('stiffness_profile')}, this run uses {profile}"
    their_tool = rec.get("tool")
    if tool and their_tool and str(tool) != str(their_tool):
        return f"it was measured with the tool {their_tool}, the cabinet now reports {tool}"
    return None


def make_record(cal: dict, *, experiment: str, start_pose_deg, stiffness_profile: str, park: Optional[str],
                smartpad: Optional[dict], settings: dict, start_id: Optional[str], created: Optional[float] = None,
                run_folder: Optional[str] = None) -> dict:
    """The saved calibration from tare_check.calibrate's record `cal` (plus rest_offset_mm, as
    AdmittanceMoveAction.finish_calibration returns it) and what it was measured under."""
    if not cal.get("ok"):
        raise ValueError(f"only a calibration that passed its checks is saved ({cal.get('why') or 'not ok'})")
    created = time.time() if created is None else float(created)
    report = dict(smartpad or {})
    return {
        "schema": SCHEMA,
        "id": run_folder,
        "created": round(created, 3),
        "measured_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(created)),
        "experiment": experiment,                      # the task whose launch measured it
        "start_pose_deg": [round(v, 3) for v in _pose(start_pose_deg)],
        "stiffness_profile": str(stiffness_profile),   # the task's smartpad.stiffness_profile (the trial guard's)
        "reported_profile": report.get("stiffness_profile"),   # what the cabinet said it runs, if it reported
        "tool": report.get("tool"),
        "park": park,
        "tare_n": [float(v) for v in cal["tare_n"]],
        "spread_n": cal.get("spread_n"),
        "rest_offset_mm": [float(v) for v in cal.get("rest_offset_mm") or [0.0, 0.0, 0.0]],
        "n": cal.get("n"),
        "invalid": cal.get("invalid"),
        "max_gap_s": cal.get("max_gap_s"),
        "settings": dict(settings),                    # hold_sec, settle_sec, steady_n, tare_max_n
        "start_id": start_id,
        "smartpad": report,
    }


def save(rec: dict, run_dir) -> Path:
    """Write the record into the calibration launch's run folder (atomically). Returns its path."""
    run_dir = Path(run_dir)
    run_dir.mkdir(parents=True, exist_ok=True)
    rec = {**rec, "id": run_dir.name}
    path = run_dir / RECORD
    with tempfile.NamedTemporaryFile("w", encoding="utf-8", dir=run_dir, delete=False, suffix=".tmp") as f:
        tmp = Path(f.name)
        json.dump(rec, f, indent=2, allow_nan=False)
        f.write("\n")
    os.replace(tmp, path)
    return path


def load_all(data_dir) -> List[dict]:
    """Every saved calibration, newest first. Unreadable or malformed files are skipped."""
    out = []
    root = folder(data_dir)
    if not root.is_dir():
        return out
    for path in root.glob(f"*/{RECORD}"):
        try:
            rec = json.loads(path.read_text(encoding="utf-8"))
            float(rec["created"])
            _pose(rec["start_pose_deg"])
            if len(rec["tare_n"]) != 3:
                continue
        except (OSError, ValueError, KeyError, TypeError):
            continue
        rec["id"] = path.parent.name
        out.append(rec)
    out.sort(key=lambda r: float(r["created"]), reverse=True)
    return out


def by_start_id(records: Iterable[dict], start_id: str) -> Optional[dict]:
    """The calibration a dashboard Calibrate saved, by its Start id."""
    return next((r for r in records if start_id and r.get("start_id") == start_id), None)


def choose(records: Iterable[dict], start_pose_deg, profile: str, max_age_h: float, now: Optional[float] = None,
           tool: Optional[str] = None) -> Tuple[Optional[dict], str]:
    """The newest calibration that fits this start pose and profile (and tool) and is at most max_age_h old,
    and a plain reason when there is none."""
    now = time.time() if now is None else float(now)
    fitting = [r for r in records if mismatch(r, start_pose_deg, profile, tool) is None]
    if not fitting:
        return None, f"no tare calibration for this start pose under {profile}"
    newest = max(fitting, key=lambda r: float(r["created"]))
    age = now - float(newest["created"])
    if age < -60.0:
        return None, f"the newest calibration ({newest.get('id')}) is dated in the future: check the clock"
    if age > float(max_age_h) * 3600.0:
        return None, (f"the newest calibration for this start pose is {age_text(age)} old "
                      f"(tare_calibration.max_age_h {float(max_age_h):g} h)")
    return newest, ""


def age_text(sec: float) -> str:
    """12 s, 14 min, 3.2 h, 2 days."""
    sec = max(0.0, float(sec))
    if sec < 60:
        return f"{sec:.0f} s"
    if sec < 3600:
        return f"{sec / 60:.0f} min"
    if sec < 48 * 3600:
        return f"{sec / 3600:.1f} h"
    return f"{sec / 86400:.0f} days"


def used(rec: dict, now: Optional[float] = None) -> dict:
    """What a run records about the calibration it uses (experiment_start.json, each sidecar's tare)."""
    now = time.time() if now is None else float(now)
    return {"source": "saved", "id": rec.get("id"), "measured_at": rec.get("measured_at"),
            "age_min": round((now - float(rec["created"])) / 60.0, 1), "experiment": rec.get("experiment"),
            "tare_n": rec.get("tare_n"), "spread_n": rec.get("spread_n"), "rest_offset_mm": rec.get("rest_offset_mm"),
            "stiffness_profile": rec.get("stiffness_profile"), "tool": rec.get("tool"),
            "start_pose_deg": rec.get("start_pose_deg")}


def source_of(value) -> str:
    """tare_calibration.source, checked."""
    s = str(value).strip().lower()
    if s not in SOURCES:
        raise ValueError(f"tare_calibration.source must be one of {', '.join(SOURCES)}, not {value!r}")
    return s

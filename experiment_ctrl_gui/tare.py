"""The dashboard's side of the standalone tare calibration (sinthlab_bringup/helpers/tare_store.py).

    status(key, values, records, others)   what the top bar shows for the selected task
    start_problem(values, records)         why Start refuses a task with no usable calibration (None: it may start)
    plan(values_by_key, records, selected) what Calibrate all measures: one launch per start pose and profile

A task takes part if its YAML has tare_calibration.enabled (every task today). Calibrate itself is a Start of
the selected task with the launch argument tare_calibration_only:=true (server.App.calibrate), so it goes
through every check Start makes, and the SmartPad app gets that task's settings.
"""
from __future__ import annotations

import time
from typing import Dict, List, Optional

import experiments as ex
from sinthlab_bringup.helpers import tare_store

DEFAULT_MAX_AGE_H = 12.0
PLAIN = ("move_horizontal", "move_vertical")   # Calibrate all measures a group with these when it can: the plainest launch
FRESH_MIN = 30.0    # Calibrate all skips a start pose measured this recently [min]: a second press resumes


def ago(sec: float) -> str:
    """The calibration's age as the top bar shows it, in whole minutes: the bar refreshes every 3 s, and a count in
    seconds ticked with it (rig results 2026-12-07, follow-up 2). Just now, 14 min ago, 3.2 h ago, 2 days ago."""
    sec = max(0.0, float(sec))
    if sec < 60:
        return "just now"
    if sec < 3600:
        return f"{int(sec // 60)} min ago"
    return f"{tare_store.age_text(sec)} ago"


def applies(values: Dict[str, object]) -> bool:
    """The task has the pre-task calibration (and so can use a saved one)."""
    return "tare_calibration.enabled" in values


def _key(values: Dict[str, object]):
    return (values.get(ex.START_POSE), str(values.get("smartpad.stiffness_profile")))


def _max_age(values: Dict[str, object]) -> float:
    return float(values.get("tare_calibration.max_age_h", DEFAULT_MAX_AGE_H))


def _source(values: Dict[str, object]) -> str:
    return tare_store.source_of(values.get("tare_calibration.source", "here"))


def status(key: str, values: Dict[str, object], records: List[dict], others: Dict[str, Dict[str, object]],
           now: Optional[float] = None) -> dict:
    """For the top bar: does this task use a saved calibration, is there a usable one, how old, and which
    other tasks share it (`others`: key -> current values of every task)."""
    now = time.time() if now is None else float(now)
    if not applies(values):
        return {"applies": False}
    enabled = bool(values.get("tare_calibration.enabled"))
    source = _source(values)
    pose, profile = _key(values)
    try:
        rec, why = tare_store.choose(records, pose, profile, _max_age(values), now)
    except ValueError as exc:
        rec, why = None, str(exc)
    shared = [ex.BY_KEY[k].label for k, v in others.items()
              if k != key and k in ex.BY_KEY and applies(v) and _key(v) == (pose, profile)]
    newest = next((r for r in records if tare_store.mismatch(r, pose, profile) is None), None)
    out = {"applies": True, "enabled": enabled, "source": source, "max_age_h": _max_age(values),
           "profile": profile, "valid": rec is not None, "why": why, "shared_with": shared,
           "record": None}
    shown = rec or newest
    if shown is not None:
        out["record"] = {"id": shown.get("id"), "measured_at": shown.get("measured_at"),
                         "age_sec": round(now - float(shown["created"]), 1),
                         "age": tare_store.age_text(now - float(shown["created"])),
                         "ago": ago(now - float(shown["created"])),
                         "tare_n": shown.get("tare_n"), "spread_n": shown.get("spread_n"),
                         "rest_offset_mm": shown.get("rest_offset_mm"),
                         "by": ex.BY_KEY[shown["experiment"]].label if shown.get("experiment") in ex.BY_KEY
                         else shown.get("experiment")}
    return out


def start_problem(values: Dict[str, object], records: List[dict], now: Optional[float] = None) -> Optional[str]:
    """Why Start refuses: the task needs a saved calibration (tare_calibration.source saved) and has none it can
    use. saved_or_here falls back to calibrating in the run; here and enabled false never need one."""
    if not applies(values) or not bool(values.get("tare_calibration.enabled")):
        return None
    if _source(values) != "saved":
        return None
    pose, profile = _key(values)
    rec, why = tare_store.choose(records, pose, profile, _max_age(values), now)
    if rec is not None:
        return None
    return (f"{why}. With the chair empty, press Calibrate in the top bar's Set-up step (the arm goes to the start "
            f"pose, holds about 4 s untouched and parks), then Start. Or set tare_calibration.source to "
            f"saved_or_here (calibrate in this run) on the Per-run tab")


def groups(values_by_key: Dict[str, Dict[str, object]], selected: Optional[str] = None) -> List[dict]:
    """The calibrations the tasks need: one per (start pose, stiffness profile) among the tasks that use a saved
    one (tare_calibration.enabled, source saved or saved_or_here), with today's edits. Each group is measured by
    the launch of one of its tasks (`key`): the selected task if it is in the group, else Cued Reaches (PLAIN),
    else the first in the dashboard's order. The selected task's group comes first (the SmartPad app may already have its settings),
    then the others under the same profile, then the rest, so the profile changes as few times as possible."""
    out: List[dict] = []
    for e in ex.EXPERIMENTS:
        v = values_by_key.get(e.key)
        if v is None or not applies(v) or not bool(v.get("tare_calibration.enabled")):
            continue
        try:
            if _source(v) == "here":
                continue
            pose, profile = _key(v)
            g = next((g for g in out if tare_store.mismatch(
                {"start_pose_deg": g["pose"], "stiffness_profile": g["profile"]}, pose, profile) is None), None)
        except ValueError:
            continue                     # a malformed pose or source: Calibrate on that task says why
        if g is None:
            g = {"key": e.key, "labels": [], "pose": list(pose), "profile": profile, "max_age_h": _max_age(v)}
            out.append(g)
        g["labels"].append(e.label)
        g["max_age_h"] = min(g["max_age_h"], _max_age(v))
        if e.key == selected or (e.key in PLAIN and g["key"] != selected):
            g["key"] = e.key
    first = next((g for g in out if g["key"] == selected), out[0] if out else None)
    out.sort(key=lambda g: (g is not first, first is not None and g["profile"] != first["profile"]))
    for g in out:
        g["label"] = ex.BY_KEY[g["key"]].label
    return out


def plan(values_by_key: Dict[str, Dict[str, object]], records: List[dict], selected: Optional[str] = None,
         now: Optional[float] = None, fresh_min: float = FRESH_MIN) -> List[dict]:
    """Calibrate all: every group (groups) except those with a calibration from the last `fresh_min` minutes,
    so a second press after a stop or a failure measures only what is left."""
    now = time.time() if now is None else float(now)
    todo = []
    for g in groups(values_by_key, selected):
        rec, _ = tare_store.choose(records, g["pose"], g["profile"], fresh_min / 60.0, now)
        if rec is None:
            todo.append(g)
    return todo

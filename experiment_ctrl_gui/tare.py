"""The dashboard's side of the standalone tare calibration (sinthlab_bringup/helpers/tare_store.py).

    status(key, values, records, others)   what Before you start shows for the selected task
    start_problem(values, records)         why Start refuses a task with no usable calibration (None: it may start)

A task takes part if its YAML has tare_calibration.enabled (the free-move tasks); Navin's Apple Pluck,
Restricted Plane and fixed-rail Maze have their own tare and are not affected. Calibrate itself is a Start of
the selected task with the launch argument tare_calibration_only:=true (server.App.calibrate), so it goes
through every check Start makes, and the SmartPad app gets that task's settings.
"""
from __future__ import annotations

import time
from typing import Dict, List, Optional

import experiments as ex
from sinthlab_bringup.helpers import tare_store

DEFAULT_MAX_AGE_H = 4.0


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
    """For Before you start: does this task use a saved calibration, is there a usable one, how old, and which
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
    return (f"{why}. With the chair empty, press Calibrate under Before you start (the arm goes to the start "
            f"pose, holds about 4 s untouched and parks), then Start. Or set tare_calibration.source to "
            f"saved_or_here (calibrate in this run) on the Per-run tab")

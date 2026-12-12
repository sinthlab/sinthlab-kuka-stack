"""Reward volume: the valve calibration (analysis/reward_calibrations/<newest>/*.json, written by
analysis/reward_calibration.py fit) -> mL per reward for a reward setting, and back.

A reward is reward_pulse.count pulses of reward_pulse.pulse_ms, gap_ms apart. A calibration profile holds
one count (its `burst`), with the volume PER REWARD at each calibrated width. The volume for a width is
analysis/reward_calibration.volume_for, the one rule every caller uses (see there): the profile's model inside
the calibrated widths; outside, extrapolated along the fit's slope from the calibrated end, and marked so. A
count with no profile has no estimate. The page does the same in static/juice.js (profileVolume), from
calibration() as served by GET /api/reward/calibration; one table of cases tests both.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path
from typing import Optional

import experiments as ex

if str(ex.ANALYSIS) not in sys.path:
    sys.path.insert(0, str(ex.ANALYSIS))
import reward_calibration as rc  # noqa: E402  (analysis/: the volume rule)

FOLDER = ex.ANALYSIS / "reward_calibrations"


def calibration(folder: Optional[Path] = None) -> Optional[dict]:
    """The newest calibration set with a fitted profile (folders are named <date>_<setup>, so the newest sorts
    last), or None. A set holding only a sweep in progress (its .plan.json) is passed over."""
    root = Path(folder) if folder else FOLDER
    sets = sorted((p for p in root.glob("*") if p.is_dir()), reverse=True) if root.is_dir() else []
    for d in sets:
        got = _profiles(d)
        if got:
            return {"set": d.name, "profiles": got}
    return None


def _profiles(d: Path) -> list:
    profiles = []
    for f in sorted(d.glob("*.json")):
        if f.name.endswith(".plan.json"):
            continue
        p = json.loads(f.read_text())
        if "points" not in p or "valid_width_ms" not in p:
            continue
        profiles.append({"file": f.name, "burst": int(p.get("burst", 1)), "gap_ms": int(p.get("burst_gap_ms") or 0),
                         "model": p.get("model") or "interp",
                         "points": [[float(w), float(v)] for w, v in p["points"]],
                         "slope_ul_per_ms": float(p["slope_ul_per_ms"]), "intercept_ul": float(p["intercept_ul"]),
                         "valid_width_ms": p["valid_width_ms"], "created": p.get("created", ""),
                         "max_cv_pct": max((r.get("cv_pct", 0.0) for r in p.get("per_width", [])), default=None)})
    return profiles


def volume_ml(cal: Optional[dict], pulse_ms: float, count: int = 1, gap_ms: float = 0) -> dict:
    """{ml, status: calibrated | extrapolated | none, note} for one reward."""
    prof = next((p for p in (cal or {}).get("profiles", []) if p["burst"] == int(count)), None)
    if prof is None:
        return {"ml": None, "status": "none",
                "note": f"no calibration for {int(count)} pulse(s)" if cal else "no reward calibration"}
    lo, hi = prof["valid_width_ms"]
    ul = rc.volume_for(prof, pulse_ms)
    status, note = ("calibrated", "") if rc.in_range(prof, pulse_ms) else ("extrapolated", f"calibrated {lo}-{hi} ms")
    if int(count) > 1 and prof["gap_ms"] and int(gap_ms) != prof["gap_ms"]:
        note = "; ".join(x for x in (note, f"calibrated with a {prof['gap_ms']} ms gap") if x)
    return {"ml": round(ul / 1000.0, 3), "status": status, "note": note}


def width_for_ml(cal: Optional[dict], ml: float, count: int = 1) -> dict:
    """{ms, ml (what that width gives), status, note}: the valve time for a volume per reward."""
    prof = next((p for p in (cal or {}).get("profiles", []) if p["burst"] == int(count)), None)
    if prof is None:
        raise ValueError(f"no reward calibration for {int(count)} pulse(s)")
    ms = int(round(rc.exact_width_for(prof, float(ml) * 1000.0)))
    if ms < 10:
        raise ValueError(f"{ml:g} mL is less than {int(count)} pulse(s) give at the shortest opening")
    got = volume_ml(cal, ms, count, prof["gap_ms"])
    return {"ms": ms, **got}

"""The end-of-run summary: how the monkey did over the WHOLE run, for the session notes.

While a run goes, the Run view shows the last 20 trials (how he is doing now). Once it has ended, it shows
this instead: every trial of the run, as counts and percentages to write down, and one line of text
(`notes`) to paste into the notes. The numbers, and what each counts, are defined once in
sinthlab_bringup/helpers/run_stats.py (sessions.csv and the Run view take them from there too); this adds the run's
time, modes and the notes line.

No ROS here; tested in sinthlab_bringup/test/test_run_summary.py.
"""
from __future__ import annotations

import datetime as dt
from typing import Dict, Optional, Sequence

import experiments  # noqa: F401  (puts sinthlab_bringup on the path)
from sinthlab_bringup.helpers import run_stats
from sinthlab_bringup.helpers.run_stats import num, secs


def _frac(n: int, d: int) -> str:
    return f"{n}/{d} ({run_stats.pct(n, d)}%)" if d else "–"


def _text(v) -> str:
    return _frac(v["n"], v["of"]) if isinstance(v, dict) else str(v)


def _mins(sec: Optional[float]) -> str:
    if sec is None:
        return ""
    m = round(sec / 60)
    return f"{m // 60} h {m % 60:02d} min" if m >= 60 else f"{m} min"


def summarize(rows: Sequence[dict], experiment: str, label: str = "",
              paradigm_labels: Optional[Dict[str, str]] = None) -> Optional[dict]:
    """The whole run, from its trials.csv rows (in trial order); None with no trials.
    `label` is the task's name and `paradigm_labels` maps a paradigm (tab key or name) to its tab's label.
    run_stats.numbers(), plus duration_s, modes, subject and notes."""
    out = run_stats.numbers(rows, experiment)
    if out is None:
        return None
    rows = run_stats.as_csv(rows)
    labels = {str(k).lower(): v for k, v in (paradigm_labels or {}).items()}
    labels.update({str(v).lower(): v for v in (paradigm_labels or {}).values()})
    modes = [labels.get(p.lower(), p) for p in dict.fromkeys(r.get("paradigm") for r in rows) if p]
    starts = [x for x in (num(r.get("t_start")) for r in rows) if x is not None]
    ends = [x for x in (num(r.get("t_end")) for r in rows) if x is not None]
    t0 = min(starts) if starts else None
    duration = (max(ends) - t0) if t0 is not None and ends else None
    out.update({"duration_s": duration, "modes": modes,
                "subject": next((r["subject"] for r in rows if r.get("subject")), "")})

    # One line for the notes (the dashboard adds the juice, from its valve calibration).
    mode_text = ", ".join(modes)
    notes = [f"{label} ({mode_text})" if label and modes else label or mode_text]
    if out["subject"]:
        notes.append(out["subject"])
    if t0 is not None:
        notes.append(dt.datetime.fromtimestamp(t0).strftime("%Y-%m-%d %H:%M"))
    if duration is not None:
        notes.append(_mins(duration))
    probes = out["probes"]
    notes.append(f"{out['trials']} trials" + (f" and {probes} probe{'s' if probes != 1 else ''}" if probes else ""))
    notes.append(f"completed {_frac(out['completed'], out['counted'])}")
    if out["correct"]:
        c = out["correct"]
        notes.append(f"{c['label'].lower()} {_frac(c['n'], c['of'])}")
    by_third = out["by_third"]
    if by_third:
        notes.append("completed by third " + "/".join("–" if p is None else str(p) for p in by_third["completed"]) + "%")
    notes += [f"{k} {n}" for k, n in out["misses"].items() if n]
    if out["aborted"]:
        notes.append(f"aborted {out['aborted']}")
    notes += [f"{d[0].lower()} {_text(d[1])}" for d in out["details"] if d[1] != "–"]
    if out["latency_s"] is not None:
        notes.append(f"median time to outcome {secs(out['latency_s'])}")
    if out["stops"]:
        notes.append(f"{out['stops']} stopped or paused")
    out["notes"] = [n for n in notes if n]
    return out

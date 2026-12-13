"""A run's numbers, defined once: how the monkey did, from the run's trials.csv rows.

Three places show them, each its own way: sessions.csv (one row per run, which Today vs recent reads), the end-of-run
summary and its notes line (experiment_ctrl_gui/run_summary.py), and the Run view during a run (the last 20 trials).
All three take them from here, so they cannot disagree.

    numbers(rows, experiment)              the whole run: the common numbers and the task's own
    numbers(rows, experiment, live=True)   the same, over each number's window in the Run view
    session_fields(rows, experiment)       the run's numbers as sessions.csv columns
    session_columns(experiment)            those columns and what each means

The common numbers:
  Trials      his trials: Stop and Pause (the operator's) and Foraging probes (nothing to complete) left out.
  Completed   trials that ended in a response (a reach, a choice, the goal, all zones found, the session finished),
              right or wrong, of his trials that were not aborted (go cue failed, safety trip, SmartPad mismatch:
              rarely his doing; counted apart).
A task whose unit is a session (Free Move, the Reach Map: TaskSpec.unit) is the exception to "Stop and Pause left
out": with session_sec 0, as shipped, Stop or Pause is how a session ends (Zach, 2026-12-07). So a session ended by
Stop or Pause once it had begun (its go cue) is one of his trials and completed, and its movements and rewards count
in every number. One ended before its go cue is still the operator's.
  Correct     only where the task has a right answer and he can be wrong (TaskSpec.correct): of the completed
              trials it scores, those he got right.
  Time to outcome   the median from the go cue to the outcome, over the completed trials.
A task's own numbers (TaskSpec.stats) are declared in its file in helpers/tasks/.

No ROS here; tested in sinthlab_bringup/test/test_run_stats.py.
"""
from __future__ import annotations

from typing import Dict, List, Optional, Sequence

from sinthlab_bringup.helpers import tasks
from sinthlab_bringup.helpers.tasks.base import Average, Fraction, Row, Total, num

OPERATOR = ("stop_requested", "paused")
# A response, right or wrong: outcome_tables.SUCCESS plus a reach to the wrong end. ("snap" and "timeout" are the
# archived tasks' outcomes, archive/legacy_tasks/: old runs still list them.)
COMPLETE = ("snap", "goal", "reach", "reach_wrong", "choice", "choice_unrewarded", "forage_done", "session_end")
NO_RESPONSE = ("response_timeout", "timeout")
ABORTED = ("go_cue_failed", "safety_trip", "smartpad_mismatch", "arm_lost")
LIVE_TRIALS = 20                   # the Run view's window for the rewarded trials
LIVE_LATENCY = 10                  # and for the time to outcome
MIN_FOR_THIRDS = 12

SESSION_NUMBERS = {
    "n_monkey_trials": "his trials: Stop, Pause and Foraging probes left out (a session task keeps a session ended "
                       "by Stop or Pause after its go cue, as completed)",
    "n_stops": "trials ended by Stop or Pause (in a session task, also counted as his once the session had begun)",
    "n_probes": "Foraging probe trials",
    "n_aborted": "trials aborted: go cue failed, safety trip, SmartPad mismatch or the arm lost (probes included)",
    "n_completed": "his trials that ended in a response, right or wrong",
    "pct_completed": "n_completed over his trials that were not aborted [%]",
    "n_scored": "completed trials scored for a right answer (where the task has one and he can be wrong)",
    "pct_right": "right answers over n_scored [%] (the dashboard's Correct; the task's rule is its hint)",
    "median_latency_s": "median time from the go cue to the outcome, over the completed trials [s]",
    "n_no_response": "trials with no response in time",
    "n_early_touch": "trials ended by an early touch",
    "n_wrong_end": "trials ended at a wrong end (reach_wrong)",
}


def as_csv(rows: Sequence[dict]) -> List[Row]:
    """Rows as the CSV reader gives them: every value a string."""
    return [{k: "" if v is None else str(v) for k, v in r.items()} for r in rows]


def is_session_stop(r: Row, spec) -> bool:
    """A session ended by Stop or Pause after its go cue, in a task whose unit is a session: his, and completed."""
    return (spec is not None and spec.unit == "session" and r.get("outcome") in OPERATOR
            and r.get("t_go") not in ("", None))


def is_operator(r: Row, spec) -> bool:
    """Ended by Stop or Pause and left out of his trials (see is_session_stop)."""
    return r.get("outcome") in OPERATOR and not is_session_stop(r, spec)


def is_complete(r: Row, spec) -> bool:
    return r.get("outcome") in COMPLETE or is_session_stop(r, spec)


def his_trials(rows: Sequence[Row], spec) -> List[Row]:
    """His trials, in order: Stop, Pause (bar a session task's begun sessions) and Foraging probes left out."""
    return [r for r in rows if not is_operator(r, spec) and not is_probe(r)]


def is_probe(r: Row) -> bool:
    """A Foraging probe: no rewards, nothing to complete. Older rows have no probe column: probe_end."""
    return r.get("probe") == "1" or r.get("outcome") == "probe_end"


def median(xs: Sequence[Optional[float]]) -> Optional[float]:
    v = sorted(x for x in xs if x is not None)
    if not v:
        return None
    m = len(v) // 2
    return v[m] if len(v) % 2 else (v[m - 1] + v[m]) / 2


def pct(n: int, of: int) -> Optional[int]:
    return round(100.0 * n / of) if of else None


def secs(x: Optional[float]) -> str:
    if x is None:
        return "–"
    return f"{round(x)} s" if x >= 100 else f"{x:.1f} s"


def frac(n: int, of: int):
    """A fraction as the dashboard takes it ({"n", "of"}: it shows "28% 5/18"), or "–" with nothing to count."""
    return {"n": n, "of": of} if of else "–"


def _shows_wrong_end(experiment: str) -> bool:
    """A reach on a rail with a wrong end (in the chained reaches a wrong end is a missed goal, scored there)."""
    spec = tasks.BY_KEY.get(experiment)
    return bool(spec) and spec.paradigm_param == "centre_out.target"


# ---------------------------------------------------------------- one number
def _value(stat, trials: List[Row], window: int = 0):
    """The number over `trials` (his trials, in order): {"n", "of"}, a number, text, or None."""
    if isinstance(stat, Fraction):
        counted = [r for r in trials if stat.counted(r)]
        counted = counted[-window:] if window else counted
        return {"n": sum(1 for r in counted if stat.hit(r)), "of": len(counted)}
    if isinstance(stat, Average):
        values = [num(r.get(stat.value)) for r in trials if stat.counted(r)]
        values = [x for x in values if x is not None]
        if stat.take:
            values = values[:stat.take] if stat.take > 0 else values[stat.take:]
        values = values[-window:] if window else values
        if not values:
            return None
        return median(values) if stat.how == "median" else sum(values) / len(values)
    v = stat.value(trials)
    return {"n": v[0], "of": v[1]} if isinstance(v, tuple) else v


def _text(stat, v):
    """What the dashboard shows: a fraction stays {"n", "of"}; anything else becomes text ("–": nothing)."""
    if isinstance(v, dict):
        return frac(v["n"], v["of"])
    if v is None or v == "":
        return "–"
    if isinstance(stat, Average):
        return secs(v) if stat.unit == "s" else f"{v:.1f}"
    return stat.text(v) if isinstance(stat, Total) and stat.text else str(v)


def _column(stat, v):
    if isinstance(v, dict):
        return round(100.0 * v["n"] / v["of"], 1) if v["of"] else ""
    if v is None:
        return ""
    return round(v, stat.digits) if isinstance(v, float) else v


def _live_window(stat) -> Optional[int]:
    """The stat's window in the Run view (0: the whole run so far), or None when it is not shown there."""
    if isinstance(stat, Total):
        return 0 if stat.live else None
    return stat.live or None


# ---------------------------------------------------------------- the run
def numbers(rows: Sequence[dict], experiment: str, live: bool = False) -> Optional[dict]:
    """The run's numbers from its trials.csv rows (in trial order); None with no rows.

    trials, stops, probes, aborted (counts); completed (and `counted`, its denominator); correct ({"n", "of", "label",
    "hint"}, or None where the task has no right answer or nothing was scored); latency_s; misses ({name: count});
    rewarded ({"n", "of"}) and rewards; by_third (whole run only); and details: the task's own numbers,
    [[label, value, hint], ...], each value {"n", "of"} or text. With `live`, each number is over its window in the
    Run view (the last 20 trials it counts, ...), its label says so, and a number with nothing to show is left out.
    """
    if not rows:
        return None
    rows = as_csv(rows)
    spec = tasks.BY_KEY.get(experiment)
    stops = [r for r in rows if r.get("outcome") in OPERATOR]
    ran = [r for r in rows if not is_operator(r, spec)]
    probes = [r for r in ran if is_probe(r)]
    trials = his_trials(rows, spec)
    counted = [r for r in trials if r.get("outcome") not in ABORTED]
    done = [r for r in trials if is_complete(r, spec)]
    rule = spec.correct if spec else None
    scored = [r for r in done if rule.counted(r)] if rule else []
    window = rule.live if (live and rule) else 0
    scored_now = scored[-window:] if window else scored

    count = lambda outs, among=trials: sum(r.get("outcome") in outs for r in among)   # noqa: E731
    recent = trials[-LIVE_TRIALS:] if live else trials
    latencies = [num(r.get("outcome_latency_s")) for r in done]
    out = {
        "trials": len(trials), "stops": len(stops), "probes": len(probes),
        "aborted": count(ABORTED, ran),            # a probe can abort too (go cue, safety)
        "completed": len(done), "counted": len(counted),
        "correct": ({"n": sum(1 for r in scored_now if rule.hit(r)), "of": len(scored_now),
                     "label": rule.label + (f" · last {window}" if window else ""), "hint": rule.hint}
                    if rule and scored_now and not (live and not rule.live) else None),
        "latency_s": median(latencies[-LIVE_LATENCY:] if live else latencies),
        "misses": {"no response": count(NO_RESPONSE), "early touch": count(("early_touch",)),
                   "wrong end": count(("reach_wrong",)) if _shows_wrong_end(experiment) else 0},
        "rewarded": {"n": sum((num(r.get("n_rewards")) or 0) > 0 for r in recent), "of": len(recent)},
        "rewards": sum(int(num(r.get("n_rewards")) or 0) for r in trials),
        "by_third": None if live else _by_third(trials, rule, spec),
        "details": [],
    }
    for stat in (spec.stats if spec else ()):
        if not stat.label or (stat.only_if and not stat.only_if(trials)):
            continue
        if live:
            w = _live_window(stat)
            if w is None:
                continue
            v = _text(stat, _value(stat, trials, w))
            if v != "–":
                out["details"].append([stat.label + (f" · last {w}" if w else ""), v, stat.hint])
        elif stat.summary:
            out["details"].append([stat.label, _text(stat, _value(stat, trials)), stat.hint])
    return out


def _by_third(trials: List[Row], rule, spec) -> Optional[dict]:
    """Completed (and correct) in the first, middle and last third of the run: did he slow down or improve?"""
    n = len(trials)
    if n < MIN_FOR_THIRDS:
        return None
    cuts = [0, round(n / 3), round(2 * n / 3), n]
    parts = [trials[cuts[i]:cuts[i + 1]] for i in range(3)]
    out = {"completed": [pct(sum(is_complete(r, spec) for r in p),
                             sum(r.get("outcome") not in ABORTED for r in p)) for p in parts]}
    if rule:
        scored = [[r for r in p if r.get("outcome") in COMPLETE and rule.counted(r)] for p in parts]
        if any(scored):
            out["correct"] = [pct(sum(1 for r in s if rule.hit(r)), len(s)) for s in scored]
    return out


# ---------------------------------------------------------------- sessions.csv
def session_columns(experiment: str, own_only: bool = False) -> Dict[str, str]:
    """The run's numbers as sessions.csv columns: {column: what it means}. `own_only`: the task's own."""
    spec = tasks.BY_KEY.get(experiment)
    out = {} if own_only else dict(SESSION_NUMBERS)
    for stat in (spec.stats if spec else ()):
        if stat.column:
            unit = "%" if isinstance(stat, Fraction) else stat.unit
            take = getattr(stat, "take", 0)
            which = (f", the run's first {take}" if take > 0 else f", the run's last {-take}") if take else ""
            out[stat.column] = stat.hint[0].lower() + stat.hint[1:] + which + (f" [{unit}]" if unit else "")
    return out


def session_fields(rows: Sequence[dict], experiment: str) -> dict:
    """The run's sessions.csv columns (session_columns), from its trials.csv rows."""
    n = numbers(rows, experiment)
    if n is None:
        return {}
    spec = tasks.BY_KEY.get(experiment)
    trials = his_trials(as_csv(rows), spec)
    correct = n["correct"]
    out = {
        "n_monkey_trials": n["trials"], "n_stops": n["stops"], "n_probes": n["probes"], "n_aborted": n["aborted"],
        "n_completed": n["completed"],
        "pct_completed": round(100.0 * n["completed"] / n["counted"], 1) if n["counted"] else "",
        "n_scored": correct["of"] if correct else "",
        "pct_right": round(100.0 * correct["n"] / correct["of"], 1) if correct else "",
        "median_latency_s": "" if n["latency_s"] is None else round(n["latency_s"], 3),
        "n_no_response": n["misses"]["no response"], "n_early_touch": n["misses"]["early touch"],
        "n_wrong_end": sum(r.get("outcome") == "reach_wrong" for r in trials),
    }
    for stat in (spec.stats if spec else ()):
        if stat.column:
            out[stat.column] = _column(stat, _value(stat, trials))
    return out

"""The end-of-run summary: how the monkey did over the WHOLE run, for the session notes.

While a run goes, the Run view shows the last 20 trials (how he is doing now). Once it has ended, it shows
this instead: every trial of the run, as counts and percentages to write down, and one line of text
(`notes`) to paste into the notes. Computed from the run's trials.csv rows (outcome_tables.py).

    Completed  trials that ended in a response (a reach, a choice, the apple pulled, all zones found, the
               session finished), right or wrong, over all trials. Stop and Pause are the operator's, not
               his, and are left out; a Foraging probe has no response to complete and is left out too
               (flagged probe = 1, or, in older records, known only by its probe_end outcome), whatever
               it ended with: an older probe cut short by the search limit ended in response_timeout.
               Aborted trials (go cue failed, safety trip) count as aborted whether or not they were probes.
    Correct    only where the task has a right answer: of the completed trials of that kind, those he got
               right (Cued Reaches cued on a rail: the first end reached; Cued Reaches Free, cued: the
               reach in the cued direction; Color Rule: the end the colour means; N-Choice: a best
               direction, as there is no wrong one).

No ROS here; tested in sinthlab_bringup/test/test_run_summary.py.
"""
from __future__ import annotations

import datetime as dt
from typing import Dict, List, Optional, Sequence

OPERATOR = ("stop_requested", "paused")
# A response, right or wrong. Matches outcome_tables.SUCCESS, plus a reach to the wrong end. ("snap" and
# "timeout" are the archived tasks' outcomes, archive/legacy_tasks/: old runs still list them.)
COMPLETE = ("snap", "goal", "reach", "reach_wrong", "choice", "choice_unrewarded", "forage_done", "session_end")
NO_RESPONSE = ("response_timeout", "timeout")
ABORTED = ("go_cue_failed", "safety_trip", "smartpad_mismatch")
CENTRE_OUT = ("move_horizontal", "move_vertical", "move_rails")
CUED_RAIL_MODES = ("cued", "retry")                # restricted cued has only one end open: no wrong answer
MIN_FOR_THIRDS = 12


def _num(v) -> Optional[float]:
    try:
        return None if v in ("", None) else float(v)
    except (TypeError, ValueError):
        return None


def _median(xs: Sequence[Optional[float]]) -> Optional[float]:
    v = sorted(x for x in xs if x is not None)
    if not v:
        return None
    m = len(v) // 2
    return v[m] if len(v) % 2 else (v[m - 1] + v[m]) / 2


def _pct(n: int, d: int) -> Optional[int]:
    return round(100.0 * n / d) if d else None


def _frac(n: int, d: int) -> str:
    return f"{n}/{d} ({_pct(n, d)}%)" if d else "–"


def _part(n: int, d: int):
    """A fraction in `details`: {"n", "of"} (the dashboard shows "28% 5/18"), or "–" with nothing to count."""
    return {"n": n, "of": d} if d else "–"


def _text(v) -> str:
    return _frac(v["n"], v["of"]) if isinstance(v, dict) else str(v)


def _secs(x: Optional[float]) -> str:
    if x is None:
        return "–"
    return f"{round(x)} s" if x >= 100 else f"{x:.1f} s"


def _mins(sec: Optional[float]) -> str:
    if sec is None:
        return ""
    m = round(sec / 60)
    return f"{m // 60} h {m % 60:02d} min" if m >= 60 else f"{m} min"


def _is_probe(r: dict) -> bool:
    """A Foraging probe: no rewards, nothing to complete. Older rows have no probe column: probe_end."""
    return r.get("probe") == "1" or r.get("outcome") == "probe_end"


def _thirds(rows: List[dict]) -> List[List[dict]]:
    n = len(rows)
    cuts = [0, round(n / 3), round(2 * n / 3), n]
    return [rows[cuts[i]:cuts[i + 1]] for i in range(3)]


def _correct_rule(experiment: str):
    """(label, hint, is this trial scored?, was it right?) for a task with a right answer, else None."""
    if experiment in CENTRE_OUT:
        return ("Correct", "Cued trials: the first end he reached was the cued end, of the cued trials he completed",
                lambda r: r.get("paradigm") in CUED_RAIL_MODES and r.get("first_correct") in ("0", "1"),
                lambda r: r.get("first_correct") == "1")
    if experiment == "colour_rule":
        return ("Correct", "The end the colour means, of the choices he made",
                lambda r: r.get("correct") in ("0", "1"), lambda r: r.get("correct") == "1")
    if experiment == "move_free":
        return ("Correct", "Cued trials: a reach in the cued direction, of the cued reaches he made",
                lambda r: r.get("paradigm") == "cued" and r.get("correct") in ("0", "1"),
                lambda r: r.get("correct") == "1")
    if experiment == "chained_reach":
        return ("Goal", "Trials that reached the goal, of those that ended at the goal, a wrong arm or a wrong leg",
                lambda r: r.get("correct") in ("0", "1"), lambda r: r.get("correct") == "1")
    if experiment == "n_choice":
        return ("Chose best", "A direction with the highest reward probability, of the choices he made",
                lambda r: r.get("chose_best") in ("0", "1"), lambda r: r.get("chose_best") == "1")
    return None


def _details(experiment: str, rows: List[dict]) -> List[list]:
    """The task's own whole-run numbers: [label, value, hint]; a value is text or a fraction (_part)."""
    out: List[list] = []
    if experiment in CENTRE_OUT:
        own = {"move_horizontal": "horizontal", "move_vertical": "vertical"}.get(experiment)
        reached = [r for r in rows if r.get("chosen_end")]
        rails = list(dict.fromkeys((own or r.get("rail") or "horizontal") for r in reached))
        for rail in rails:
            on = [r for r in reached if (own or r.get("rail") or "horizontal") == rail]
            end = "left" if rail == "horizontal" else "up"
            label = f"{end.capitalize()} reaches" + (f" · {rail}" if len(rails) > 1 else "")
            out.append([label, _part(sum(r["chosen_end"] == end for r in on), len(on)),
                        "Side bias: reaches that went to this end, of all reaches"])
    elif experiment == "colour_rule":
        chosen = [r for r in rows if r.get("correct") in ("0", "1")]
        blocks: Dict[str, int] = {}
        for r in chosen:
            if r.get("block"):
                blocks[r["block"]] = blocks.get(r["block"], 0) + 1
        last = max((int(r["block"]) for r in rows if str(r.get("block") or "").isdigit()), default=0)
        done = [n for b, n in blocks.items() if b.isdigit() and int(b) < last]
        out.append(["Reversals", str(sum(r.get("reversal") == "1" for r in rows)), "Rule reversals reached"])
        out.append(["Choices to criterion", f"{sum(done) / len(done):.0f}" if done else "–",
                    "Mean choices per completed block"])
    elif experiment == "n_choice":
        chosen = [r for r in rows if r.get("choice")]
        out.append(["Rewarded", _part(sum(r.get("rewarded") == "1" for r in chosen), len(chosen)),
                    "Choices that paid, of all choices"])
        switches = sum(a["choice"] != b["choice"] for a, b in zip(chosen, chosen[1:]))
        out.append(["Switched", _part(switches, max(0, len(chosen) - 1)),
                    "Choices of a different direction from the one before"])
    elif experiment == "move_free":
        reached = [r for r in rows if r.get("paradigm") == "cued" and r.get("correct") in ("0", "1")]
        perturbed = [r for r in reached if r.get("perturbed") == "1"]
        if perturbed:
            standard = [r for r in reached if r.get("perturbed") != "1"]
            ok = lambda rs: _part(sum(r["correct"] == "1" for r in rs), len(rs))   # noqa: E731
            out.append(["Correct · standard", ok(standard), "Cued reaches with no jump or bump"])
            out.append(["Correct · perturbed", ok(perturbed), "Cued reaches with a jump or bump"])
        out.append(["Grip time", _secs(_median([_num(r.get("grip_s")) for r in rows])),
                    "Median, from the go cue to the grip"])
    elif experiment == "chained_reach":
        past = [r for r in rows if r.get("corner") in ("0", "1")]
        out.append(["Corner reached", _part(sum(r["corner"] == "1" for r in past), len(past)),
                    "Trials that got round to the second cue, of those past the go cue"])
        out.append(["Time to goal", _secs(_median([_num(r.get("end_s")) for r in rows if r.get("correct") == "1"])),
                    "Median, from the go cue to the goal"])
    elif experiment == "forage":
        searched = [r for r in rows if r.get("all_found") in ("0", "1")]
        found = sum(int(_num(r.get("n_found")) or 0) for r in searched)
        zones = sum(int(_num(r.get("n_zones")) or 0) for r in searched)
        out.append(["Zones found", _part(found, zones), "Zones found, of all zones, over the searches"])
        times = [_num(r.get("t_all_s")) for r in searched if _num(r.get("t_all_s")) is not None]
        if times:
            out.append(["Time to all · first 3", _secs(_median(times[:3])), "Median time to find every zone"])
            out.append(["Time to all · last 3", _secs(_median(times[-3:])), "Median time to find every zone"])
    elif experiment in ("free_move", "reach_map"):
        moves = sum(int(_num(r.get("n_movements")) or 0) for r in rows)
        long = sum(int(_num(r.get("n_long_moves")) or 0) for r in rows)
        out.append(["Long moves", f"{long}/{moves}" if moves else "–", "Rewarded movements, of all movements"])
        longest = max((x for x in (_num(r.get("max_length_m")) for r in rows) if x is not None), default=None)
        out.append(["Longest move", f"{longest * 100:.0f} cm" if longest else "–", ""])
    return out


def summarize(rows: Sequence[dict], experiment: str, label: str = "",
              paradigm_labels: Optional[Dict[str, str]] = None) -> Optional[dict]:
    """The whole run, from its trials.csv rows (in trial order); None with no trials.
    `label` is the task's name and `paradigm_labels` maps a paradigm (tab key or name) to its tab's label."""
    if not rows:
        return None
    rows = [{k: "" if v is None else str(v) for k, v in r.items()} for r in rows]   # as read from the CSV
    stops = [r for r in rows if r.get("outcome") in OPERATOR]
    ran = [r for r in rows if r.get("outcome") not in OPERATOR]
    probes = [r for r in ran if _is_probe(r)]
    trials = [r for r in ran if not _is_probe(r)]
    done = [r for r in trials if r.get("outcome") in COMPLETE]
    rule = _correct_rule(experiment)
    scored = [r for r in done if rule[2](r)] if rule else []
    right = [r for r in scored if rule[3](r)] if rule else []

    # Completed (and correct) in the first, middle and last third: did he slow down or improve?
    by_third = None
    if len(trials) >= MIN_FOR_THIRDS:
        parts = _thirds(trials)
        by_third = {"completed": [_pct(sum(r.get("outcome") in COMPLETE for r in p), len(p)) for p in parts]}
        if scored:
            sc = [[r for r in p if r.get("outcome") in COMPLETE and rule[2](r)] for p in parts]
            by_third["correct"] = [_pct(sum(rule[3](r) for r in s), len(s)) for s in sc]

    labels = {str(k).lower(): v for k, v in (paradigm_labels or {}).items()}
    labels.update({str(v).lower(): v for v in (paradigm_labels or {}).values()})
    modes = [labels.get(p.lower(), p) for p in dict.fromkeys(r.get("paradigm") for r in rows) if p]

    starts = [x for x in (_num(r.get("t_start")) for r in rows) if x is not None]
    ends = [x for x in (_num(r.get("t_end")) for r in rows) if x is not None]
    t0 = min(starts) if starts else None
    duration = (max(ends) - t0) if t0 is not None and ends else None
    latency = _median([_num(r.get("outcome_latency_s")) for r in done])
    count = lambda outs: sum(r.get("outcome") in outs for r in trials)   # noqa: E731
    misses = {"no response": count(NO_RESPONSE), "early touch": count(("early_touch",)),
              "wrong end": count(("reach_wrong",)) if experiment in CENTRE_OUT else 0,
              "aborted": sum(r.get("outcome") in ABORTED for r in ran)}   # a probe can abort too (go cue, safety)
    details = _details(experiment, trials)

    out = {
        "trials": len(trials), "stops": len(stops), "probes": len(probes), "completed": len(done),
        "correct": {"n": len(right), "of": len(scored), "label": rule[0], "hint": rule[1]} if rule and scored else None,
        "by_third": by_third, "latency_s": latency, "duration_s": duration, "modes": modes,
        "subject": next((r["subject"] for r in rows if r.get("subject")), ""),
        "details": details,
    }

    # One line for the notes (the dashboard adds the juice, from its valve calibration).
    mode_text = ", ".join(modes)
    notes = [f"{label} ({mode_text})" if label and modes else label or mode_text]
    if out["subject"]:
        notes.append(out["subject"])
    if t0 is not None:
        notes.append(dt.datetime.fromtimestamp(t0).strftime("%Y-%m-%d %H:%M"))
    if duration is not None:
        notes.append(_mins(duration))
    notes.append(f"{len(trials)} trials" + (f" and {len(probes)} probe{'s' if len(probes) != 1 else ''}" if probes else ""))
    notes.append(f"completed {_frac(len(done), len(trials))}")
    if out["correct"]:
        notes.append(f"{rule[0].lower()} {_frac(len(right), len(scored))}")
    if by_third:
        notes.append("completed by third " + "/".join("–" if p is None else str(p) for p in by_third["completed"]) + "%")
    notes += [f"{k} {n}" for k, n in misses.items() if n]
    notes += [f"{d[0].lower()} {_text(d[1])}" for d in details if d[1] != "–"]
    if latency is not None:
        notes.append(f"median time to outcome {_secs(latency)}")
    if stops:
        notes.append(f"{len(stops)} stopped or paused")
    out["notes"] = [n for n in notes if n]
    return out

#!/usr/bin/env python3
"""Check a recorded trial before you analyse it.

Same idea as end_effector_design/check_layout.py does for the CAD: the things that quietly ruin a
dataset are cheap to test and expensive to discover months later. Run this on a finished trial and
it either says the file is sound or says exactly what is wrong with it.

    python3 validate_recording.py                     # newest trial in this folder
    python3 validate_recording.py --all               # every trial
    python3 validate_recording.py --file robot_trajectory_20260922_160000.csv

Exit code 0 if every trial passed, 1 otherwise -- so it can gate a batch analysis.

What it checks:
  SCHEMA     the column set matches what the experiment should write
  RATE       samples arrive at the FRI rate with no gaps
  CLOCK      the cabinet timestamp advances monotonically, in step with the sample count
  FRI HEALTH session COMMANDING_ACTIVE, safety NORMAL_OPERATION, drives ACTIVE for the WHOLE trial
  EVENTS     the tokens the experiment should emit are present, once, and in order
  SIDECAR    present, matching experiment, clocks captured at both ends

What each task marks (its outcomes, the cues before the go, the plan its sidecar records) is declared in its file in
sinthlab_bringup/helpers/tasks/ (TaskSpec), which this reads; the archived tasks' are listed here.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "sinthlab_bringup"))
# What each task marks and records: its file in sinthlab_bringup/helpers/tasks/ (TaskSpec).
from sinthlab_bringup.helpers import tasks  # noqa: E402
from sinthlab_bringup.helpers.rail_shapes import TRACKED_SHAPES  # noqa: E402
from sinthlab_bringup.helpers.tasks.base import COMMON_OUTCOMES, PRE_CUE_OUTCOMES, STEPS_BEFORE  # noqa: E402

CORE = (["t", "t_wall", "t_ros", "fri_s", "fri_ns"]
        + ["x", "y", "z", "qx", "qy", "qz", "qw"]
        + [f"meas_A{i}" for i in range(1, 8)] + [f"cmd_A{i}" for i in range(1, 8)]
        + [f"ext_A{i}" for i in range(1, 8)]
        + ["tracking", "session", "quality", "safety", "drive", "control", "event", "event_arg"])

# The archived tasks (archive/legacy_tasks/), for older recordings. "perturb" = apple pluck in the perturb paradigm
# (see validate()).
EXTRA = {"apple_pluck": ["disp_m"], "perturb": ["disp_m"], "perturb_bump": ["disp_m"], "restricted_plane": ["disp_m"],
         "maze": ["rel_a", "rel_b", "corridor", "off_rail", "rail_dist", "rail_nearest"]}
LEGACY_ADMITTANCE = ("restricted_move_horizontal", "restricted_move_vertical")
# The free-move node's tasks (every dashboard task, and two archived ones): the admittance's equilibrium offset and
# hand force (AdmittanceMoveAction.record_extra_header).
_ADMITTANCE = ["eq_dx", "eq_dy", "eq_dz", "f_adm_x", "f_adm_y", "f_adm_z"]
ADMITTANCE_TASKS = tuple(t.key for t in tasks.TASKS) + LEGACY_ADMITTANCE
EXTRA.update({k: _ADMITTANCE for k in ADMITTANCE_TASKS})
# On a tracked shape (the generated maze, Chained Reaches' felt tracks: rail_shapes.TRACKED_SHAPES), also the path
# the equilibrium is on (0 = the route, k = dead end k) and how far along it [m]; blank when free.
TRACK = ["maze_path", "maze_s"]
# The apple's force sensor and the haptic strength (helpers/end_effector.RECORD_HEADER): four more columns, last,
# in a run that streamed the sensor (end_effector.fsr_rate_hz > 0: every task's YAML).
FSR = ["fsr_raw", "fsr_t_ms", "fsr_age_ms", "haptic_pct"]


def sensor_columns(meta, head=()):
    """FSR if the run streamed the force sensor, else none: by the sidecar's end_effector.fsr_rate_hz. A sidecar
    without that parameter (a recording from before the sensor, or no parameters at all): by whether the file ends
    with them."""
    rate = ((meta or {}).get("params") or {}).get("end_effector.fsr_rate_hz")
    if rate is None:
        return list(FSR) if list(head[-len(FSR):]) == FSR else []
    try:
        return list(FSR) if float(rate) > 0 else []
    except (TypeError, ValueError):
        return []


def expected_columns(exp, meta):
    """The columns the experiment writes beyond CORE, or None for an unknown experiment. A free-move task writes
    TRACK when it ran on a tracked shape (free_move.rail_axis, from the sidecar's parameters, else the task's YAML)."""
    if exp not in EXTRA:
        return None
    if exp not in ADMITTANCE_TASKS:
        return EXTRA[exp]
    axis = ((meta or {}).get("params") or {}).get("free_move.rail_axis")
    if axis is None and exp in tasks.BY_KEY:
        axis = _yaml_rail_axis(exp)
    return EXTRA[exp] + (TRACK if str(axis) in TRACKED_SHAPES else [])


def _yaml_rail_axis(exp):
    try:
        import yaml
        with open(os.path.join(HERE, "..", "sinthlab_bringup", "config", tasks.BY_KEY[exp].params_yaml)) as f:
            doc = yaml.safe_load(f)
        return next(iter(doc.values()))["ros__parameters"]["free_move"]["rail_axis"]
    except Exception:
        return None

# Tokens that must appear exactly once, in this order. Anything not listed (checkpoint, the three
# maze endings, restricted plane's snap or safety_trip) is optional or repeatable.
ORDER = {
    "apple_pluck": ["trial_start", "at_start", "quiet_end", "cue_go", "armed", "snap",
                    "trial_end", "cue_snap", "freeze", "recover_start"],
    "perturb": ["trial_start", "at_start", "quiet_end", "cue_go", "perturb_delay_start",
                "perturb_applied", "armed", "snap", "trial_end", "cue_snap", "freeze",
                "recover_start"],
    # perturb_bump: the rest depends on the grasp -- see BUMP_GRASPED below.
    "perturb_bump": ["trial_start", "at_start", "quiet_end", "cue_go", "grasp_wait", "trial_end",
                     "recover_start"],
    "restricted_plane": ["trial_start", "at_start", "cue_go", "armed", "trial_end", "recover_start"],
    "maze": ["trial_start", "at_start", "fixture_active", "cue_go", "maze_armed", "trial_end"],
}
MAZE_ENDINGS = ("goal", "response_timeout", "timeout", "safety_trip")   # "timeout": older maze files
# A perturb_bump trial either times out waiting for the grasp, or runs these, in order.
BUMP_GRASPED = ["grasp", "perturb_delay_start", "perturb_applied", "armed", "snap", "cue_snap", "freeze"]


# Tokens that end a trial during the snatch's hold, before the arm leaves (`snatch` then never comes).
SNATCH_ABORTS = ("safety_trip", "stop_requested", "paused", "arm_lost")


def snatch_or_release(tokens, got):
    """Apple pluck after the snap: the snatch, `snatch_wait` (the hold), then `snatch` -- unless the trial
    was ended during the hold (a safety trip, Stop or Pause after `snatch_wait`). Recordings from before
    2026-12-04 may have the release (`freeze`) instead, when it was an option. Expect whichever the trial ran."""
    if "snatch_wait" not in got:
        return list(tokens)
    after = got[got.index("snatch_wait") + 1:]
    aborted = any(t in SNATCH_ABORTS for t in after)
    out = []
    for t in tokens:
        out += (["snatch_wait"] if aborted else ["snatch_wait", "snatch"]) if t == "freeze" else [t]
    return out


HEALTHY = {"session": (4, "COMMANDING_ACTIVE"), "safety": (0, "NORMAL_OPERATION"),
           "drive": (2, "ACTIVE")}


class Report:
    def __init__(self, name):
        self.name, self.bad = name, []

    def check(self, ok, msg):
        print(f"  {'OK  ' if ok else 'FAIL'} {msg}")
        if not ok:
            self.bad.append(msg)

    def note(self, msg):
        print(f"  ---- {msg}")


def read(path):
    with open(path) as f:
        rows = list(csv.reader(f))
    return [h.strip() for h in rows[0]], rows[1:]


def col(head, body, name, cast=float):
    i = head.index(name)
    out = []
    for r in body:
        try:
            out.append(cast(r[i]))
        except (ValueError, IndexError):
            out.append(None)
    return out


def _filled(v):
    return v is not None and v != "" and v != [] and v != {}


def check_admittance_events(report, exp, got, meta):
    """Validate a saved trial that reached park, against what its task declares (helpers/tasks/: outcomes, cues,
    plan). A pre-cue abort has a shorter sequence."""
    spec = tasks.BY_KEY.get(exp)
    endings = set(COMMON_OUTCOMES) | {o for t in tasks.TASKS for o in t.outcomes}
    outcomes = [event for event in got if event in endings]
    report.check(len(outcomes) == 1, f"one trial outcome (found {outcomes})")
    # An archived task (no TaskSpec): a session's end or a reach.
    allowed = COMMON_OUTCOMES + (spec.outcomes if spec else ("session_end", "reach", "reach_wrong"))
    report.check(all(event in allowed for event in outcomes), f"outcome is valid for {exp}")
    required = list(STEPS_BEFORE[:3])                     # trial_start, at_start, fixture_active
    if not any(event in PRE_CUE_OUTCOMES for event in outcomes):
        cues = list(spec.cues) if spec else []
        # The cues are marked at the end of the quiet window, before the go cue. Older colour-rule recordings
        # marked cue_go before presenting the cue colour.
        if "cue_colour" in cues and "cue_colour" in got and "cue_go" in got and got.index("cue_colour") > got.index("cue_go"):
            required.extend(["cue_go"] + cues)
        else:
            required.extend(cues + ["cue_go"])
        required.append("armed")
        if spec and spec.plan:
            plan = (meta or {}).get(spec.plan)
            report.check(isinstance(plan, dict) and all(_filled(plan.get(f)) for f in spec.plan_fields),
                         f"the trial's plan recorded ({spec.plan}: {', '.join(spec.plan_fields)})")
    required.extend(outcomes)
    required.append("trial_end")
    for event in required:
        report.check(got.count(event) == 1, f"{event} occurs exactly once")
    positions = [got.index(event) for event in required if event in got]
    report.check(positions == sorted(positions), "trial events are in order")


def validate(path) -> bool:
    r = Report(os.path.basename(path))
    rel = os.path.relpath(path, HERE)
    print(f"\n=== {rel} ===")
    head, body = read(path)
    meta_path = path[:-4] + ".meta.json"
    meta = None
    if os.path.exists(meta_path):
        try:
            meta = json.load(open(meta_path))
        except Exception as exc:
            print(f"  FAIL sidecar unreadable: {exc}")
            return False

    if meta is None:
        if "rel_a" in head and "t" not in head:
            r.note("fixture-recorder file (time + position, no sidecar); only the basic checks apply")
            r.check(len(body) > 10, f"{len(body)} samples")
            return not r.bad
        r.check(False, "no .meta.json sidecar beside the CSV")
        exp = None
    else:
        exp = meta.get("experiment")
        # Apple pluck trials in the perturb / perturb_bump paradigms are checked against those
        # paradigms' events ("perturb" is also the experiment name older perturb recordings carry).
        if exp == "apple_pluck" and meta.get("paradigm") in ("perturb", "perturb_bump"):
            exp = meta["paradigm"]

    # ---- SCHEMA ----
    print("\n [SCHEMA]")
    extra = expected_columns(exp, meta)
    if extra is not None:
        want = CORE + extra + sensor_columns(meta, head)
        r.check(head == want,
                f"{len(head)} columns match the {exp} schema ({len(want)} expected)")
        if head != want:
            miss, extra = set(want) - set(head), set(head) - set(want)
            if miss:
                r.note(f"missing: {sorted(miss)}")
            if extra:
                r.note(f"unexpected: {sorted(extra)}")
    else:
        r.check(False, f"unknown experiment {exp!r}; cannot check the schema")
    r.check(len(body) > 10, f"{len(body)} samples recorded")
    if len(body) <= 10:
        return not r.bad

    # ---- RATE ----
    print("\n [RATE]")
    t = [v for v in col(head, body, "t") if v is not None]
    span = t[-1] - t[0]
    hz = (len(t) - 1) / span if span > 0 else 0
    dts = sorted(b - a for a, b in zip(t, t[1:]))
    med = dts[len(dts) // 2]
    p99 = dts[int(0.99 * (len(dts) - 1))]
    r.note(f"{len(t)} samples over {span:.1f} s -> {hz:.1f} Hz; dt median {med*1000:.2f} ms, "
           f"p99 {p99*1000:.2f} ms, worst {dts[-1]*1000:.2f} ms")
    nominal = (meta or {}).get("fri", {}).get("sample_time_s") or 0.01
    r.check(abs(med - nominal) < 0.2 * nominal,
            f"median interval within 20% of the {nominal*1000:.0f} ms FRI period")
    gaps = [d for d in dts if d > 3 * nominal]
    r.check(not gaps, f"no gap longer than {3*nominal*1000:.0f} ms"
                      + (f" ({len(gaps)} found, worst {dts[-1]*1000:.0f} ms)" if gaps else ""))

    # ---- CLOCK ----
    print("\n [CLOCK]")
    fs = col(head, body, "fri_s", int)
    fns = col(head, body, "fri_ns", int)
    if all(v is not None for v in fs) and all(v is not None for v in fns):
        fri = [s + n * 1e-9 for s, n in zip(fs, fns)]
        back = sum(1 for a, b in zip(fri, fri[1:]) if b < a)
        r.check(back == 0, f"cabinet timestamp never goes backwards ({back} inversions)")
        drift = (fri[-1] - fri[0]) - span
        r.check(abs(drift) < 0.05 * max(span, 1.0),
                f"cabinet elapsed {fri[-1]-fri[0]:.2f} s vs wall {span:.2f} s "
                f"(differ by {drift*1000:+.0f} ms)")
        r.check(len({n % 1_000_000_000 for n in fns}) > 1,
                "fri_ns varies (a constant value means 1-second resolution)")
    else:
        r.check(False, "fri_s / fri_ns not parseable")

    # ---- FRI HEALTH ----
    print("\n [FRI HEALTH]")
    for name, (good, label) in HEALTHY.items():
        vals = col(head, body, name, int)
        bad = sum(1 for v in vals if v != good)
        r.check(bad == 0, f"{name} == {good} ({label}) for the whole trial"
                          + (f" -- {bad} samples ({100*bad/len(vals):.1f}%) were not" if bad else ""))

    # ---- EVENTS ----
    print("\n [EVENTS]")
    stopped = bool(meta) and any(e.get("event") in ("stop_requested", "paused") for e in meta.get("events", []))
    if meta and (meta.get("partial") or stopped):
        # The trial did not run to its natural end: Ctrl-C, a crash (`partial` -- it never reached
        # stop_and_save), or the dashboard's Stop (`stop_requested` -- it ended at park and was
        # saved). The data up to that point is real and the checks above still apply -- but demanding
        # the full event sequence from it would just be reporting the interruption ten times over.
        got_p = ([e["event"] for e in meta.get("events", [])]
                 or [row[head.index("event")].strip() for row in body if row[head.index("event")].strip()])
        r.note(f"{len(got_p)} events: {', '.join(got_p) if got_p else '(none)'}")
        if meta.get("partial"):
            r.note("TRIAL INCOMPLETE (sidecar says partial) -- it stopped after the last event above.")
        else:
            if exp in ADMITTANCE_TASKS:
                for event in ("trial_start", "trial_end"):
                    r.check(got_p.count(event) == 1, f"saved stopped trial has one {event}")
            how = "paused (Pause)" if "paused" in got_p else "STOPPED (Stop) at stop_requested"
            r.note(f"TRIAL {how} -- the arm then parked and the trial was saved.")
        r.note("Everything before that point is valid; event-sequence checks are skipped.")
        print(f"\n  RESULT: {'PASS (partial)' if not r.bad else str(len(r.bad)) + ' PROBLEM(S)'}")
        return not r.bad
    # The sidecar event log is authoritative: it has every mark() with the moment it happened.
    # The CSV cell is the same information collapsed onto the 10 ms sample grid -- several events
    # can share one row (joined with "|"), so read it only when there is no sidecar.
    if meta and meta.get("events"):
        seq = [(int(e.get("row", 0)), e["event"], e.get("arg")) for e in meta["events"]]
        src = "sidecar"
    else:
        ie, ia = head.index("event"), head.index("event_arg")
        seq = [(k, tok, row[ia].strip())
               for k, row in enumerate(body) if row[ie].strip()
               for tok in row[ie].strip().split("|")]
        src = "CSV column"
    got = [tok for _, tok, _ in seq]
    r.note(f"{len(seq)} events (from the {src}): {', '.join(got) if got else '(none)'}")
    if src == "sidecar" and "event" in head:
        ie2 = head.index("event")
        in_csv = {t for row in body if row[ie2].strip() for t in row[ie2].strip().split("|")}
        dropped = [t for t in got if t not in in_csv]
        if dropped:
            r.note(f"the CSV column is missing {len(dropped)}: {', '.join(dropped)}")
            r.note("  -> written by a recorder that kept only ONE event per sample. The sidecar is")
            r.note("     complete, so the trial is fine; newer files join them with '|' in the cell.")
    if exp in ADMITTANCE_TASKS:
        check_admittance_events(r, exp, got, meta)
    order = ORDER.get(exp, [])
    if "early_touch" in got:
        # The quiet window was broken (actions/quiet_gate.py): the trial ends there, without reward.
        r.note("ended by an early touch before arming (no reward)")
        order = [t for t in ("trial_start", "at_start", "early_touch", "trial_end") if t in order + ["early_touch"]]
    timed_out = "response_timeout" in got
    if timed_out and exp != "maze":
        # Nothing in response_timeout_sec after armed: the trial ends there, without reward.
        r.note("ended by the response time-out (no response in time, no reward)")
        order = [t for t in order if t not in ("snap", "cue_snap", "freeze")]
        order.insert(order.index("trial_end") if "trial_end" in order else len(order), "response_timeout")
    order = snatch_or_release(order, got)
    for tok in order:
        r.check(got.count(tok) == 1, f"'{tok}' appears exactly once (found {got.count(tok)})")
    # trial_end: at the outcome now, at park in recordings made before -- its place is not checked.
    idx = [got.index(tok) for tok in order if tok in got and tok != "trial_end"]
    r.check(idx == sorted(idx), "required events are in the expected order")
    if exp == "maze" and "early_touch" not in got:
        ends = [t for t in got if t in MAZE_ENDINGS]
        r.check(len(ends) == 1, f"exactly one ending (goal/timeout/safety_trip); found {ends}")
        r.note(f"{got.count('checkpoint')} checkpoint reward(s)")
    if exp in ("free_move", "reach_map") and "move_end" in got:
        # Long moves / New best (actions/long_move.py): every reward follows the end of a movement.
        paid_tokens = ("long_move", "new_best")
        ends, paid = got.count("move_end"), sum(got.count(t) for t in paid_tokens)
        r.check(paid <= ends, f"no more movement rewards ({paid}) than finished movements ({ends})")
        r.check(all(i > 0 and got[i - 1] == "move_end" for i, t in enumerate(got) if t in paid_tokens),
                "each movement reward (long_move / new_best) comes right after its move_end")
        r.note(f"movements: {ends}, {paid} rewarded")
    if exp == "forage" and "early_touch" not in got:
        # Foraging (actions/forage.py): each zone pays at most once per trial; all paid ends it (forage_done).
        plan = (meta or {}).get("forage") or {}
        paid = [a for _, t, a in seq if t == "zone"]
        r.check(len(paid) == len(set(map(str, paid))), f"each zone pays at most once ({paid})")
        if plan.get("probe"):
            r.check(not paid, "a probe trial pays nothing")
        if "forage_done" in got:
            r.check(len(paid) == len(plan.get("zones") or []), "forage_done only once every zone has paid")
        r.check(got.count("warm_on") - got.count("warm_off") in (0, 1), "warm_on / warm_off alternate")
        r.note(f"foraging: {len(paid)}/{len(plan.get('zones') or [])} zones"
               + (" (probe)" if plan.get("probe") else "") + f", {got.count('zone_revisit')} revisit(s)")
    if exp == "move_free" and "early_touch" not in got:
        # Cued Reaches, free (actions/free_reach.py): one reach per trial; a jump before the grip, a bump after it.
        outcome = [t for t in got if t in ("reach", "reach_wrong", "response_timeout", "safety_trip")]
        r.check(len(outcome) <= 1, f"at most one outcome (reach / reach_wrong / response_timeout / safety_trip); found {outcome}")
        for kind in ("jump", "bump"):
            if kind in got:
                r.check(got.count(kind) == 1, f"one {kind} at most")
                r.check(got.count(kind + "_end") == 1 and got.index(kind + "_end") > got.index(kind),
                        f"{kind}_end follows the {kind}")
        if "jump" in got and "grip" in got:
            r.check(got.index("jump") < got.index("grip"), "the jump comes before the grip")
        if "bump" in got and "grip" in got:
            r.check(got.index("grip") < got.index("bump"), "the bump comes after the grip")
        plan = (meta or {}).get("free_reach") or {}
        r.note(f"free reach: {plan.get('cue')} {plan.get('direction') or 'any'}"
               + (f", {plan['perturb']} at {plan.get('angle_deg')} deg" if plan.get("perturb") else "")
               + f", {outcome[0] if outcome else 'no outcome'}")
    if exp == "n_choice" and "early_touch" not in got:
        # N-choice (actions/n_choice.py): one choice per trial, paid or not, or none.
        outcome = [t for t in got if t in ("choice", "choice_unrewarded", "response_timeout", "safety_trip")]
        r.check(len(outcome) <= 1, f"at most one outcome (choice / choice_unrewarded / response_timeout / safety_trip); found {outcome}")
        arg = [a for _, t, a in seq if t in ("choice", "choice_unrewarded")]
        r.note(f"n-choice: {outcome[0] if outcome else 'no outcome'}" + (f" ({arg[0]})" if arg else ""))
    if exp in ("move_vertical", "move_horizontal", "move_rails", "colour_rule") and "target" in got:
        # Centre-out (actions/centre_out.py): one reach per trial -- to the goal, to the other end, or none.
        outcome = [t for t in got if t in ("reach", "reach_wrong", "response_timeout", "safety_trip")]
        r.check(len(outcome) <= 1, f"at most one outcome (reach / reach_wrong / response_timeout / safety_trip); found {outcome}")
        tgt = [a for _, t, a in seq if t == "target"]
        ends = [a for _, t, a in seq if t in ("reach", "reach_wrong")]
        if "cue_colour" in got:
            # The colour rule: one cue colour per trial, red or blue, before the target; and no closed end.
            cues = [a for _, t, a in seq if t == "cue_colour"]
            r.check(len(cues) == 1 and cues[0] in ("red", "blue"), f"one cue colour, red or blue (found {cues})")
            r.check("closed_end" not in got, "the colour rule keeps the whole rail open")
            if "reversal" in got:
                r.note(f"colour rule: reversal before this trial -> {[a for _, t, a in seq if t == 'reversal'][0]}")
        closed = [a for _, t, a in seq if t == "closed_end"]
        if closed:
            # One-direction trial with the other half of the rail closed: the closed end is not the goal,
            # and cannot be reached.
            r.check(len(closed) == 1 and (not tgt or closed[0] != tgt[0]),
                    f"one closed end, not the target (closed {closed}, target {tgt[0] if tgt else '?'})")
            r.check("reach_wrong" not in got, "no reach_wrong with the other half of the rail closed")
        r.note(f"centre-out: target {tgt[0] if tgt else '?'}" + (f" ({closed[0]} half closed)" if closed else "")
               + ", " + (f"{outcome[0]} at the {ends[0]} end" if ends else (outcome[0] if outcome else "no outcome")))
    if exp == "perturb_bump" and "early_touch" not in got:
        if "grasp_timeout" in got or ("response_timeout" in got and "grasp" not in got):   # grasp_timeout: older files
            r.check("grasp" not in got and "perturb_applied" not in got,
                    "no grasp within the timeout: no perturbation either")
        else:
            grasped = snatch_or_release([t for t in BUMP_GRASPED
                                         if not (timed_out and t in ("snap", "cue_snap", "freeze"))], got)
            for tok in grasped:
                r.check(got.count(tok) == 1, f"'{tok}' appears exactly once (found {got.count(tok)})")
            seq = [got.index(t) for t in grasped if t in got]
            r.check(seq == sorted(seq) and got.index("grasp_wait") < got.index("grasp") < got.index("recover_start"),
                    "grasp -> delay -> perturbation -> armed -> snap, in order")
    if exp in ("apple_pluck", "perturb", "perturb_bump") and "disp_m" in head:
        # NaN = monitor not measuring (before armed / after completion); v == v drops it.
        vals = [v for v in col(head, body, "disp_m") if v is not None and v == v]
        peak = max(vals) if vals else 0.0
        thr = (meta or {}).get("threshold_m")
        if thr:
            r.check(("snap" in got) == (peak >= float(thr)),
                    f"disp_m peak {peak*1000:.1f} mm vs threshold {float(thr)*1000:.0f} mm is "
                    f"consistent with snap {'present' if 'snap' in got else 'absent'}")
        else:
            r.note(f"disp_m peak {peak*1000:.1f} mm (no threshold_m in the sidecar to compare)")

    if exp in ("apple_pluck", "perturb") and "snap" in got and "armed" in got:
        ta = t[seq[got.index("armed")][0]]
        ts = t[seq[got.index("snap")][0]]
        r.check(ts > ta, f"reaction time snap - armed = {ts - ta:.3f} s")

    # ---- SIDECAR ----
    if meta:
        print("\n [SIDECAR]")
        cs = meta.get("clock_sync") or {}
        r.check(bool(cs.get("start")) and bool(cs.get("end")),
                "clock_sync captured at both trial start and end")
        for f in ("schema_version", "trial_index", "session_id"):
            r.check(meta.get(f) is not None, f"{f} present")
        if exp == "maze":
            g = meta.get("maze_geometry") or {}
            r.check(bool(g.get("corridors")),
                    "maze_geometry embedded (so the run plots against ITS rails, not today's)")
        if exp == "perturb":
            r.check(bool(meta.get("perturbation")), "perturbation recorded")

    print(f"\n  RESULT: {'PASS' if not r.bad else str(len(r.bad)) + ' PROBLEM(S)'}")
    return not r.bad


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", help="specific CSV (default: newest here)")
    ap.add_argument("--all", action="store_true", help="validate every trial in the folder")
    ap.add_argument("--folder", help="validate every trial in this run folder (one launch)")
    a = ap.parse_args()

    files = sorted(glob.glob(os.path.join(HERE, "robot_trajectory_*.csv"))
                   + glob.glob(os.path.join(HERE, "*", "robot_trajectory_*.csv")))
    if a.folder:
        folder = a.folder if os.path.isabs(a.folder) else os.path.join(HERE, a.folder)
        files = sorted(glob.glob(os.path.join(folder, "robot_trajectory_*.csv")))
    elif a.file:
        files = [a.file if os.path.isabs(a.file) else os.path.join(HERE, a.file)]
    elif not a.all:
        files = files[-1:] if files else []
    if not files:
        print("No trajectory CSV files found.")
        return 1

    results = [validate(f) for f in files]
    print(f"\n{'='*60}\n{sum(results)}/{len(results)} trial(s) passed")
    return 0 if all(results) else 1


if __name__ == "__main__":
    sys.exit(main())

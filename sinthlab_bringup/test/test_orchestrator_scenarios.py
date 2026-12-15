"""Every task's orchestrator, run end to end in the harness (orchestrator_harness.py): a reach, a time-out, an early
touch, a safety trip, Stop and Pause, plus a wrong choice on the tabs that have one.

Each run is checked twice:
- by what must hold whatever the code looks like (the outcome, the reward or none, the park move, the end state);
- against its reference file, test/golden/orchestrator/<config>.json: the trial's events, sidecar annotations,
  rewards and trials.csv row, the park moves, the ring and tones, and the reward pulses, exactly.

A change to the orchestrator that should not change what a trial does must leave the reference files as they are.
A change that should: regenerate them and read the diff before committing it:

    SINTHLAB_UPDATE_GOLDEN=1 python3 -m pytest -q sinthlab_bringup/test/test_orchestrator_scenarios.py
"""
import json
import os
from pathlib import Path

import numpy as np
import pytest

from orchestrator_harness import Run, plain
from sinthlab_bringup.helpers import rail_shapes
from sinthlab_bringup.helpers.outcome_tables import SUCCESS

GOLDEN = Path(__file__).resolve().parent / "golden" / "orchestrator"
UPDATE = os.environ.get("SINTHLAB_UPDATE_GOLDEN") == "1"
DIRS = {"right": np.array([0.0, 1.0, 0.0]), "left": np.array([0.0, -1.0, 0.0]),
        "up": np.array([0.0, 0.0, 1.0]), "down": np.array([0.0, 0.0, -1.0])}
FAR = 0.3               # a reach aims this far: past every rail's end, so the hand pushes until the outcome
EVERY = ("reach", "timeout", "early_touch", "safety", "stop", "pause")
SPRING = {"free_move.spring.enabled": True, "free_move.spring.stiffness_n_per_m": 50.0}

# config -> (task, parameter overrides, scenarios). The first config of a task is its YAML as shipped (its first
# tab); the others are its other tabs, run for a reach and, where he can be wrong, a wrong choice.
CONFIGS = {
    "move_horizontal": ("move_horizontal", {}, EVERY),
    "move_horizontal.cued": ("move_horizontal", {"centre_out.target": "cued"}, ("reach", "wrong")),
    "move_horizontal.retry": ("move_horizontal", {"centre_out.target": "retry"}, ("reach", "wrong")),
    # A wrong choice holds and snatches like any outcome, then waits wrong_timeout_sec at park (here 3 s).
    "move_horizontal.wrong_timeout": ("move_horizontal", {"centre_out.target": "cued", "wrong_timeout_sec": 3.0},
                                      ("wrong",)),
    "move_horizontal.restricted": ("move_horizontal", {"centre_out.target": "restricted"}, ("reach",)),
    "move_vertical": ("move_vertical", {}, EVERY),
    "move_rails": ("move_rails", {}, EVERY),
    "move_rails.vertical": ("move_rails", {"rails.axis": "vertical"}, ("reach",)),
    "colour_rule": ("colour_rule", {}, EVERY + ("wrong",)),
    "colour_rule.frontal": ("colour_rule", {"free_move.rail_axis": "frontal"}, ("reach", "wrong")),
    "move_free": ("move_free", {}, EVERY),
    "move_free.cued": ("move_free", {"free_reach.cue": "cued"}, ("reach", "wrong")),
    "chained_reach": ("chained_reach", {}, EVERY),
    "chained_reach.felt_t": ("chained_reach", {"chain.mode": "felt_t"}, ("reach", "wrong")),
    "chained_reach.free": ("chained_reach", {"chain.mode": "free"}, ("reach",)),
    "n_choice": ("n_choice", {}, EVERY),
    "n_choice.4": ("n_choice", {"free_move.ray_layout": "4"}, ("reach",)),
    "n_choice.4_rotated": ("n_choice", {"free_move.ray_layout": "4", "free_move.ray_rotated": True}, ("reach",)),
    "maze_gen": ("maze_gen", {}, EVERY),
    "forage": ("forage", {}, EVERY),
    "forage.3d": ("forage", {"free_move.rail_axis": "none"}, ("reach",)),
    # Two zones and a three-pulse reward: the second (last) zone is found while the first zone's burst still runs.
    # Its white ring and tone come at once and the trial ends; its pulses wait in the queue and play out at park.
    "forage.queued": ("forage", {"forage.n_zones": 2, "reward_pulse.count": 3}, ("reach",)),
    # Trial 1 is the first fade step (the 2026-12-07 rig case): the dim cue lights on the way in, before the zone pays.
    "forage.fading": ("forage", {"warm.shrink_trials": 0}, ("reach",)),
    # Free Move and the Reach Map run until Stop as shipped (session_sec 0): here a session of 6 s.
    "free_move": ("free_move", {"session_sec": 6.0}, EVERY),
    "free_move.each_move": ("free_move", {"session_sec": 6.0, "long_move.reward": "each_move"}, ("reach",)),
    "reach_map": ("reach_map", {"session_sec": 6.0}, EVERY),
    "reach_map.new_best": ("reach_map", {"session_sec": 6.0, "long_move.reward": "new_best"}, ("reach",)),
    # The elastic (free_move.spring.*), off in every config above: a reach against it, its record in the sidecar, and
    # the outcome's hold, Stop and the time-out with a spring that would bring the apple back. Soft springs: the
    # simulated hand pulls at most 12 N (orchestrator_harness.HAND_MAX_N), along the rail only on the cued tab (the
    # either-end hand pulls diagonally), and about 8 N along the maze (2 cm ahead on its 400 N/m spring).
    "move_horizontal.spring": ("move_horizontal", {**SPRING, "centre_out.target": "cued"}, ("reach", "stop")),
    "maze_gen.spring": ("maze_gen", {**SPRING, "free_move.spring.stiffness_n_per_m": 20.0,
                                     "free_move.spring.return_speed_mps": 0.05}, ("reach", "timeout")),
    "chained_reach.spring": ("chained_reach", {**SPRING, "free_move.spring.return_speed_mps": 0.05}, ("reach",)),
    # The rails' hard end (hard_end.*), cued by the ring: one end stiffer (50 N/m here: the hand's 12 N reaches it), a
    # reach and a wrong choice, each to whichever end the cue picks.
    "move_horizontal.hard_end": ("move_horizontal", {"centre_out.target": "cued", "hard_end.enabled": True,
                                                     "hard_end.stiffness_n_per_m": 50.0, "hard_end.first": "right",
                                                     "hard_end.cue": True}, ("reach", "wrong")),
    # Interleaved (Restricted cued): the schedule draws the direction and the difficulty, the other half closed.
    "move_horizontal.hard_interleaved": ("move_horizontal", {
        "centre_out.target": "restricted", "hard_end.enabled": True, "hard_end.stiffness_n_per_m": 50.0,
        "hard_end.schedule": "interleaved", "hard_end.hard_fraction": 0.75, "hard_end.cue": True}, ("reach",)),
}
# What a trial records about how far it got, at its outcome and at a time-out.
RESULT = {"move_free": "free_reach_result", "chained_reach": "chain_result", "maze_gen": "maze_result",
          "forage": "forage_result"}
CASES = [(c, s) for c, (_, _, scenarios) in CONFIGS.items() for s in scenarios]


# ---------------------------------------------------------------- the hand: where it pulls the apple, per task
def responding(run) -> bool:
    """After the go (armed), until the trial's end: the hand lets go as the trial ends."""
    return run.marked("armed") and not run.marked("trial_end")


def target_dir(run) -> np.ndarray:
    """The cued end or direction; for either end or any direction, diagonally (on a rail: up or right)."""
    return DIRS.get(run.arg("target"), np.array([0.0, 1.0, 1.0]) / np.sqrt(2))


def reach_hand(task):
    """The right response, task by task."""
    if task in ("move_horizontal", "move_vertical", "move_rails", "colour_rule", "move_free"):
        return lambda run: target_dir(run) * FAR if responding(run) else None
    if task == "n_choice":
        def ray(run):
            if not responding(run):
                return None
            get = lambda name: run.node.get_parameter(name).value   # noqa: E731
            deg = rail_shapes.layout_degs(get("free_move.ray_layout"), get("free_move.ray_rotated"))[0]
            return rail_shapes.frontal_dir(deg) * FAR
        return ray
    if task == "chained_reach":
        return chain_hand(wrong=False)
    if task == "maze_gen":
        return maze_hand
    if task == "forage":
        return forage_hand
    if task in ("free_move", "reach_map"):
        def moves(run):         # out 12 cm to the right, back, out again: long movements, then still
            if not responding(run):
                return None
            t = run.sim.t - run.when("armed")
            return None if t > 4.5 else DIRS["right"] * (0.12 if (t % 3.0) < 1.5 else 0.0)
        return moves
    raise KeyError(task)


def wrong_hand(task):
    """A wrong choice: the other end or direction (can correct: then the right one); Chained Reaches, the wrong
    second leg."""
    if task == "chained_reach":
        return chain_hand(wrong=True)

    def other(run):
        if not responding(run):
            return None
        u = target_dir(run)
        return u * FAR if run.marked("wrong_end") else -u * FAR
    return other


def chain_hand(wrong: bool):
    def hand(run):
        if not responding(run):
            return None
        rec = run.meta().get("chain") or {}
        leg = float(run.node.get_parameter("chain.leg_m").value)
        corner = DIRS[rec["first"]] * leg
        if not run.marked("corner"):
            return corner + DIRS[rec["first"]] * 0.004          # just past the corner: its cue lights
        second = DIRS[rec["second"]] * (-1.0 if wrong else 1.0)
        return corner + second * (leg + 0.05)
    return hand


def maze_hand(run):
    """Along the route, 2 cm ahead of the nearest point of it: the push picks the branch at each fork."""
    if not responding(run):
        return None
    pts = run.node.admittance.maze().route_pts()
    here = run.sim.offset()[1:3]
    i = int(np.argmin(np.linalg.norm(pts - here, axis=1)))
    ahead = np.cumsum(np.r_[0.0, np.linalg.norm(np.diff(pts[i:], axis=0), axis=1)])
    j = i + int(np.searchsorted(ahead, 0.02))
    goal = pts[min(j, len(pts) - 1)] if j < len(pts) else pts[-1] + (pts[-1] - pts[-2]) / max(
        np.linalg.norm(pts[-1] - pts[-2]), 1e-9) * 0.02
    return np.r_[0.0, goal]


def forage_hand(run):
    """To each zone in turn, staying in it until it pays."""
    if not responding(run):
        return None
    zones = (run.meta().get("forage") or {}).get("zones") or []
    k = sum(1 for e, _ in run.events() if e == "zone")
    return np.asarray(zones[min(k, len(zones) - 1)], dtype=float) if zones else None


def early_hand(run):
    """A push during the quiet window, after its baseline: the window is broken."""
    t = run.when("fixture_active")
    if t is None or run.marked("trial_end") or run.sim.t < t + 0.25:
        return None
    return np.array([0.0, 0.05, 0.05])


# ---------------------------------------------------------------- the scenarios
def play(monkeypatch, config: str, scenario: str) -> Run:
    task, overrides, _ = CONFIGS[config]
    if scenario == "timeout" and task in ("free_move", "reach_map"):   # the time-out before the session's end
        overrides = {**overrides, "response_timeout_sec": 4.0}
    run = Run(monkeypatch, task, overrides)
    hand = reach_hand(task)
    next_trial = lambda n: lambda: run.trial() >= n          # noqa: E731
    if scenario == "reach":
        run.sim.hand = hand
        run.run_until(next_trial(2), 120)
    elif scenario == "wrong":
        run.sim.hand = wrong_hand(task)
        run.run_until(next_trial(2), 120)
    elif scenario == "timeout":
        run.run_until(next_trial(2), 120)
    elif scenario == "early_touch":
        run.sim.hand = early_hand
        run.run_until(next_trial(2), 60)
    elif scenario == "safety":
        run.sim.hand = hand
        run.until_marked("armed")
        run.run_for(0.1)
        run.trip()
        run.run_until(next_trial(2), 60)
    elif scenario == "stop":
        run.sim.hand = hand
        run.until_marked("armed")
        run.run_for(0.1)
        run.stop()
        run.run_until(lambda: run.status().get("held"), 30)
        run.run_for(1.0)
    elif scenario == "pause":
        run.sim.hand = hand
        run.until_marked("armed")
        run.run_for(0.1)
        run.pause()
        run.run_until(lambda: run.status().get("held"), 30)
        run.run_for(2.0)
        run.resume()
        run.run_until(next_trial(3), 120)
    else:
        raise KeyError(scenario)
    return run


def outcome(rec, trial=1) -> str:
    return next(t["row"]["outcome"] for t in rec["trials"] if t["trial"] == trial)


def reward_pulses(rec, trial=1):
    t = next(t for t in rec["trials"] if t["trial"] == trial)
    return t["row"]["reward_pulses"]


def check_scenario(config: str, scenario: str, rec: dict) -> None:
    """What must hold, whatever the reference files say."""
    task = CONFIGS[config][0]
    out = outcome(rec)
    moves = [m[1:] for m in rec["moves"]]
    if scenario == "reach":
        assert out in SUCCESS or out == "choice_unrewarded", out
        if out != "choice_unrewarded":
            assert reward_pulses(rec) >= 1
        assert ["park", "retreat"] in moves                       # the snatch
    elif scenario == "wrong":
        if config.endswith(".retry"):
            assert out == "reach" and any(e[1] == "wrong_end" for e in rec["trials"][0]["events"])
        else:
            assert out == "reach_wrong", out
            assert reward_pulses(rec) == 0
    elif scenario == "timeout":
        assert out == "response_timeout", out
        assert reward_pulses(rec) == 0
        if task in RESULT:                                         # how far the trial got, as at an outcome
            assert RESULT[task] in rec["trials"][0]["annotations"], RESULT[task]
    elif scenario == "early_touch":
        assert out == "early_touch", out
        assert reward_pulses(rec) == 0
        assert any(c[1:] == ["tone", "early_touch"] for c in rec["cues"])
        penalty = rec["trials"][0]["row"]  # the park hold after it is longer by quiet_gate.penalty_sec
        holds = [m[1] for m in moves if m[0] == "park.hold"]
        assert holds[1] > holds[0], holds
        assert penalty["t_go"] == ""                               # no go cue
    elif scenario == "safety":
        assert out == "safety_trip", out
        assert reward_pulses(rec) == 0
        assert not any(e[1] == "snatch" for e in rec["trials"][0]["events"])
    elif scenario == "stop":
        assert out == "stop_requested", out
        assert rec["end"]["held"] and rec["end"]["phase"] == "stopped"
        assert [t["trial"] for t in rec["trials"]] == [1]
        assert rec["trials"][0]["saved"] is not None
    elif scenario == "pause":
        assert out == "paused", out
        assert not rec["end"]["held"]
        assert outcome(rec, 2) in SUCCESS or outcome(rec, 2) == "choice_unrewarded"
    for t in rec["trials"]:
        if t["saved"] is not None:
            assert [e[1] for e in t["events"]].count("trial_end") == 1, (task, t["trial"])


# ---------------------------------------------------------------- the reference files
def _dumps(x, indent=0) -> str:
    """JSON with short lists and objects on one line, so a diff shows what changed."""
    flat = json.dumps(x)
    if len(flat) + indent <= 110 or not isinstance(x, (dict, list)) or not x:
        return flat
    pad, inner = " " * indent, " " * (indent + 1)
    if isinstance(x, dict):
        items = [f"{inner}{json.dumps(k)}: {_dumps(v, indent + 1)}" for k, v in x.items()]
        return "{\n" + ",\n".join(items) + "\n" + pad + "}"
    return "[\n" + ",\n".join(inner + _dumps(v, indent + 1) for v in x) + "\n" + pad + "]"


def golden(config: str) -> Path:
    return GOLDEN / f"{config}.json"


@pytest.mark.parametrize("config,scenario", CASES, ids=[f"{c}-{s}" for c, s in CASES])
def test_a_trial_does_what_it_did(config, scenario, monkeypatch):
    run = play(monkeypatch, config, scenario)
    rec = plain(run.record())
    check_scenario(config, scenario, rec)
    errors = [line for line in run.sim.log if line[1] in ("error", "fatal")
              and not (scenario == "safety" and "SAFETY ABORT" in line[2])]
    assert not errors, errors
    path = golden(config)
    if UPDATE:
        path.parent.mkdir(parents=True, exist_ok=True)
        have = json.loads(path.read_text()) if path.exists() else {}
        have[scenario] = rec
        order = [s for s in CONFIGS[config][2] if s in have]
        path.write_text(_dumps({s: have[s] for s in order}) + "\n")
        return
    assert path.exists(), f"no reference file {path.name}: run with SINTHLAB_UPDATE_GOLDEN=1 (module doc)"
    want = json.loads(path.read_text()).get(scenario)
    assert want is not None, f"{path.name} has no {scenario}: run with SINTHLAB_UPDATE_GOLDEN=1 (module doc)"
    for key in want:
        assert rec[key] == want[key], f"{config} {scenario}: {key} differs from {path.name}"
    assert set(rec) == set(want)


def test_every_reference_file_is_a_config():
    names = {p.stem for p in GOLDEN.glob("*.json")}
    assert names <= set(CONFIGS), sorted(names - set(CONFIGS))


def test_every_task_has_every_scenario():
    from sinthlab_bringup.helpers import tasks
    for t in tasks.TASKS:
        assert CONFIGS[t.key][0] == t.key and CONFIGS[t.key][2][:len(EVERY)] == EVERY, t.key


# ---------------------------------------------------------------- B8: a live change applies from the next trial
def _live(run, name, value):
    """A live change from the dashboard, as rclpy takes it: checked, stored in the node at once, applied at the
    next trial boundary."""
    from types import SimpleNamespace
    (result,) = run.node.set_parameters([SimpleNamespace(name=name, value=value)])
    assert result.successful, result.reason


def _parks(run):
    """The waits at park before each trial's move to the start [s]."""
    return [c[2] for c in run.sim.calls if c[1] == "park.hold"]


@pytest.mark.parametrize("task,name,shipped,new", [("move_rails", "response_timeout_sec", 30.0, 5.0),
                                                   ("forage", "forage.time_limit_sec", 60.0, 12.0)])
def test_a_time_limit_changed_mid_trial_applies_from_the_next_trial(monkeypatch, task, name, shipped, new):
    """Review 2026-12-06, B8: the node stores a live change at once, and the time limit was read from it at the
    go, so a change made between a trial's start and its go applied to that trial, though the log said
    "applies from trial N+1"."""
    run = Run(monkeypatch, task)
    run.until_marked("at_start", trial=1)
    _live(run, name, new)
    run.run_until(lambda: run.trial() >= 3, 300)
    waited = [round(run.when("response_timeout", k) - run.when("armed", k), 1) for k in (1, 2)]
    assert waited == [shipped, new]


def test_the_early_touch_penalty_changed_mid_trial_applies_from_the_next_trial(monkeypatch):
    run = Run(monkeypatch, "move_rails")
    run.sim.hand = early_hand
    run.until_marked("at_start", trial=1)
    _live(run, "quiet_gate.penalty_sec", 9.0)
    run.run_until(lambda: run.trial() >= 3, 120)
    assert [run.marked("early_touch", k) for k in (1, 2)] == [True, True]
    assert _parks(run)[1:3] == [2.0 + 5.0, 2.0 + 9.0]      # move_to_park.hold_sec plus the penalty in force


def test_the_free_session_movement_limit_changed_mid_session_applies_from_the_next_session(monkeypatch):
    """quiet_gate.move_m: a session that moved less than it by response_timeout_sec ends. A 2 cm move with the
    shipped 3 cm: the session ends, although the limit was lowered to 1 cm during it."""
    run = Run(monkeypatch, "free_move", {"response_timeout_sec": 4.0})
    run.sim.hand = lambda r: np.array([0.0, 0.02, 0.0]) if responding(r) else None
    run.until_marked("at_start", trial=1)
    _live(run, "quiet_gate.move_m", 0.01)
    run.run_until(lambda: run.trial() >= 2, 60)
    assert run.marked("response_timeout", 1)
    run.run_for(10.0)
    assert not run.marked("response_timeout", 2)            # 2 cm is over the new 1 cm: the session runs on


def test_the_park_hold_changed_mid_trial_applies_from_the_next_trial(monkeypatch):
    run = Run(monkeypatch, "move_rails")
    run.until_marked("at_start", trial=1)
    _live(run, "move_to_park.hold_sec", 6.0)
    run.run_until(lambda: run.trial() >= 3, 300)
    assert _parks(run)[:3] == [2.0, 6.0, 6.0]


# ---------------------------------------------------------------- B2: Pause while Foraging's rewards drain
def _check_one_trial_loop(run):
    """Every trial file has one trial_start and one trial_end, trials do not overlap, and the NSP saw
    trial_start and trial_end alternate."""
    trials = sorted(run.recorder.trials, key=lambda m: m["trial_index"])
    for m in trials:
        tokens = [e["event"] for e in m["events"]]
        assert tokens.count("trial_start") == 1, (m["trial_index"], tokens)
        assert tokens.count("trial_end") <= 1, (m["trial_index"], tokens)
    for a, b in zip(trials, trials[1:]):
        assert "saved" in a, a["trial_index"]                         # every trial but the last is saved
        assert b["events"][0]["t"] >= a["saved"] - 1e-9, (a["trial_index"], b["trial_index"])
    sync = [label for _, _, _, label in run.sim.pulses if label in ("trial_start", "trial_end")]
    assert all(x != y for x, y in zip(sync, sync[1:])), sync


@pytest.mark.parametrize("then", ["resume_at_once", "resume_after_rewards", "stop"])
def test_pause_while_forage_rewards_drain_keeps_one_trial_loop(monkeypatch, then):
    """Review 2026-12-06, B2: the next trial waits on a timer for Foraging's queued rewards. Pause in that wait,
    then Resume, started a second trial loop (the first timer, never destroyed, kept calling begin_trial): two
    trial_start pulses in a row and a trial file with no trial_end. Pause now treats the wait as Stop does."""
    run = Run(monkeypatch, "forage", {"reward_pulse.count": 6, "reward_pulse.gap_ms": 900})
    run.sim.hand = forage_hand
    run.run_until(lambda: run.node.control._reward_wait is not None, 200)
    paused_in = run.trial()
    run.pause()
    assert run.node.control._reward_wait is None                      # the wait is dropped, as on Stop
    run.run_for(0.3)
    if then == "resume_at_once":
        run.resume()                                                  # the rewards are still draining
    elif then == "resume_after_rewards":
        run.run_for(15.0)
        assert run.trial() == paused_in and run.status().get("held")  # held at park, no new trial
        run.resume()
    else:
        run.stop()
    if then == "stop":
        run.run_for(20.0)
        assert run.trial() == paused_in
    else:
        run.run_until(lambda: run.trial() >= paused_in + 2, 200)
        run.run_for(3.0)
    _check_one_trial_loop(run)


def test_n_choice_reports_each_ends_probability_for_the_live_view(monkeypatch):
    """Rig results 2026-12-14: the live view labels each ray's end with its reward probability. The node's status
    carries the bandit's probabilities now (reward_p): through a trial's go, those its choice is drawn with (the
    sidecar's n_choice.p); from the choice on, the next trial's. A task without probabilities reports none."""
    run = Run(monkeypatch, "n_choice")
    run.sim.hand = reach_hand("n_choice")
    p = lambda k: {d: round(v, 3) for d, v in run.meta(k)["n_choice"]["p"].items()}   # noqa: E731
    run.until_marked("armed", trial=1)
    assert run.status()["reward_p"] == p(1)
    run.run_until(lambda: run.marked("choice", 1) or run.marked("choice_unrewarded", 1), 60)
    after = run.status()["reward_p"]
    assert after != p(1)                            # the choice depleted its end at once
    run.until_marked("armed", trial=2)
    assert run.status()["reward_p"] == p(2) == after
    other = Run(monkeypatch, "move_rails")
    other.until_marked("armed", trial=1)
    assert other.status()["reward_p"] is None


def test_a_failing_reward_probability_source_never_stops_the_status(monkeypatch):
    """Review of #114: the status reads the task's reward_p at every publish. A source that raises gives no labels
    (reward_p null), logged once; the status, and the run, go on."""
    run = Run(monkeypatch, "n_choice")
    run.sim.hand = reach_hand("n_choice")

    def boom():
        raise RuntimeError("bandit broke")
    run.node.control.set_reward_p_source(boom)
    run.run_until(lambda: run.trial() >= 3, 200)
    status = run.status()
    assert status["trial"] == 3 and status["reward_p"] is None
    warned = [m for _, level, m in run.sim.log if "reward probabilities are not shown" in m]
    assert len(warned) == 1 and "bandit broke" in warned[0], warned

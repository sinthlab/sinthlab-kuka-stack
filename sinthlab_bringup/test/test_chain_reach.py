"""Chained Reaches: helpers/chain_reach.py (settings, schedule, the felt L and T, the judge), actions/chain_reach.py on a
fake arm, the admittance's chain shape, the orchestrator's corner cue, its trials.csv columns and its card.

    python3 -m pytest sinthlab_bringup/test
"""
import json
import random
from collections import Counter
from pathlib import Path
from unittest.mock import call

import numpy as np
import pytest

import testkit as kit
from sinthlab_bringup.helpers import chain_reach as cr, live_params, maze_gen, outcome_tables as ot
from sinthlab_bringup.helpers.free_reach import unit
from sinthlab_bringup.actions import chain_reach as cra
import test_reward_tone_with_pulse as tone_test  # (a real ExperimentControl; imported before any mocking)

ROOT = Path(__file__).resolve().parents[2]

YAML = ROOT / "sinthlab_bringup/config/chained_reach.yaml"


def yaml_params():
    return kit.task_params(YAML)


def yaml_box():
    p = yaml_params()
    return (np.array([p[f"free_move.box.{a}_min_m"] for a in "xyz"]),
            np.array([p[f"free_move.box.{a}_max_m"] for a in "xyz"]))


def walk(maze, waypoints, step=0.002):
    """Push the apple toward each waypoint in turn on the felt track, as the admittance would (the push points
    where the hand is going); go on to the next when the track holds it. Yields (point, path, s)."""
    track = maze_gen.MazeTrack(maze)
    q = np.zeros(2)
    for w in waypoints:
        w = np.asarray(w, dtype=float)
        for _ in range(3000):
            to = w - q
            n = float(np.linalg.norm(to))
            if n < 1e-4:
                break
            push = to / n
            nq = track.project(q + push * min(step, n), push)
            if float(np.linalg.norm(nq - q)) < 1e-7:
                break                               # held: a wall, or straight into the head of a T
            q = nq
            yield q.copy(), track.path(), track.along(q)


def felt_events(plan, s, waypoints):
    maze = cr.track_for(plan, s)
    judge = cr.ChainJudge(plan, s, maze)
    events, last = [], None
    for q, path, along in walk(maze, waypoints):
        events += judge.felt(path, along)
        last = q
    return events, last, judge


def corner(plan, s):
    return s.leg_m * unit(plan.first)


def goal(plan, s, turn=None):
    return corner(plan, s) + s.leg_m * unit(turn or plan.second)


ALL_PAIRS = cr.pairs(cr.ChainSettings())


# ---------------------------------------------------------------- settings
def test_the_shipped_settings_fit_the_box():
    p = yaml_params()
    assert p["free_move.rail_axis"] == "chain" and p["experiment"] == "chained_reach"
    assert cr.params_problem(p) is None
    assert "outside the box" in cr.params_problem({**p, "chain.leg_m": 0.06})       # 6 cm up needs 6.5 cm
    assert cr.params_problem({**p, "chain.leg_m": 0.06, "chain.first": ["down", "left", "right"]}) is not None  # up as leg 2
    assert cr.params_problem({**p, "free_move.rail_axis": "frontal"}) is not None


@pytest.mark.parametrize("change, words", [
    (dict(mode="maze"), "chain.mode"), (dict(first=[]), "at least one"), (dict(first=["right", "right"]), "twice"),
    (dict(first=["north"]), "unknown"), (dict(cone_deg=50.0), "cone_deg"),
    (dict(corner_radius_m=0.03), "under half"), (dict(leg_m=0.03, corner_radius_m=0.01), "second cue"),
    (dict(end_tol_m=0.04), "end_tol_m")])
def test_settings_problems(change, words):
    s = cr.ChainSettings(**change)
    assert words in cr.settings_problem(s)


def test_the_second_cue_comes_before_the_corner_junction():
    s = cr.ChainSettings()
    assert s.cue2_at_m() == pytest.approx(s.leg_m - s.corner_radius_m - cr.CUE2_LEAD_M)
    assert cr.settings_problem(s) is None


# ---------------------------------------------------------------- the schedule
def test_every_pair_once_per_block_balanced():
    s = cr.ChainSettings()
    sched = cr.ChainSchedule(s, random.Random(3))
    seen = [sched.next() for _ in range(8 * 5)]
    assert Counter((p.first, p.second) for p in seen) == Counter({pair: 5 for pair in ALL_PAIRS})
    for b in range(5):
        block = seen[8 * b:8 * b + 8]
        assert len({(p.first, p.second) for p in block}) == 8 and {p.block for p in block} == {b + 1}
    assert all((a.first, a.second) != (b.first, b.second) for a, b in zip(seen, seen[1:]))
    for p in seen:
        assert p.second in cr.TURNS[p.first] and p.other() in cr.TURNS[p.first] and p.other() != p.second


def test_a_change_of_first_directions_starts_a_new_block():
    s = cr.ChainSettings()
    sched = cr.ChainSchedule(s, random.Random(1))
    sched.next()
    sched.configure(cr.ChainSettings(first=["down"]))
    nxt = [sched.next() for _ in range(4)]
    assert {p.first for p in nxt} == {"down"} and nxt[0].block == 2
    assert {p.second for p in nxt[:2]} == {"right", "left"}


# ---------------------------------------------------------------- the felt track
@pytest.mark.parametrize("first, second", ALL_PAIRS)
def test_felt_l_turns_at_the_corner_to_the_goal(first, second):
    s, plan = cr.ChainSettings(mode="felt_l"), cr.ChainPlan(first, second)
    events, last, judge = felt_events(plan, s, [corner(plan, s), goal(plan, s)])
    assert events == [("corner", second), ("reach", second)]
    assert np.allclose(last, goal(plan, s), atol=s.end_tol_m)
    assert judge.result()["corner"] == 1
    m = cr.track_for(plan, s)
    assert m.branches == [] and m.node_xy[1] == pytest.approx(goal(plan, s))


@pytest.mark.parametrize("first, second", ALL_PAIRS)
def test_felt_l_has_no_way_into_the_other_side(first, second):
    s, plan = cr.ChainSettings(mode="felt_l"), cr.ChainPlan(first, second)
    events, last, _ = felt_events(plan, s, [corner(plan, s), goal(plan, s, plan.other())])
    assert ("reach_wrong", plan.other()) not in events and ("wrong_end", plan.other()) not in events
    assert np.linalg.norm(last - goal(plan, s, plan.other())) > s.leg_m / 2


@pytest.mark.parametrize("first, second", ALL_PAIRS)
def test_felt_t_one_choice_ends_at_the_other_arm(first, second):
    s, plan = cr.ChainSettings(mode="felt_t"), cr.ChainPlan(first, second)
    events, _, judge = felt_events(plan, s, [corner(plan, s), goal(plan, s, plan.other())])
    assert events == [("corner", second), ("reach_wrong", plan.other())]
    assert judge.done and judge.result()["other_arm_entered"] == 1
    events, _, _ = felt_events(plan, s, [corner(plan, s), goal(plan, s)])
    assert events == [("corner", second), ("reach", second)]


@pytest.mark.parametrize("first, second", ALL_PAIRS)
def test_felt_t_can_correct_goes_back_along_the_bar(first, second):
    s, plan = cr.ChainSettings(mode="felt_t_retry"), cr.ChainPlan(first, second)
    events, last, judge = felt_events(plan, s, [corner(plan, s), goal(plan, s, plan.other()), corner(plan, s),
                                                goal(plan, s)])
    assert events == [("corner", second), ("wrong_end", plan.other()), ("reach", second)]
    assert judge.result()["wrong_ends"] == 1
    assert np.allclose(last, goal(plan, s), atol=s.end_tol_m)


def test_the_corner_cue_comes_before_the_arm_can_choose():
    """In a T the second cue lights on the stem, before the junction: no position past it on the stem is in an arm."""
    s, plan = cr.ChainSettings(mode="felt_t"), cr.ChainPlan("down", "left")
    judge = cr.ChainJudge(plan, s, cr.track_for(plan, s))
    assert judge.felt(0, s.cue2_at_m() - 0.001) == []
    assert judge.felt(0, s.cue2_at_m()) == [("corner", "left")]
    # A jump straight on to an arm (noise at the junction) still lights the cue first.
    judge = cr.ChainJudge(plan, s, cr.track_for(plan, s))
    assert judge.felt(1, 0.001)[0] == ("corner", "left")


def test_a_felt_mode_needs_its_track():
    with pytest.raises(ValueError):
        cr.ChainJudge(cr.ChainPlan("up", "right"), cr.ChainSettings(mode="felt_l"))


# ---------------------------------------------------------------- free
def free_run(plan, s, pts):
    judge = cr.ChainJudge(plan, s)
    out = []
    for p in pts:
        out += judge.free(p)
    return out, judge


def test_free_both_legs_in_their_cones():
    s, plan = cr.ChainSettings(mode="free"), cr.ChainPlan("up", "right")
    out, judge = free_run(plan, s, [(0.0, 0.02), (0.005, 0.051), (0.03, 0.06), (0.056, 0.06)])
    assert out == [("corner", "right"), ("reach", "right")]
    r = judge.result()
    assert r["corner"] == 1 and abs(r["first_error_deg"]) <= s.cone_deg and abs(r["second_error_deg"]) <= s.cone_deg


def test_free_leg_two_is_measured_from_the_ideal_corner():
    s, plan = cr.ChainSettings(mode="free"), cr.ChainPlan("right", "down")
    out, _ = free_run(plan, s, [(0.051, 0.0), (0.09, 0.0)])     # 4 cm past the corner: not yet 5 cm from it
    assert out == [("corner", "down")]
    out, _ = free_run(plan, s, [(0.051, 0.0), (0.105, 0.0)])     # straight on past 5 cm: the wrong way
    assert out == [("corner", "down"), ("reach_wrong", "right")]


def test_free_goal_is_the_same_point_whatever_leg_one_error():
    """Leg 1 ending 18 deg high leaves the goal where box_problem checked it: inside the shipped box, not 1.5 cm
    above it as it would be if leg 2 were measured from where leg 1 ended."""
    s, plan = cr.ChainSettings(mode="free"), cr.ChainPlan("right", "up")
    # 1 mm past the leg's length: exactly 0.05 m lands on either side of it depending on how the platform rounds
    # math.hypot (it failed in CI on Python 3.12)
    corner = (0.051 * np.cos(np.radians(18)), 0.051 * np.sin(np.radians(18)))    # (0.0485, 0.0158)
    goal = (0.05, 0.0505)
    hi = cr.frontal(yaml_box()[1])
    assert hi[1] - cr.BOX_MARGIN_M >= goal[1]                    # the goal fits the box
    out, judge = free_run(plan, s, [corner, goal])
    assert out == [("corner", "up"), ("reach", "up")]
    assert abs(judge.result()["first_error_deg"] - 18.0) < 0.5


def test_free_wrong_first_leg_ends_the_trial():
    s, plan = cr.ChainSettings(mode="free"), cr.ChainPlan("up", "left")
    out, judge = free_run(plan, s, [(0.051, 0.0), (0.0, 0.1)])
    assert out == [("reach_wrong", "right")] and judge.done and judge.result()["corner"] == 0


def test_nearest_direction():
    assert cr.nearest_direction((1, 0.9)) == "right" and cr.nearest_direction((-0.2, -1)) == "down"
    # a wrong leg 25 deg off its cue is named by the side it went to, never by the cue itself
    assert cr.nearest_direction((np.sin(np.radians(25)), np.cos(np.radians(25))), exclude="up") == "right"


# ---------------------------------------------------------------- the monitor on a fake arm
class FakeArm:
    """The admittance as the monitor sees it: the chain shape, its box, the track it was given, and where the arm is."""

    def __init__(self):
        self.track, self.tracks, self.pos, self.path = None, [], np.zeros(3), (0, 0.0)

    def shape(self):
        return "chain"

    def box(self):
        return yaml_box()

    def set_track(self, maze):
        self.track = maze
        self.tracks.append(maze)

    def maze_position(self):
        return self.path if self.track is not None else None

    def rest_offset_from_anchor(self):
        return self.pos.copy()


def monitor(**over):
    node, arm = kit.FakeNode({**yaml_params(), **over}), FakeArm()
    return node, arm, cra.ChainReachMonitor(node, arm, rng=random.Random(2))


def tick(node):
    for t in node.timers:
        t()


def test_monitor_felt_trial():
    node, arm, mon = monitor()
    plan = mon.pick()
    assert arm.track is not None and arm.track.route_len_m > 0.09            # the L, handed to the admittance
    assert mon.first_quarters() == [{"up": 0, "right": 1, "down": 2, "left": 3}[plan.first]]
    rec = mon.record()
    assert rec["first"] == plan.first and rec["mode"] == "felt_l" and rec["route_len_m"] > 0
    got = []
    mon.start(lambda d: got.append(("corner", d)), lambda d: got.append(("wrong_end", d)),
              lambda ok, d: got.append(("outcome", ok, d)))
    arm.path = (0, 0.01)
    tick(node)
    assert got == [] and not mon.past_corner()
    arm.path = (0, 0.031)
    tick(node)
    assert got == [("corner", plan.second)] and mon.past_corner()
    assert mon.second_quarters() == [{"up": 0, "right": 1, "down": 2, "left": 3}[plan.second]]
    arm.path = (0, arm.track.route_len_m)
    tick(node)
    tick(node)
    assert got[-1] == ("outcome", True, plan.second) and len(got) == 2        # once
    assert mon.result()["corner"] == 1 and mon.result()["t_end_s"] is not None


def test_monitor_free_trial_has_no_track():
    node, arm, mon = monitor(**{"chain.mode": "free"})
    plan = mon.pick()
    assert arm.track is None and "cone_deg" in mon.record()
    got = []
    mon.start(lambda d: got.append(d), lambda d: None, lambda ok, d: got.append((ok, d)))
    arm.pos = np.r_[0.0, 0.06 * unit(plan.first)]
    tick(node)
    arm.pos = np.r_[0.0, 0.06 * unit(plan.first) + 0.06 * unit(plan.second)]
    tick(node)
    assert got == [plan.second, (True, plan.second)]


def test_monitor_refuses_a_live_leg_the_box_cuts_off():
    node, arm, mon = monitor()
    assert mon.check_live("chain.leg_m", 0.04, {}) is None
    assert "outside the box" in mon.check_live("chain.leg_m", 0.07, {})
    assert mon.check_live("chain.mode", "felt_t", {}) is None
    assert mon.check_live("free_move.damping_ns_per_m", 1.0, {}) is None      # not its business


def test_monitor_needs_the_chain_shape():
    arm = FakeArm()
    arm.shape = lambda: "frontal"
    with pytest.raises(ValueError):
        cra.ChainReachMonitor(kit.FakeNode(yaml_params()), arm)


# ---------------------------------------------------------------- the admittance
def test_admittance_holds_a_set_track_and_frees_the_plane_without_one(monkeypatch):
    adm = kit.Rig(monkeypatch, yaml_params()).hold()
    a = adm._anchor[0:3, 3]
    s, plan = cr.ChainSettings(), cr.ChainPlan("right", "up")
    adm.set_track(cr.track_for(plan, s))
    q = adm._on_rail(a + [0.02, 0.015, 0.02])                                  # off the rail: back on leg 1
    assert q - a == pytest.approx([0.0, 0.015, 0.0], abs=1e-6)
    assert adm.record_extra_header()[-2:] == ["maze_path", "maze_s"]
    adm.set_track(None)
    assert adm._on_rail(a + [0.02, 0.03, 0.02]) - a == pytest.approx([0.0, 0.03, 0.02])   # the plane only
    frontal = kit.Rig(monkeypatch, kit.task_params("reach_map")).adm
    with pytest.raises(ValueError):
        frontal.set_track(None)


# ---------------------------------------------------------------- the orchestrator
def test_corner_lights_the_second_cue_and_the_goal_pays(monkeypatch):
    from test_trial_guards import _trial_node, _free_move_node_class, _runner
    node = _trial_node(monkeypatch, config="chained_reach.yaml", task=None)
    cls = _free_move_node_class(monkeypatch)
    node.task = _runner(node, "chain")
    chain = node.task.chain
    chain.second_quarters.return_value = [1]
    chain.result.return_value = {"corner": 1}
    node.task.start(node._on_task)                        # the runner's callbacks into the orchestrator
    on_corner, on_wrong_end, on_outcome = chain.start.call_args.args
    setattr(node, "_cue_out", cls._cue_out.__get__(node))
    on_corner("right")
    node.ring.show.assert_called_with("go", [1])
    node._session_live = True
    chain.past_corner.return_value = True
    node._off_at = "move"
    shown = node.ring.show.call_count
    node._cue_out()                                       # the first cue's "moved" switch-off: not the second cue
    assert node.ring.show.call_count == shown
    c, tone, tl = tone_test.wired()                       # the reward tone starts with the pulse (#40)
    tone_test.free_move(monkeypatch, node, c, tone, tl)
    on_outcome(True, "right")
    assert call("reach", "right") in node.recorder.mark.call_args_list
    node.recorder.annotate.assert_called_with(chain_result={"corner": 1})
    node.ring.reward.assert_called_once()
    assert tl.names()[:3] == ["mark reach", "tone", "pulse"]
    tone_test.assert_tone_then_pulse(tl, "reward on reach")
    chain.stop.assert_called()


# ---------------------------------------------------------------- trials.csv / sessions.csv
def sidecar(k, plan, outcome, events=(), res=None, mode="felt_t_retry", armed=True):
    ev = lambda n, dt, a=None: {"event": n, "arg": a, "t_wall": 1e9 + 10 * k + dt}   # noqa: E731
    evs = [ev("trial_start", 0, k)] + ([ev("cue_go", 3), ev("armed", 3.1)] if armed else []) + \
        [ev(n, dt, a) for n, dt, a in events]
    if outcome:
        evs.append(ev(outcome[0], 5, outcome[1]))
    evs.append(ev("trial_end", 5.1, k))
    return {"experiment": "chained_reach", "trial_index": k, "subject": "M1", "params": {"chain.mode": mode},
            "chain": plan, "chain_result": res or {}, "events": evs}


def test_columns_and_session(tmp_path):
    plan = {"first": "down", "second": "left", "block": 1, "mode": "felt_t_retry"}
    metas = [sidecar(1, plan, ("reach", "left"), [("corner", 4, "left")],
                     {"corner": 1, "wrong_ends": 0, "t_corner_s": 1.0, "t_end_s": 2.0}),
             sidecar(2, plan, ("reach", "left"), [("corner", 4, "left"), ("wrong_end", 4.5, "right")],
                     {"corner": 1, "wrong_ends": 1, "t_corner_s": 1.0, "t_end_s": 4.0}),
             sidecar(3, plan, ("response_timeout", None), [], {"corner": 0, "wrong_ends": 0}),
             # Felt L, switched live: its goals never count toward pct_clean
             sidecar(4, {**plan, "mode": "felt_l"}, ("reach", "left"), [("corner", 4, "left")],
                     {"corner": 1, "wrong_ends": 0, "t_corner_s": 1.0, "t_end_s": 3.0}, mode="felt_l")]
    row = ot.trial_row(metas[1])
    assert (row["paradigm"], row["target"], row["corner"], row["went"], row["correct"], row["wrong_ends"]) == \
        ("felt_t_retry", "down-left", 1, "left", 1, 1)
    assert ot.trial_row(metas[2])["corner"] == 0 and ot.trial_row(metas[2])["correct"] == ""
    # a trial that never got past the go (here a failed go cue) has no corner to reach
    unarmed = sidecar(9, plan, ("go_cue_failed", None), [], {}, armed=False)
    assert ot.trial_row(unarmed)["corner"] == ""
    run = tmp_path / "expt_c"
    run.mkdir()
    for m in metas:
        (run / f"t{m['trial_index']}.meta.json").write_text(json.dumps(m))
        ot.append_trial(run, m)
    s = ot.session_row(run)
    # Felt L cannot go wrong: its goal is not scored.
    assert (s["n_scored"], s["pct_right"], s["pct_corner"], s["pct_clean"], s["median_end_s"]) == \
        (2, 100.0, 75.0, 50.0, 3.0)


# ---------------------------------------------------------------- the card and the live settings
def test_card_and_live_settings():
    experiments = pytest.importorskip("experiments")
    e = experiments.BY_KEY["chained_reach"]
    assert e.group == "cued_reaching" and e.paradigm_param == "chain.mode"
    assert [k for k, _ in e.paradigms] == list(cr.MODES)
    assert e.launch_file == "free_move.launch.py" and e.task == "chained_reach"
    for name in yaml_params():
        if name.startswith("chain."):
            assert live_params.is_live("chained_reach", name), name
            assert name in cr.PARAMS
    assert not live_params.is_live("chained_reach", "free_move.box.z_max_m")
    assert not live_params.is_live("chained_reach", "free_move.rail_axis")
    assert live_params.paradigm_of("chain.cone_deg") == ("free",)
    assert live_params.check_value("chain.mode", "felt_t") is None
    assert live_params.check_value("chain.mode", "maze") is not None
    assert live_params.check_value("free_move.rail_axis", "chain") is None
    free = kit.ros_params("move_free")
    p = yaml_params()
    assert p["move_to_start.target_joint_position"] == free["move_to_start"]["target_joint_position"]
    assert all(p[f"free_move.box.{k}"] == free["free_move"]["box"][k] for k in ("y_min_m", "y_max_m", "z_min_m", "z_max_m"))


def test_first_leg_directions_are_a_check_box_each():
    """Rig results 2026-12-07, follow-up 14: chain.first is a list of some of the four directions, drawn as a
    check box per direction; the dashboard and the live check accept a list of them and refuse another word."""
    from sinthlab_bringup.helpers import free_reach
    assert set(live_params.choices_for("chain.first")) == set(free_reach.DIRECTIONS)
    assert live_params.check_value("chain.first", ["right", "up"]) is None
    assert "each must be one of" in live_params.check_value("chain.first", ["right", "sideways"])
    experiments = pytest.importorskip("experiments")
    params = pytest.importorskip("params")
    p = params.ExperimentParams(experiments.BY_KEY["chained_reach"])
    row = next(r for r in p.describe() if r["name"] == "chain.first")
    assert row["choices"] == ["right", "left", "down", "up"] and row["layer"] == "task"
    assert p.set_edit("chain.first", ["left", "down"]) == ["left", "down"]
    with pytest.raises(ValueError, match="each must be one of"):
        p.set_edit("chain.first", ["left", "north"])


def test_the_live_view_marks_each_route():
    """Rig results 2026-12-07, follow-up 9: every leg and goal carries its route, named as the trial's target is
    (first-second), so the page draws this trial's route in full and the others faint; goals have no "goal" suffix."""
    live_view = pytest.importorskip("live_view")
    shapes = []
    live_view.draw("chain", {**yaml_params(), "chain.first": ["up", "right"]}, np.array([0.38, 0.01, 0.98]), shapes.append)
    goals = [s for s in shapes if s["kind"] == "marker"]
    assert sorted(s["route"] for s in goals) == ["right-down", "right-up", "up-left", "up-right"]
    assert all(s["label"] == s["route"] and s["id"] == "end:" + s["route"] for s in goals)
    legs = [s for s in shapes if s["kind"] == "seg"]
    assert {s["route"] for s in legs} == {"up", "right", "up-left", "up-right", "right-up", "right-down"}

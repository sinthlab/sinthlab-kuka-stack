"""The rails' hard end (Cued Reaches, hard_end.*): the blocks (helpers/hard_end.py), the elastic's stiffness per side
of the rail (helpers/admittance_step.Spring.ends), the centre-out monitor's part (actions/centre_out.py), the node's
(actions/admittance_move.set_spring_ends) and the ring's cue (actions/ring_state_cue.py). The whole trial, with the
spring and the ring, through the orchestrator: test_orchestrator_scenarios.py, move_horizontal.hard_end.

    python3 -m pytest sinthlab_bringup/test
"""
import random

import numpy as np
import pytest

import testkit as kit
from sinthlab_bringup.helpers import admittance_step as m, hard_end
from sinthlab_bringup.helpers.tasks import cued_reaches
from test_admittance_step import A, elastic, spring_run

HARD = {"hard_end.enabled": True, "hard_end.stiffness_n_per_m": 150.0, "hard_end.block_trials": 3,
        "hard_end.first": "left", "hard_end.cue": False}


def blocks(**over):
    b = hard_end.HardEndBlocks(random.Random(0))
    b.configure(hard_end.settings_from({**HARD, **over}.__getitem__))
    return b


# ---------------------------------------------------------------- the blocks
def test_the_hard_end_swaps_after_each_block_with_nothing_else_changing():
    b = blocks()
    seq = [b.next_trial() for _ in range(9)]
    assert seq == [0, 0, 0, 1, 1, 1, 0, 0, 0]                    # left (rail_min_m) first, 3 trials a block
    assert (b.block, b.trial_in_block) == (3, 3)


def test_first_random_draws_either_end_and_a_long_block_keeps_it():
    firsts = set()
    for seed in range(20):
        b = hard_end.HardEndBlocks(random.Random(seed))
        b.configure(hard_end.settings_from({**HARD, "hard_end.first": "random",
                                            "hard_end.block_trials": 10000}.__getitem__))
        seq = [b.next_trial() for _ in range(200)]
        assert len(set(seq)) == 1                                 # one end the whole run
        firsts.add(seq[0])
    assert firsts == {0, 1}


def test_off_there_is_no_hard_end_and_turning_it_on_starts_block_one():
    b = blocks(**{"hard_end.enabled": False})
    assert b.next_trial() is None and b.ends_n_per_m(100.0) is None and b.state(("left", "right"), 0.0) is None
    b.configure(hard_end.settings_from({**HARD, "hard_end.first": "right"}.__getitem__))
    assert [b.next_trial() for _ in range(4)] == [1, 1, 1, 0] and b.block == 2
    b.configure(hard_end.settings_from({**HARD, "hard_end.enabled": False}.__getitem__))
    b.configure(hard_end.settings_from(HARD.__getitem__))       # off and on again: block 1 again, first end
    assert b.next_trial() == 0 and (b.block, b.trial_in_block) == (1, 1)


def test_a_shorter_block_swaps_at_the_next_trial():
    b = blocks(**{"hard_end.block_trials": 10})
    assert [b.next_trial() for _ in range(5)] == [0] * 5
    b.configure(hard_end.settings_from({**HARD, "hard_end.block_trials": 4}.__getitem__))
    assert b.next_trial() == 1 and b.block == 2


def test_the_ends_stiffness_and_the_record():
    b = blocks(**{"hard_end.cue": True})
    b.next_trial()
    assert b.ends_n_per_m(40.0) == (150.0, 40.0)                  # the left (rail_min_m) side hard
    assert b.state(("left", "right"), 40.0) == {"end": "left", "block": 1, "trial_in_block": 1,
                                                "hard_n_per_m": 150.0, "easy_n_per_m": 40.0, "cued": True}


def test_settings_are_checked():
    with pytest.raises(ValueError):
        hard_end.settings_from({**HARD, "hard_end.first": "sideways"}.__getitem__)
    for bad in (0, 2.5, "x", True):
        with pytest.raises(ValueError):
            hard_end.settings_from({**HARD, "hard_end.block_trials": bad}.__getitem__)
    assert hard_end.settings_from({**HARD, "hard_end.block_trials": "4"}.__getitem__).block_trials == 4
    s = hard_end.settings_from({**HARD, "hard_end.enabled": "false", "hard_end.stiffness_n_per_m": -3}.__getitem__)
    assert not s.enabled and s.stiffness == 0.0


def test_the_dashboard_s_range_is_the_elastic_s():
    assert cued_reaches.LIMITS["hard_end.stiffness_n_per_m"] == (0.0, m.SPRING_MAX_N_PER_M)
    assert set(cued_reaches.CHOICES["hard_end.first"]) == set(hard_end.FIRST)


# ---------------------------------------------------------------- the elastic, per side
RAIL = m.Rail(np.eye(3)[1], -0.15, 0.15)          # a horizontal rail: +u is right (rail_max_m)


def sided(ends, k=0.0):
    step = elastic(k)
    step.spring = m.Spring(True, k, 0.0, ends)
    return step


def test_each_side_of_the_rail_has_its_own_stiffness():
    """The same 9 N push: the hard side holds the apple at 9 / 150 = 6 cm, the easy side (no elastic) lets it go to
    the rail's end."""
    step = sided((0.0, 150.0))
    right = spring_run(step, [[0, 9.0, 0]] * 3000, shape=RAIL)[-1, 1] - A[1]
    left = spring_run(sided((0.0, 150.0)), [[0, -9.0, 0]] * 3000, shape=RAIL)[-1, 1] - A[1]
    assert right == pytest.approx(0.06, abs=5e-4)
    assert left == pytest.approx(-0.15, abs=1e-6)


def test_the_easy_side_keeps_the_elastic_s_own_stiffness():
    eq = spring_run(sided((50.0, 150.0), 50.0), [[0, -6.0, 0]] * 3000, shape=RAIL)
    assert eq[-1, 1] - A[1] == pytest.approx(-0.12, abs=5e-4)           # 6 N / 50 N/m


def test_per_side_stiffness_is_only_for_rails():
    s = m.Spring(True, 20.0, 0.0, (0.0, 150.0))
    assert s.on and s.stiffness_at(RAIL, A + [0, 0.05, 0], A) == 150.0 and s.stiffness_at(RAIL, A - [0, 0.05, 0], A) == 0.0
    assert s.stiffness_at(m.Free(), A + [0, 0.05, 0], A) == 20.0
    assert not m.Spring(True, 0.0, 0.0, (0.0, 0.0)).on
    assert m.Spring(True, 0.0, 0.0, (0.0, 150.0)).record()["ends_n_per_m"] == [0.0, 150.0]


# ---------------------------------------------------------------- the centre-out monitor
def horizontal(target="either", **hard):
    node, arm, _ = kit.horizontal(target=target)
    node.params.update({**HARD, **hard})
    from sinthlab_bringup.actions.centre_out import CentreOutMonitor
    return node, arm, CentreOutMonitor(node, arm)


def test_the_monitor_gives_each_trial_s_ends_and_record():
    node, arm, mon = horizontal(**{"hard_end.first": "right"})
    assert mon.hard_on() and mon.spring_ends(30.0) is None          # nothing before the first go cue
    mon.pick_target()
    mon.next_trial()
    assert mon.spring_ends(30.0) == (30.0, 150.0)
    assert mon.hard_end_state(30.0)["end"] == "right"
    assert mon.ring_accent() is None                                 # felt only
    assert ("info", "Hard end: block 1, the right end (3 trials).") in node.log.lines    # for the operator only


def test_with_the_cue_the_hard_end_s_arc_is_accented_when_it_is_lit():
    node, arm, mon = horizontal(**{"hard_end.first": "right", "hard_end.cue": True})
    mon.pick_target()
    mon.next_trial()
    assert mon.ring_cue() == ("go", ["left", "right"]) and mon.ring_accent() == ("hard", ["right"])   # either
    random.seed(1)
    node, arm, mon = horizontal("cued", **{"hard_end.first": "right", "hard_end.cue": True,
                                           "hard_end.block_trials": 1000})
    seen = set()
    for _ in range(12):
        goal = mon.pick_target()
        mon.next_trial()
        seen.add(goal)
        assert mon.ring_accent() == (("hard", ["right"]) if goal == "right" else None)   # the easy goal: green only
    assert seen == {"left", "right"}


def test_off_the_monitor_changes_nothing():
    node, arm, mon = horizontal(**{"hard_end.enabled": False, "hard_end.cue": True})
    mon.pick_target()
    mon.next_trial()
    assert not mon.hard_on() and mon.spring_ends(30.0) is None and mon.ring_accent() is None
    node, arm, _ = kit.horizontal()                                   # a YAML with no hard_end block
    from sinthlab_bringup.actions.centre_out import CentreOutMonitor
    mon = CentreOutMonitor(node, arm)
    mon.next_trial()
    assert not mon.hard_on() and mon.spring_ends(30.0) is None


def test_the_validator_refuses_another_rail_s_end():
    node, arm, mon = horizontal()
    assert mon.check_live("hard_end.first", "right", {}) is None
    assert mon.check_live("hard_end.first", "up", {}) is not None
    assert mon.check_live("hard_end.block_trials", 0, {}) is not None
    assert mon.check_live("hard_end.block_trials", 2.5, {}) is not None      # a whole number of trials
    assert mon.check_live("hard_end.block_trials", 5.0, {}) is None
    assert mon.check_live("hard_end.block_trials", 5, {}) is None


# ---------------------------------------------------------------- the ring
def ring():
    from sinthlab_bringup.actions.ring_state_cue import RingStateCue
    p = kit.task_params("move_horizontal", **{"ring_cue.led0_deg": 135.0})   # the ring map before the A7 turn
    return RingStateCue(kit.FakeNode({k: v for k, v in p.items() if k.startswith(("ring_cue.", "visual_cue."))}))


def test_the_ring_shows_the_hard_arc_in_its_own_colour():
    r = ring()
    green, magenta = "0,255,0,0", "255,0,255,0"
    left, right = "45,15", "15,15"
    assert r.path_for("go", ["left", "right"], accent=("hard", ["right"])) == f"/arcs?arcs={left},{green}.{right},{magenta}"
    assert r.path_for("go", ["left"], accent=("hard", ["right"])) == f"/arcs?arcs={left},{green}"
    assert r.path_for("go", ["left", "right"]) == f"/arcs?arcs={left},{green}.{right},{green}"
    assert r.path_for("go", ["left", "right"], accent=("nocolour", ["right"])) == r.path_for("go", ["left", "right"])


# ---------------------------------------------------------------- the node
def test_the_node_takes_each_trial_s_ends_and_start_clears_them(monkeypatch):
    p = kit.task_params("move_horizontal", **{"free_move.spring.enabled": True,
                                              "free_move.spring.stiffness_n_per_m": 40.0,
                                              "free_move.spring.return_speed_mps": 0.02})
    adm = kit.Rig(monkeypatch, p).hold()
    assert adm.easy_stiffness() == 40.0
    adm.set_spring_ends((150.0, 40.0))
    sp = adm._step.spring
    assert sp.ends == (150.0, 40.0) and sp.return_speed == 0.02 and sp.on
    adm.set_spring_ends((900.0, -1.0))                                 # clamped to the elastic's range
    assert adm._step.spring.ends == (m.SPRING_MAX_N_PER_M, 0.0)
    adm.start()
    assert adm._step.spring.ends is None and adm._step.spring.stiffness == 40.0
    p["free_move.spring.enabled"] = False
    adm = kit.Rig(monkeypatch, p).hold()
    assert adm.easy_stiffness() == 0.0
    adm.set_spring_ends((0.0, 150.0))                                  # the hard end alone turns the elastic on
    sp = adm._step.spring
    assert sp.on and sp.stiffness_at(RAIL, A + [0, 0.01, 0], A) == 150.0
    assert sp.stiffness == 0.0 and sp.return_speed == 0.0                # and only resists: the elastic's are off


# ---------------------------------------------------------------- the operator's view (Zach, rig 2026-12-14)
def test_the_node_tells_the_dashboard_which_end_is_hard(monkeypatch):
    """After each go cue the node's status carries info.hard_end (the end and its block), for the live view only."""
    from test_orchestrator_scenarios import play
    run = play(monkeypatch, "move_horizontal.hard_end", "reach")
    assert run.node.control._info["hard_end"] == {"end": "right", "block": 1}


def test_set_info_publishes_only_a_change():
    from sinthlab_bringup.helpers.experiment_control import ExperimentControl
    c = ExperimentControl.__new__(ExperimentControl)
    c._info, sent = {}, []
    c._publish = lambda: sent.append(dict(c._info))
    c.set_info("hard_end", {"end": "left", "block": 1})
    c.set_info("hard_end", {"end": "left", "block": 1})              # the same: nothing sent
    c.set_info("hard_end", {"end": "right", "block": 2})             # the block swapped
    c.set_info("hard_end", None)                                     # turned off
    c.set_info("hard_end", None)
    assert sent == [{"hard_end": {"end": "left", "block": 1}}, {"hard_end": {"end": "right", "block": 2}}, {}]


def test_the_live_view_labels_the_hard_and_the_easy_end():
    live_view = pytest.importorskip("live_view")

    class Bridge:
        def live(self):
            return None

    view = live_view.LiveView(Bridge())
    params = kit.task_params("move_horizontal")
    labels = lambda: sorted(s["label"] for s in view.geometry()["shapes"] if s.get("role") == "end")   # noqa: E731
    view.update("move_horizontal", params, {"trial": 1, "phase": "target", "phase_arg": "either", "live": {}})
    assert labels() == ["left end", "right end"]                                     # no hard end: as before
    view.update("move_horizontal", params, {"trial": 1, "phase": "armed", "live": {},
                                            "info": {"hard_end": {"end": "right", "block": 1}}})
    assert labels() == ["left end: easy", "right end: hard"]
    view.update("move_horizontal", params, {"trial": 4, "phase": "armed", "live": {},
                                            "info": {"hard_end": {"end": "left", "block": 2}}})
    assert labels() == ["left end: hard", "right end: easy"]                          # the block swapped

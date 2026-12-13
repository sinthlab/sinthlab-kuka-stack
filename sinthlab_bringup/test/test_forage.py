"""Foraging: helpers/forage.py (today's environment, the arena, the warm-zone cue, the zones), actions/forage.py
on a fake arm and ring, the admittance's elliptical arena, its trials.csv columns and its card.

    python3 -m pytest sinthlab_bringup/test
"""
import datetime as dt
import json
import random
from pathlib import Path

import numpy as np
import pytest

import testkit as kit
from sinthlab_bringup.helpers import forage as fg, live_params, outcome_tables as ot
from sinthlab_bringup.actions import forage as fa

ROOT = Path(__file__).resolve().parents[2]

YAML = ROOT / "sinthlab_bringup/config/forage.yaml"


def yaml_params():
    return kit.task_params(YAML)


def settings(**over):
    p = {**yaml_params(), **over}
    return fg.settings_from(lambda n: p[n])


# ---------------------------------------------------------------- today's environment
def test_the_day_seed_is_one_environment_per_monkey_per_day():
    d = dt.date(2026, 11, 25)
    assert fg.day_seed("M1", d) == fg.day_seed("M1", d)
    assert fg.day_seed("M1", d) != fg.day_seed("M1", d + dt.timedelta(days=1))
    assert fg.day_seed("M1", d) != fg.day_seed("M2", d)


def test_zones_are_reproducible_and_keep_their_distances():
    s = settings(**{"forage.n_zones": 3, "forage.zone_radius_m": 0.02})
    a, b = fg.zones_for(s, 1234), fg.zones_for(s, 1234)
    assert all(np.allclose(x, y) for x, y in zip(a, b)) and len(a) == 3
    assert not np.allclose(a[0], fg.zones_for(s, 99)[0])
    for i, z in enumerate(a):
        assert z[0] == 0.0                                                           # the plane: no depth
        assert fg.inside(z, "rectangle", s.lo, s.hi, fg.PLANE_DIMS, s.zone_radius_m + s.wall_margin_m)
        assert np.linalg.norm(z[1:]) >= s.zone_radius_m + s.start_clear_m
        for w in a[i + 1:]:
            assert np.linalg.norm((z - w)[1:]) >= 2 * s.zone_radius_m + s.min_gap_m


def test_three_d_and_ellipse_arenas():
    s = settings(**{"free_move.rail_axis": "none", "forage.zone_radius_m": 0.025})
    z = fg.zones_for(s, 7)[0]
    assert fg.inside(z, "rectangle", s.lo, s.hi, fg.SPACE_DIMS, 0.025)
    s = settings(**{"free_move.box.shape": "ellipse"})
    z = fg.zones_for(s, 7)[0]
    assert fg.inside(z, "ellipse", s.lo, s.hi, fg.PLANE_DIMS, s.zone_radius_m + s.wall_margin_m)


def test_zones_that_cannot_fit_are_refused_with_the_reason():
    with pytest.raises(ValueError, match="do not fit"):
        fg.zones_for(settings(**{"forage.n_zones": 6, "forage.zone_radius_m": 0.05}), 1)
    p = yaml_params()
    assert fg.params_problem(p, "M1") is None                                       # the defaults fit
    assert "do not fit" in fg.params_problem({**p, "forage.n_zones": 6, "forage.zone_radius_m": 0.05}, "M1")
    assert "rail_axis" in fg.params_problem({**p, "free_move.rail_axis": "y"}, "M1")
    assert fg.params_problem({"free_move.damping_ns_per_m": 50}) is None          # not foraging


def test_the_ellipse_wall():
    lo, hi = np.array([-0.05, -0.15, -0.07]), np.array([0.03, 0.15, 0.06])
    d = fg.clamp_ellipse(np.array([0.0, 0.15, 0.06]), lo, hi, fg.PLANE_DIMS)     # the box's corner: outside
    c, r = (lo + hi) / 2, (hi - lo) / 2
    assert sum(((d[i] - c[i]) / r[i]) ** 2 for i in fg.PLANE_DIMS) == pytest.approx(1.0)
    inner = np.array([0.0, 0.02, 0.0])
    assert np.allclose(fg.clamp_ellipse(inner, lo, hi, fg.PLANE_DIMS), inner)


def test_the_admittance_holds_the_equilibrium_in_the_elliptical_arena(monkeypatch):
    rig = kit.Rig(monkeypatch, kit.task_params("forage", **{"free_move.box.shape": "ellipse"}))
    adm = rig.hold()
    a = adm._anchor[0:3, 3]
    out = adm._bound(a + [0.02, 0.15, 0.06]) - a                                 # toward him and to the corner
    lo, hi = (np.array([rig.node.params[f"free_move.box.{x}_{end}_m"] for x in "xyz"]) for end in ("min", "max"))
    assert out[0] == 0.0 and fg.inside(out, "ellipse", lo, hi, fg.PLANE_DIMS, -1e-9)


# ---------------------------------------------------------------- the warm-zone cue and probes
def test_the_warm_cue_shrinks_then_fades_then_is_off():
    s = settings()
    # The default schedule: 2.5 x the zone radius down to warm.fade_factor (1.5) over 5 trials, held there while the
    # brightness falls over 5 more, then off.
    assert [fg.warm_state(s, t) for t in range(1, 12)] == [
        (2.5, 1.0), (2.25, 1.0), (2.0, 1.0), (1.75, 1.0), (1.5, 1.0),
        (1.5, 0.833), (1.5, 0.667), (1.5, 0.5), (1.5, 0.333), (1.5, 0.167), (1.0, 0.0)]
    s.warm_mode = "always"
    assert fg.warm_state(s, 40) == (2.5, 1.0)
    s.warm_mode = "off"
    assert fg.warm_state(s, 1)[1] == 0.0


def test_a_one_trial_shrink_is_already_at_the_fade_radius():
    # The shrink ends at fade_factor on its last trial, so one shrink trial is that trial: start_factor is unused
    # (as before, when the shrink ended at the zone radius). Two shrink trials go start_factor, then fade_factor.
    s = settings(**{"warm.shrink_trials": 1})
    assert [fg.warm_state(s, t) for t in (1, 2)] == [(1.5, 1.0), (1.5, 0.833)]
    s = settings(**{"warm.shrink_trials": 2})
    assert [fg.warm_state(s, t) for t in (1, 2, 3)] == [(2.5, 1.0), (1.5, 1.0), (1.5, 0.833)]


def test_the_fading_cue_lights_before_the_zone_pays():
    """The 2026-12-07 rig check: with Trials to shrink 0 and Trials to fade 5 (dwell 0) there was no warm cue at all,
    because every fade trial held the warm radius at the zone radius, where the zone pays on entry. Now each fade
    trial holds warm.fade_factor, so the cue lights on the way in, before the zone pays."""
    s = settings(**{"warm.shrink_trials": 0, "warm.fade_trials": 5, "forage.dwell_sec": 0.0})
    r = s.zone_radius_m
    zone = np.array([0.0, 0.08, 0.0])
    for trial in range(1, 6):
        plan = fg.TrialPlan(trial, 1, [zone], *fg.warm_state(s, trial), False)
        assert plan.warm_factor == 1.5 and plan.warm_brightness > 0
        t = fg.ZoneTracker(s, plan)
        near = zone - np.array([0.0, 1.25 * r, 0.0])                # outside the zone, inside 1.5 x its radius
        assert t.step(near, 0.0) == [] and t.warm(near)               # lit, nothing paid yet
        assert ("zone", 0) in t.step(zone, 0.1) and not t.warm(zone)  # in the zone: it pays, the cue goes out
    # As before (fade at the zone radius), nothing outside the zone lights it, and inside it the zone has paid.
    s.warm_fade_factor = 1.0
    t = fg.ZoneTracker(s, fg.TrialPlan(1, 1, [zone], *fg.warm_state(s, 1), False))
    assert not t.warm(zone - np.array([0.0, 1.01 * r, 0.0]))
    t.step(zone, 0.0)
    assert not t.warm(zone)


def test_the_fade_radius_is_checked():
    assert fg.settings_problem(settings(**{"warm.fade_factor": 0.9})).startswith("warm.start_factor and warm.fade_factor")
    problem = fg.settings_problem(settings(**{"warm.start_factor": 1.2}))          # below the fade radius (1.5)
    assert problem and "must not exceed warm.start_factor" in problem
    assert fg.settings_problem(settings(**{"warm.start_factor": 1.2, "warm.mode": "always"})) is None   # unused there
    assert fg.settings_problem(settings(**{"warm.start_factor": 1.5})) is None


def test_probes_only_after_their_trial_and_without_the_cue():
    s = settings(**{"probe.probability": 1.0, "probe.after_trial": 3, "warm.mode": "always"})
    rng = random.Random(0)
    plans = [fg.plan_trial(s, t, 1, [], rng) for t in (1, 2, 3)]
    assert [p.probe for p in plans] == [False, False, True] and plans[2].warm_brightness == 0.0


# ---------------------------------------------------------------- one trial's zones
def test_dwell_pays_once_revisits_count_and_all_found_ends():
    s = settings(**{"forage.n_zones": 2, "forage.dwell_sec": 0.3, "forage.zone_radius_m": 0.02})
    zones = [np.array([0, 0.08, 0.0]), np.array([0, -0.08, 0.0])]
    t = fg.ZoneTracker(s, fg.TrialPlan(1, 1, zones, 2.5, 1.0, False))
    assert t.warm([0, 0.08 + 0.04, 0]) and not t.warm([0, 0.0, 0])               # within 2.5 x 2 cm of zone 0
    assert t.step([0, 0.08, 0], 0.0) == [("enter", 0)] and t.step([0, 0.08, 0], 0.2) == []
    assert t.step([0, 0.08, 0], 0.31) == [("zone", 0)]                           # after the dwell
    assert not t.warm([0, 0.09, 0])                                              # an emptied zone: no cue
    t.step([0, 0, 0], 1.0)
    assert t.step([0, 0.08, 0], 1.1) == [("revisit", 0)] and t.revisits == 1
    t.step([0, -0.08, 0], 2.0)
    t.step([0, -0.08, 0], 2.4)
    assert t.done() and t.found == [0, 1]


def test_a_probe_pays_nothing():
    s = settings()
    t = fg.ZoneTracker(s, fg.TrialPlan(12, 1, [np.array([0, 0.08, 0.0])], 1.0, 0.0, True))
    assert t.step([0, 0.08, 0], 0.0) == [("enter", 0)] and t.step([0, 0.08, 0], 5.0) == [] and not t.done()


# ---------------------------------------------------------------- the monitor on a fake arm and ring
class Clock:
    def __init__(self):
        self.t = 50.0

    def monotonic(self):
        return self.t


class FakeArm:
    def __init__(self, shape="frontal"):
        self.pos, self.shape_ = np.zeros(3), shape
        p = yaml_params()
        self.box_ = (np.array([p[f"free_move.box.{a}_min_m"] for a in "xyz"]),
                     np.array([p[f"free_move.box.{a}_max_m"] for a in "xyz"]))

    def shape(self):
        return self.shape_

    def box(self):
        return self.box_

    def box_shape(self):
        return "rectangle"

    def rest_offset_from_anchor(self):
        return self.pos.copy()


class FakeRing:
    def __init__(self):
        self.shown, self._state = [], None

    def show(self, state, quarters=None, *, label=None, scale=1.0):
        self._state = state
        self.shown.append((state, round(scale, 3)))

    def reward(self, *, label=None):
        self.show("reward")

    def state(self):
        return self._state


def monitor(monkeypatch, **over):
    """The monitor on a fake arm and ring. Its marks go through a real ExperimentControl (inert pulser, as the
    orchestrator wires it: zones are sequenced reward events), so a zone pays unless Stop was accepted;
    the control is node.control."""
    import test_reward_burst as rb
    clock = Clock()
    monkeypatch.setattr(fa, "time", clock)
    params = {**yaml_params(), "subject": "M1", **over}
    node, arm, ring, marks = kit.FakeNode(params), FakeArm(), FakeRing(), []
    node.control = rb.control((4, 120, 1, 300))
    node.control.set_reward_events(("zone",), sequence=True)

    def mark(e, a=None):
        marks.append((e, a))
        return node.control.on_event(e, a)
    mon = fa.ForageMonitor(node, arm, ring, mark)
    return node, arm, ring, mon, marks, clock


def tick(node):
    for t in node.timers:
        t()


def test_a_search_with_the_warm_cue_a_reward_flash_and_the_end(monkeypatch):
    node, arm, ring, mon, marks, clock = monitor(monkeypatch, **{"forage.n_zones": 2, "forage.zone_radius_m": 0.02})
    assert mon.seed == fg.day_seed("M1") and len(mon.zones) == 2
    mon.pick(1)
    got, paid = [], []
    mon.start(paid.append, got.append)
    z0, z1 = mon.zones
    arm.pos = z0 + np.array([0, 0.03, 0.0])                    # near zone 0: inside the warm radius (5 cm)
    tick(node)
    assert ring.shown[-1] == ("warm", 1.0) and marks[-1][0] == "warm_on"
    arm.pos = z0.copy()
    tick(node)
    assert paid == [0] and ("zone", 0) in marks and ring.state() == "reward"     # the reward flash
    clock.t += 1.2
    arm.pos = np.zeros(3)
    tick(node)
    assert ring.state() == "off"                                                  # the flash is over
    arm.pos = z1.copy()
    tick(node)
    # Zone 1 came within 0.42 s of zone 0 (real time, in the control's queue: 120 ms pulse + 300 ms gap), so its
    # pulse is queued: the trial ends when it goes, with the white ring, not before.
    assert got == [] and paid == [0, 1] and ("zone", 1) in marks
    clock.t += 0.5
    tick(node)
    assert got == ["forage_done"]
    r = mon.result()
    assert r["found"] == [0, 1] and r["n_found"] == 2 and r["path_m"] > 0
    assert r["paid"] == [0, 1] and mon.last_paid()


def queued_monitor(monkeypatch, delay_ms, **over):
    """The monitor with a stand-in for the reward queue: every zone pays, its pulse delay_ms after it is earned (as
    when the previous zone's reward still holds the queue: ExperimentControl's `delay_ms`). A list gives each zone
    paid its own delay, in order."""
    clock = Clock()
    monkeypatch.setattr(fa, "time", clock)
    node, arm, ring, marks = kit.FakeNode({**yaml_params(), "subject": "M1", **over}), FakeArm(), FakeRing(), []

    def mark(e, a=None):
        marks.append((e, a))
        if e != "zone":
            return None
        delay = delay_ms.pop(0) if isinstance(delay_ms, list) else delay_ms
        return {"output": 4, "ms": 120, "count": 1, "gap_ms": 300, "delay_ms": delay}
    mon = fa.ForageMonitor(node, arm, ring, mark)
    return node, arm, ring, mon, marks, clock


def test_a_queued_zone_reward_lights_the_ring_with_its_pulse_not_before(monkeypatch):
    """Section 3, item 7 of the 2026-12-06 review: a zone earned while the previous zone's reward is still going
    gets its pulse and tone later; the white ring waits for them, then shows for REWARD_FLASH_SEC."""
    node, arm, ring, mon, marks, clock = queued_monitor(monkeypatch, 400.0, **{"forage.n_zones": 2,
                                                                            "forage.zone_radius_m": 0.02})
    mon.pick(1)
    got, paid = [], []
    mon.start(paid.append, got.append)
    arm.pos = mon.zones[0].copy()
    tick(node)
    assert paid == [0] and ("zone", 0) in marks and ring.state() != "reward"      # earned; its pulse is queued
    clock.t += 0.39
    tick(node)
    assert ring.state() != "reward"
    clock.t += 0.02                                                                  # the pulse goes (0.40 s)
    tick(node)
    assert ring.state() == "reward"
    clock.t += 0.98
    tick(node)
    assert ring.state() == "reward"                                                  # 1 s from the pulse ...
    clock.t += 0.03
    arm.pos = np.zeros(3)
    tick(node)
    assert ring.state() == "off" and got == []                                       # ... then over


def test_two_queued_zones_each_light_the_ring_with_their_own_pulse(monkeypatch):
    """Zone B found before zone A's queued pulse has gone: A's pulse still lights the ring (B's does not replace it),
    the ring is not white between the two flashes, and B's pulse lights it again for 1 s."""
    node, arm, ring, mon, marks, clock = queued_monitor(monkeypatch, [400.0, 1500.0], **{"forage.n_zones": 3,
                                                                                      "forage.zone_radius_m": 0.02})
    mon.pick(1)
    got, paid = [], []
    mon.start(paid.append, got.append)
    seen = []

    def at(t, pos=None):
        if pos is not None:
            arm.pos = pos.copy()
        clock.t = t
        tick(node)
        seen.append((t, ring.state() == "reward"))
    at(0.0, mon.zones[0])          # A: its pulse at 0.4 s
    at(0.1, mon.zones[1])          # B: its pulse at 1.6 s
    at(0.2, np.zeros(3))
    at(0.39)
    at(0.41)                       # A's pulse: white
    at(1.39)
    at(1.42)                       # A's second is over, B's pulse not yet: not white
    at(1.59)
    at(1.61)                       # B's pulse: white again
    at(2.58)
    at(2.62)
    assert paid == [0, 1] and got == []
    assert seen == [(0.0, False), (0.1, False), (0.2, False), (0.39, False), (0.41, True), (1.39, True),
                    (1.42, False), (1.59, False), (1.61, True), (2.58, True), (2.62, False)]


def test_the_last_zone_ends_the_trial_when_its_pulse_goes(monkeypatch):
    """The trial's end shows the white ring (reward_shown) until the arm leaves: with the last zone's pulse queued,
    forage_done waits for it, so that ring too comes with the juice."""
    node, arm, ring, mon, marks, clock = queued_monitor(monkeypatch, 300.0, **{"forage.n_zones": 1,
                                                                            "forage.zone_radius_m": 0.02})
    mon.pick(1)
    got, paid = [], []
    mon.start(paid.append, got.append)
    arm.pos = mon.zones[0].copy()
    tick(node)
    assert paid == [0] and got == [] and ring.state() != "reward"
    assert mon.all_found()                 # a time limit now is forage_done, not a miss (ForageRunner.timeout_outcome)
    clock.t += 0.31
    tick(node)
    assert got == ["forage_done"] and mon.last_paid() and not mon.all_found()


def test_an_unqueued_reward_lights_the_ring_at_once(monkeypatch):
    node, arm, ring, mon, marks, clock = queued_monitor(monkeypatch, 0.0, **{"forage.n_zones": 2,
                                                                          "forage.zone_radius_m": 0.02})
    mon.pick(1)
    mon.start(lambda i: None, lambda why: None)
    arm.pos = mon.zones[0].copy()
    tick(node)
    assert ring.state() == "reward"


def test_after_stop_a_zone_is_counted_with_no_reward_cue(monkeypatch):
    """Once Stop is accepted no reward goes out (ExperimentControl._cancel_rewards): a zone reached before the
    trial ends is still found and marked, but with no pulse, no reward tone and no white ring -- at the
    intermediate zone or the last one -- and the warm cue does not stay stuck on."""
    node, arm, ring, mon, marks, clock = monitor(monkeypatch, **{"forage.n_zones": 2, "forage.zone_radius_m": 0.02})
    mon.pick(1)
    got, paid = [], []
    mon.start(paid.append, got.append)
    node.control._cancel_rewards("STOP")                       # what Stop does to the rewards
    z0, z1 = mon.zones
    arm.pos = z0 + np.array([0, 0.03, 0.0])
    tick(node)
    assert ring.state() == "warm"
    arm.pos = z0.copy()
    tick(node)
    assert ("zone", 0) in marks and paid == [] and ring.state() == "off" and marks[-1][0] == "warm_off"
    assert ("reward", 1.0) not in ring.shown
    arm.pos = z1.copy()
    tick(node)
    assert got == ["forage_done"] and ("zone", 1) in marks and paid == []
    assert ("reward", 1.0) not in ring.shown and node.control._nsp.sent == []
    r = mon.result()
    assert r["found"] == [0, 1] and r["paid"] == [] and not mon.last_paid()


def test_the_last_zones_reward_cue_follows_its_reward(monkeypatch):
    """The trial's end (_end_trial, forage_done): the whole ring white only if the last zone paid. Zone and
    outcome events are the same either way, and no tone: the last zone's reward tone went with its pulse
    (test_reward_tone_with_pulse.py)."""
    import test_trial_guards as guards
    cls = guards._free_move_node_class(monkeypatch)
    for paid in (True, False):
        node = kit.node_of(cls)
        node._trial_ending = node._stopping = node._ended = node._lost = False
        node._snatch_sec = 0.5
        node.trial_count = 3
        node.task = guards._runner(node, "forage")
        node.control.pays.side_effect = lambda token: token == "zone"
        node.task.forage.last_paid.return_value = paid
        for name in guards.TASK_METHODS:
            setattr(node, name, getattr(cls, name).__get__(node))
        cls._end_trial(node, "forage_done")
        assert node.ring.reward.called is paid
        if not paid:
            node.ring.show.assert_called_with("off")
        node.reward_cue.start.assert_not_called()
        node.wrong_cue.start.assert_not_called()
        assert [c.args for c in node.recorder.mark.call_args_list][:2] == [("forage_done", None), ("trial_end", 3)]


def test_a_probe_ends_on_its_clock(monkeypatch):
    node, arm, ring, mon, marks, clock = monitor(monkeypatch, **{"probe.probability": 1.0, "probe.after_trial": 1})
    mon.pick(1)
    got = []
    mon.start(lambda i: None, got.append)
    arm.pos = mon.zones[0].copy()
    tick(node)
    assert not got and ("zone_enter", 0) in marks and not any(e == "zone" for e, _ in marks)
    clock.t += 20.5
    tick(node)
    assert got == ["probe_end"]


def test_needs_the_arena(monkeypatch):
    arm = FakeArm(shape="y")
    with pytest.raises(ValueError):
        fa.ForageMonitor(kit.FakeNode({**yaml_params(), "subject": "M1"}), arm, FakeRing(), lambda *a: None)


# ---------------------------------------------------------------- trials.csv / sessions.csv
def sidecar(k, outcome, found, times, probe=False):
    ev = lambda n, t, a=None: {"event": n, "arg": a, "t_wall": 1e9 + 100 * k + t}   # noqa: E731
    evs = [ev("trial_start", 0, k), ev("cue_go", 3)] + [ev("zone", 3 + t, i) for i, t in zip(found, times)]
    evs += [ev(outcome, 3 + (times[-1] if times else 20)), ev("trial_end", 30, k)]
    return {"experiment": "forage", "trial_index": k, "params": {"free_move.rail_axis": "frontal"},
            "forage": {"seed": 5, "space": "frontal", "shape": "ellipse", "zones": [[0, 0.08, 0], [0, -0.08, 0]],
                       "warm_factor": 1.0, "warm_brightness": 0.5, "probe": probe, "dwell_sec": 0.2},
            "forage_result": {"found": found, "n_found": len(found), "n_zones": 2, "t_zone_s": times,
                              "revisits": 1, "path_m": 0.4, "warm_on_s": 1.5}, "events": evs}


def test_columns_and_session(tmp_path):
    metas = [sidecar(1, "forage_done", [1, 0], [9.0, 14.0]), sidecar(2, "response_timeout", [0], [8.0]),
             sidecar(3, "forage_done", [0, 1], [3.0, 5.0]), sidecar(4, "probe_end", [], [], probe=True)]
    row = ot.trial_row(metas[0])
    assert (row["paradigm"], row["arena"], row["n_found"], row["all_found"], row["found_order"]) == \
        ("plane", "ellipse", 2, 1, "1 0")
    assert (row["t_first_s"], row["t_all_s"], row["success"], row["revisits"]) == (9.0, 14.0, 1, 1)
    probe = ot.trial_row(metas[3])
    assert (probe["probe"], probe["all_found"], probe["success"]) == (1, "", "")
    run = tmp_path / "expt_f"
    run.mkdir()
    for m in metas:
        (run / f"t{m['trial_index']}.meta.json").write_text(json.dumps(m))
        ot.append_trial(run, m)
    s = ot.session_row(run)
    assert (s["n_searches"], s["pct_all_found"], str(s["seed"])) == (3, 66.7, "5")


# ---------------------------------------------------------------- the card and the live settings
def test_card_and_live_settings():
    experiments = pytest.importorskip("experiments")
    e = experiments.BY_KEY["forage"]
    assert e.group == "search" and e.paradigm_param == "free_move.rail_axis"
    assert [k for k, _ in e.paradigms] == ["frontal", "none"]
    for name in ("forage.dwell_sec", "forage.time_limit_sec", "warm.mode", "warm.fade_trials", "probe.probability"):
        assert live_params.is_live("forage", name), name
    for name in ("forage.seed", "forage.n_zones", "forage.zone_radius_m", "free_move.box.shape"):
        assert not live_params.is_live("forage", name), name               # the environment is the session's
    assert live_params.check_value("free_move.box.shape", "ellipse") is None
    assert live_params.check_value("warm.mode", "sometimes") is not None
    # Rig results 2026-12-07, follow-up 6: the probe's start trial and length sit beside its chance on the Task pane
    assert {"probe.probability", "probe.after_trial", "forage.probe_sec"} <= set(e.task_settings)
    for name in ("probe.after_trial", "forage.probe_sec"):
        assert live_params.is_live("forage", name) and experiments.LABELS.get(name), name


# ---------------------------------------------------------------- the probe's clock in the orchestrator
class FakeWait:
    """The orchestrator's response_timeout (a WaitAction) on the test's clock."""

    def __init__(self, clock, on_complete):
        self.clock, self.on_complete, self.dur, self.until = clock, on_complete, None, None

    def set_duration(self, sec):
        self.dur = float(sec)

    def duration_sec(self):
        return self.dur

    def start(self):
        self.until = self.clock.t + self.dur

    def stop(self):
        self.until = None

    def poll(self):
        if self.until is not None and self.clock.t >= self.until:
            self.until = None
            self.on_complete()


def orchestrated(monkeypatch, **over):
    """A real ForageMonitor under the Free Move orchestrator's own trial methods (the rest mocked)."""
    from unittest.mock import Mock
    from test_trial_guards import _free_move_node_class, _runner
    cls = _free_move_node_class(monkeypatch)
    fnode, arm, ring, mon, marks, clock = monitor(monkeypatch, **over)
    node = kit.node_of(cls)
    node.has_parameter, node.get_parameter = fnode.has_parameter, fnode.get_parameter
    node.task = _runner(node, "forage", monitor=mon)
    node._stopping = node._trial_ending = node._lost = False
    node._snatch_sec = 0.5
    node._cal_rec, node._off_at, node._session_sec = None, "go", 0
    node.control.pays.return_value = False
    node._trial_over = Mock()
    for name in ("_response_limit", "_choice_on", "_keep_lit", "on_go_complete", "on_response_timeout", "_on_task",
                 "_end_trial"):
        setattr(node, name, getattr(cls, name).__get__(node))
    node.response_timeout = FakeWait(clock, node.on_response_timeout)
    node.response_timeout.set_duration(fnode.params["forage.time_limit_sec"])   # as the node's constructor
    return node, fnode, arm, mon, clock


def test_a_probe_longer_than_the_search_limit_ends_on_its_own_clock(monkeypatch):
    """forage.time_limit_sec 10 s, forage.probe_sec 20 s: the probe runs 20 s and ends `probe_end`, the next
    search is still limited to 10 s, and every timer of an ended trial is stopped."""
    node, fnode, arm, mon, clock = orchestrated(monkeypatch, **{
        "forage.time_limit_sec": 10.0, "forage.probe_sec": 20.0, "probe.probability": 1.0, "probe.after_trial": 1})
    assert live_params.check_value("forage.time_limit_sec", 10.0) is None
    assert live_params.check_value("forage.probe_sec", 20.0) is None
    wait = node.response_timeout

    def trial(k, probe):
        node._trial_ending = False
        node._trial_over.reset_mock()
        fnode.params["probe.probability"] = 1.0 if probe else 0.0
        mon.reload()
        assert mon.pick(k).probe is probe
        node.on_go_complete()

    def run_to(t, forage_first=False):
        clock.t = t
        for step in ((lambda: tick(fnode), wait.poll) if forage_first else (wait.poll, lambda: tick(fnode))):
            step()

    t0 = clock.t
    trial(1, probe=True)
    assert wait.dur == 20.0                                # the probe's length, not the search limit
    arm.pos = mon.zones[0].copy()
    run_to(t0 + 10.5)                                      # past the search limit: the probe goes on
    node._trial_over.assert_not_called()
    run_to(t0 + 20.0)                                      # its deadline: the response timer fires first
    node._trial_over.assert_called_once_with("probe_end", None)
    assert wait.until is None and mon.plan is None         # its timer and the search stopped
    assert node.recorder.annotate.call_args.kwargs["forage_result"]["n_found"] == 0   # a probe pays nothing

    t0 = clock.t
    arm.pos = np.zeros(3)
    trial(2, probe=False)
    assert wait.dur == 10.0                                # a normal search: back to its limit
    run_to(t0 + 10.0)
    node._trial_over.assert_called_once_with("response_timeout", None)

    t0 = clock.t
    trial(3, probe=True)
    run_to(t0 + 20.0, forage_first=True)                   # the monitor's own probe clock first
    node._trial_over.assert_called_once_with("probe_end", None)
    assert wait.until is None
    run_to(t0 + 40.0)
    node._trial_over.assert_called_once()                  # nothing left to end the trial twice


def test_probes_are_left_out_of_success_rates_even_when_an_older_one_timed_out(tmp_path):
    """Before the probe had its own clock, a probe longer than the search limit ended `response_timeout`
    (success 0 in trials.csv). Its outcome stays as recorded; success rates leave it out."""
    old_probe = sidecar(2, "response_timeout", [], [], probe=True)
    row = ot.trial_row(old_probe)
    assert (row["outcome"], row["probe"], row["success"]) == ("response_timeout", 1, "")
    rows = [ot.trial_row(sidecar(1, "forage_done", [1, 0], [9.0, 14.0])), {**row, "success": 0},   # as written then
            ot.trial_row(sidecar(3, "response_timeout", [0], [8.0])),
            {**ot.trial_row(sidecar(4, "probe_end", [], [], probe=True)), "probe": ""}]             # no probe column
    s = ot.summarize("expt_f", rows, {}, {})
    assert (s["n_monkey_trials"], s["n_probes"], s["n_completed"], s["pct_completed"], s["n_searches"]) == \
        (2, 2, 1, 50.0, 2)
    assert [r["outcome"] for r in rows] == ["forage_done", "response_timeout", "response_timeout", "probe_end"]

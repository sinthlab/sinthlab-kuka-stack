"""Regression cases for choice deadlines, force release and first-run preflight."""
import sys
import threading
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

import test_centre_out_monitor as stubs
from sinthlab_bringup.helpers import live_params, smartpad_link
from sinthlab_bringup.helpers.start_grid import StartGrid
from sinthlab_bringup.helpers.stiffness_profiles import SMARTPAD_PROFILES, required_profile

ROOT = Path(__file__).resolve().parents[2]


def test_release_requires_continuous_post_outcome_samples(monkeypatch):
    import geometry_msgs.msg as msg
    monkeypatch.setattr(msg, "WrenchStamped", object, raising=False)
    from sinthlab_bringup.actions import force_release_waiter as release
    node = stubs.FakeNode({"update_rate": 100, "release_force_threshold_newton": 3,
                           "release_duration_sec": 1, "debug_log_enabled": False, "debug_log_rate_hz": 0})
    node.create_subscription = Mock()
    done = Mock()
    waiter = release.ForceReleaseWaiter(node, on_complete=done)
    def sample(t, x=0):
        monkeypatch.setattr(release.time, "monotonic", lambda: t)
        waiter._on_wrench(SimpleNamespace(wrench=SimpleNamespace(force=SimpleNamespace(x=x, y=0, z=0))))
    sample(0)
    waiter.start()
    sample(1)
    sample(3)  # stale low reading cannot count the gap
    for i in range(1, 96):
        sample(3 + i / 100)
    sample(3.96, 5)  # grasp breaks the low interval
    for i in range(100):
        sample(4 + i / 100)
    done.assert_not_called()
    sample(5)
    sample(5.01)
    done.assert_called_once()


def test_full_cabinet_diagonal_and_report_age(monkeypatch):
    link = smartpad_link.SmartPadLink.__new__(smartpad_link.SmartPadLink)
    link._lock = threading.Lock()
    link._last_report = 10
    monkeypatch.setattr(smartpad_link.time, "monotonic", lambda: 11)
    expected = SMARTPAD_PROFILES[required_profile("n_choice")]
    for settings in [None, {}, {"stiffness": SMARTPAD_PROFILES["Uniform 1000"]}]:
        link._settings = settings
        assert link.stiffness_problem(expected)
    link._settings = {"stiffness": expected}
    assert link.stiffness_problem(expected) is None
    monkeypatch.setattr(smartpad_link.time, "monotonic", lambda: 14)
    assert link.stiffness_problem(expected)


def test_geometry_edits_check_both_sides_of_each_constraint():
    rays = {"free_move.rail_axis": "rays", "free_move.ray_length_m": .02, "n_choice.end_tol_m": .015}
    assert live_params.check_value("n_choice.end_tol_m", .02, rays)
    assert live_params.check_value("free_move.ray_length_m", .02, {**rays, "n_choice.end_tol_m": .03})
    plane = {"free_move.rail_axis": "frontal", "free_move.box.preset": "standard", "centre_out.free_reach_m": .12}
    assert live_params.check_value("free_move.box.preset", "most_x", plane)
    assert live_params.check_value("centre_out.free_reach_m", .2, plane)
    assert live_params.choice_geometry_problem(plane) is None


def test_directed_rail_rejects_shallow_elbow_inside_segment():
    grid = StartGrid.__new__(StartGrid)
    grid._fk = lambda q: np.eye(4)
    grid.margin_deg = lambda q: 40
    grid.sigma_min = lambda q: .2
    def ik(q, pos, rot):
        q = q.copy()
        if .019 < pos[1] < .021:
            q[3] = np.radians(25)
        return q, 0
    grid.ik = ik
    assert "straightens the elbow" in grid.directed_rail_problem(
        [0, 0, 0, 65, 0, 0, 0], np.array([0, 1, 0]), 0, .07)


def test_existing_rail_yaml_keeps_both_halves_open():
    node, arm, _ = stubs.horizontal(target="cued")
    del node.params["centre_out.max_repeats"]
    monitor = stubs.CentreOutMonitor(node, arm)
    monitor.pick_target()
    assert monitor.open_span() is None
    assert monitor._picker.max_repeats == 0


@pytest.mark.parametrize("ending,valid", [("choice", True), ("response_timeout", True),
                                          ("smartpad_mismatch", True), ("missing_end", False)])
def test_n_choice_recording_endings(ending, valid, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "analysis"))
    import validate_recording as validator
    events = ["trial_start", "at_start", "fixture_active"]
    meta = {}
    if ending != "smartpad_mismatch":
        events += ["cue_go", "armed"]
        meta["n_choice"] = {"p": {"right": .9, "left": .9}}
    events += ["choice" if ending == "missing_end" else ending]
    if ending != "missing_end":
        events += ["trial_end"]
    report = validator.Report("sample")
    validator.check_admittance_events(report, "n_choice", events, meta)
    assert (not report.bad) == valid


@pytest.mark.parametrize("exp,meta", [
    ("move_free", {"free_reach": {"cue": "cued", "direction": "up"}}),
    ("chained_reach", {"chain": {"first": "right", "second": "up", "mode": "felt_l"}})])
def test_cued_tasks_mark_the_target_before_the_go(exp, meta, monkeypatch):
    """The orchestrator marks `target` at the end of the quiet window, before go.start() records cue_go."""
    monkeypatch.syspath_prepend(str(ROOT / "analysis"))
    import validate_recording as validator
    events = ["trial_start", "at_start", "fixture_active", "target", "cue_go", "armed", "reach", "trial_end"]
    report = validator.Report("sample")
    validator.check_admittance_events(report, exp, events, meta)
    assert not report.bad
    late = ["trial_start", "at_start", "fixture_active", "cue_go", "target", "armed", "reach", "trial_end"]
    report = validator.Report("sample")
    validator.check_admittance_events(report, exp, late, meta)
    assert report.bad


def _free_move_node_class(monkeypatch):
    """The Free Move orchestrator's class, its hardware actions substituted."""
    import importlib.util
    from unittest.mock import MagicMock
    for module in ("actions.move_to_position_joint_space", "actions.park_move", "actions.switch_controller",
                   "actions.safety_stop_monitor", "actions.force_release_waiter", "actions.audio_cue",
                   "actions.visual_cue", "actions.ring_state_cue", "actions.quiet_gate", "actions.trial_recorder",
                   "helpers.experiment_control"):
        monkeypatch.setitem(sys.modules, "sinthlab_bringup." + module, MagicMock())
    path = ROOT / "sinthlab_bringup/orchestrators/free_move_orchestrator.py"
    spec = importlib.util.spec_from_file_location("trial_timeout_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.FreeMoveOrchestratorNode


def test_snatch_parks_after_the_outcome_cue_without_waiting_for_release(monkeypatch):
    """force_release.snatch: the reward and its cue, snatch_after_sec, then the quick retreat to park."""
    from unittest.mock import call
    cls = _free_move_node_class(monkeypatch)
    node = Mock()
    node._trial_ending = node._stopping = node._ended = False
    node._snatch_sec = 0.5
    node.trial_count = 4
    node.centre_out = Mock(enabled=True)
    node.centre_out.mode.return_value = "either"
    node.n_choice = node.long_move = node.free_reach = node.forage = None
    node.control.pays.return_value = True
    for name in ("_choice_on", "_centre_out_on", "_n_choice_on", "_end_trial", "_trial_over", "_mark_end",
                 "_play_outcome_tone"):
        setattr(node, name, getattr(cls, name).__get__(node))
    cls.on_reach(node, "right", True)
    node.ring.reward.assert_called_once()                 # the reward cue shows during the hold
    node.reward_cue.start.assert_not_called()             # its tone went with the pulse (test_reward_tone_with_pulse.py)
    node.wrong_cue.start.assert_not_called()
    node.snatch_wait.set_duration.assert_called_once_with(0.5)
    node.snatch_wait.start.assert_called_once()
    node.switch_to_joint.start.assert_not_called()        # not before the hold is up
    assert node.recorder.mark.call_args_list[-1] == call("snatch_wait", 0.5)
    cls.on_snatch(node)
    node.ring.show.assert_called_with("off")
    node.move_park.retreat.assert_called_once()
    node.switch_to_joint.start.assert_called_once()
    assert node.recorder.mark.call_args_list[-1] == call("snatch")
    node._stopping = True                                 # Stop during the hold: _stop_now has it in hand
    node.switch_to_joint.start.reset_mock()
    cls.on_snatch(node)
    node.switch_to_joint.start.assert_not_called()


@pytest.mark.parametrize("task", ["n_choice", "colour_rule", "move_horizontal"])
def test_choice_deadline_holds_then_snatches(task, monkeypatch):
    """Exercise the orchestrator callbacks, substituting the hardware actions at their boundaries."""
    import importlib.util
    from unittest.mock import MagicMock, call
    for module in ("actions.move_to_position_joint_space", "actions.park_move", "actions.switch_controller",
                   "actions.safety_stop_monitor", "actions.force_release_waiter", "actions.audio_cue",
                   "actions.visual_cue", "actions.ring_state_cue", "actions.quiet_gate", "actions.trial_recorder",
                   "helpers.experiment_control"):
        monkeypatch.setitem(sys.modules, "sinthlab_bringup." + module, MagicMock())
    path = ROOT / "sinthlab_bringup/orchestrators/free_move_orchestrator.py"
    spec = importlib.util.spec_from_file_location("trial_timeout_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    cls = module.FreeMoveOrchestratorNode
    node = Mock()
    node._trial_ending = node._stopping = node._ended = False
    node._snatch_sec = 0.5                   # the snatch: the hold, then park (no release wait any more)
    node.trial_count = 2
    node.centre_out = None if task == "n_choice" else Mock(enabled=True)
    node.n_choice = Mock() if task == "n_choice" else None
    node.long_move = None
    node.response_timeout.duration_sec.return_value = 30
    node.control.pays.return_value = False   # a time-out pays nothing
    for name in ("_choice_on", "_centre_out_on", "_n_choice_on", "_end_trial", "_trial_over", "_mark_end",
                 "_play_outcome_tone"):
        setattr(node, name, getattr(cls, name).__get__(node))
    node._probe_on = lambda: False           # not a Foraging probe (its own clock: test_forage.py)
    cls.on_response_timeout(node)
    cls.on_response_timeout(node)  # duplicate notification
    assert node.recorder.mark.call_args_list == [
        call("response_timeout", None), call("trial_end", 2), call("snatch_wait", 0.5)]
    node.snatch_wait.start.assert_called_once()
    node.switch_to_joint.start.assert_not_called()
    node.reward_cue.start.assert_not_called()             # a time-out: no tone
    node.wrong_cue.start.assert_not_called()
    assert not hasattr(cls, "on_force_released")
    cls.on_snatch(node)
    node.switch_to_joint.start.assert_called_once()
    cls.on_switched_to_joint(node)
    node.move_park.start.assert_called_once()


# ---------------------------------------------------------------- missed choice with the shipped snatch on
CUED_CONFIGS = ("pretrain_move_horizontal.yaml", "pretrain_move_vertical.yaml", "pretrain_move_rails.yaml",
                "pretrain_move_free.yaml")
TRIAL_END = ("_choice_on", "_centre_out_on", "_n_choice_on", "_free_reach_on", "_forage_on", "_maze_on", "_chain_on",
             "_end_trial", "_trial_over", "_mark_end", "_read_trial_end", "on_response_timeout", "on_reach",
             "on_free_reach", "on_forage_done", "on_snatch", "on_force_released", "on_switched_to_joint",
             "on_park_complete", "_stop_now", "on_session_over", "_play_outcome_tone")
OPTIONAL = ("_probe_on",)    # the real method where the orchestrator has it: a Mock's would be truthy


def _shipped(name):
    import yaml
    from test_switch_rails import flat
    return flat(next(iter(yaml.safe_load((ROOT / "sinthlab_bringup/config" / name).read_text()).values()))
                ["ros__parameters"])


def _trial_node(monkeypatch, config="pretrain_move_horizontal.yaml", task="centre_out", mode="cued"):
    """The Free Move orchestrator's trial-end callbacks on a node with the shipped settings, its hardware
    actions mocked at their boundaries, in the middle of a trial (armed, waiting for the choice)."""
    cls = _free_move_node_class(monkeypatch)
    params = _shipped(config)
    node = Mock()
    node.has_parameter = lambda n: n in params
    node.get_parameter = lambda n: SimpleNamespace(value=params[n])
    for name in TRIAL_END + OPTIONAL:
        if hasattr(cls, name):
            setattr(node, name, getattr(cls, name).__get__(node))
    node._read_trial_end()                                # the shipped snatch: on, 0.5 s
    node._trial_ending = node._stopping = node._ended = node._calibrating = False
    node.trial_count = 7
    node.centre_out = node.n_choice = node.long_move = node.free_reach = node.forage = node.maze = None
    node.chain = node.haptic = None
    if task == "centre_out":
        node.centre_out = Mock(enabled=True)
        node.centre_out.mode.return_value = mode
    elif task == "free_reach":
        node.free_reach = Mock()
    elif task == "forage":
        node.forage = Mock(plan=None)
    node.response_timeout.duration_sec.return_value = params.get("response_timeout_sec", 30.0)
    node.control.pays.side_effect = lambda token: token in ("reach", "choice", "goal", "zone")
    node.control.stop_token.return_value = "stop_requested"
    for action in (node.move_park, node.switch_to_joint, node.switch_to_fixture, node.move_to_start):
        action.active.return_value = False
    node.move_park.cancel_hold.return_value = False
    return node


def _marks(node):
    return [c.args[0] for c in node.recorder.mark.call_args_list]


@pytest.mark.parametrize("config", CUED_CONFIGS)
def test_a_missed_choice_is_snatched_too(config, monkeypatch):
    """No trial waits for the hand to let go (2026-12-04): a choice window that runs out holds for
    force_release.snatch_after_sec (0.5 s), silent, then the arm leaves at the quick retreat's speed."""
    task = "free_reach" if config == "pretrain_move_free.yaml" else "centre_out"
    node = _trial_node(monkeypatch, config, task)
    assert node._snatch_sec == 0.5                        # the shipped hold
    node.on_response_timeout()
    node.on_response_timeout()                            # a duplicate (late) timer callback: nothing more
    assert _marks(node) == ["response_timeout", "trial_end", "snatch_wait"]
    node.snatch_wait.set_duration.assert_called_once_with(0.5)
    node.snatch_wait.start.assert_called_once()
    node.switch_to_joint.start.assert_not_called()        # held for the snatch's hold first
    node.move_park.penalize.assert_not_called()
    node.reward_cue.start.assert_not_called()             # a time-out is silent (helpers/standard_cues.py)
    node.wrong_cue.start.assert_not_called()
    node.ring.show.assert_called_with("off")
    node.on_reach("left", True)                           # a reach reported after the time-out: ignored
    assert node.recorder.mark.call_count == 3
    node.on_snatch()                                      # the hold is over: leave, apple or not
    node.move_park.retreat.assert_called_once()
    node.switch_to_joint.start.assert_called_once()
    node.on_switched_to_joint()
    node.on_park_complete()
    node.recorder.stop_and_save.assert_called_once()
    node.control.begin_trial.assert_called_once()


@pytest.mark.parametrize("token", ["stop_requested", "paused"])
def test_stop_or_pause_during_a_missed_choice_snatch_hold(token, monkeypatch):
    node = _trial_node(monkeypatch)
    node.control.stop_token.return_value = token
    node.on_response_timeout()
    node.snatch_wait.start.assert_called_once()
    node._stop_now()
    node.snatch_wait.stop.assert_called_once()
    node.switch_to_joint.start.assert_called_once()       # straight to park
    assert _marks(node) == ["response_timeout", "trial_end", "snatch_wait", token]
    node.on_snatch()                                      # the hold's timer firing late: Stop already parks
    node.on_response_timeout()
    node.switch_to_joint.start.assert_called_once()
    node.move_park.retreat.assert_not_called()
    assert _marks(node)[-1] == token


def test_successful_reach_still_snatches_with_the_shipped_settings(monkeypatch):
    node = _trial_node(monkeypatch, mode="either")
    node.on_reach("right", True)
    assert _marks(node) == ["reach", "trial_end", "snatch_wait"]
    node.ring.reward.assert_called_once()
    node.reward_cue.start.assert_not_called()             # the reward starts its tone (test_reward_tone_with_pulse.py)
    node.snatch_wait.set_duration.assert_called_once_with(0.5)
    node.snatch_wait.start.assert_called_once()
    node.force_release.start.assert_not_called()
    node.on_response_timeout()                            # the deadline's timer firing after the outcome
    node.force_release.start.assert_not_called()
    node.on_snatch()
    node.move_park.retreat.assert_called_once()
    node.switch_to_joint.start.assert_called_once()


def test_wrong_single_choice_still_parks_at_once(monkeypatch):
    node = _trial_node(monkeypatch, mode="cued")
    node.on_reach("left", False)
    assert _marks(node) == ["reach_wrong", "trial_end"]
    node.move_park.penalize.assert_called_once_with(0.0)  # the quick retreat, centre_out.wrong_timeout_sec 0
    node.switch_to_joint.start.assert_called_once()
    node.force_release.start.assert_not_called()
    node.snatch_wait.start.assert_not_called()


def test_foraging_probe_end_is_snatched_too(monkeypatch):
    node = _trial_node(monkeypatch, "pretrain_move_horizontal.yaml", task="forage")
    node.on_forage_done("probe_end")
    node.snatch_wait.start.assert_called_once()
    node.on_forage_done("forage_done")                    # nothing after the outcome
    node.snatch_wait.start.assert_called_once()


def test_free_session_without_movement_still_parks_at_once(monkeypatch):
    """No choice task: a session nobody moved in times out without a release wait, snatch or not."""
    node = _trial_node(monkeypatch, task=None)
    node.admittance.max_excursion_m.return_value = 0.0
    node.on_response_timeout()
    assert _marks(node) == ["response_timeout", "trial_end"]
    node.switch_to_joint.start.assert_called_once()
    node.force_release.start.assert_not_called()
    node.snatch_wait.start.assert_not_called()
    node.admittance.max_excursion_m.return_value = 0.2    # moved: the session runs on, nothing happens
    node2 = _trial_node(monkeypatch, task=None)
    node2.admittance.max_excursion_m.return_value = 0.2
    node2.on_response_timeout()
    assert _marks(node2) == []


@pytest.mark.parametrize("ending, snatched", [("response_timeout", True), ("probe_end", True), ("reach", True),
                                              ("early_touch", False)])
def test_the_simulator_snatches_as_the_orchestrator_does(ending, snatched, monkeypatch):
    """Demo mode follows the orchestrator: a missed choice is snatched too; an early touch parks at once."""
    sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))
    import ros_bridge as rb
    bridge = rb.DemoBridge(lambda status: None)            # no run thread: one trial, driven by hand
    bridge._run_id, bridge._trial, bridge._meta, bridge._run, bridge._subject = 1, 1, None, "run", "demo"
    bridge._stopped = bridge._paused = bridge._stop_now = bridge._in_trial = False
    bridge._exp, bridge._params = SimpleNamespace(key="pretrain_move_horizontal", node="free_move_orchestrator"), {}
    bridge._effective = {"force_release.snatch_after_sec": 0.5}
    bridge.trial_rows, bridge._metas = [], []
    monkeypatch.setattr(rb.ex.outcome_tables, "trial_row", lambda meta, run: {})
    monkeypatch.setattr(bridge, "_sleep", lambda run_id, sec: True)
    monkeypatch.setattr(bridge, "_publish", lambda: None)
    phases = []
    real = bridge._phase_to
    monkeypatch.setattr(bridge, "_phase_to", lambda phase, arg=None, log=None: (phases.append(phase),
                                                                                  real(phase, arg, log)))

    def body(run_id):
        bridge._phase_to("trial_start", 1)
        bridge._phase_to(ending)
        return True
    monkeypatch.setattr(bridge, "_trial_body", body)
    assert bridge._trial_once(1)
    assert ("snatch_wait" in phases) is snatched
    assert phases[-1] == "recover_start"


def test_trial_guard_still_checks_the_cabinet_report(monkeypatch):
    """The dashboard now refuses a profile the guard rejects (stiffness_profiles.task_settings_problem); the
    guard itself still checks the cabinet's own report before every go cue, with the same requirement."""
    import time
    from sinthlab_bringup.helpers.stiffness_profiles import GUARD_PARAM
    cls = _free_move_node_class(monkeypatch)
    link = smartpad_link.SmartPadLink.__new__(smartpad_link.SmartPadLink)
    link._lock = threading.Lock()

    def guard(experiment, reported, need=1000.0):
        link._settings, link._last_report = {"stiffness": SMARTPAD_PROFILES[reported]}, time.monotonic()
        node = stubs.FakeNode({GUARD_PARAM: need})
        node.experiment, node.control, node._end_trial = experiment, Mock(), Mock()
        node.control.smartpad.return_value = link
        return cls._smartpad_ok(node), node

    ok, node = guard("move_horizontal", "Z lock 2500, X/Y 1000, rot 120")
    assert ok and not node._end_trial.called
    ok, node = guard("move_horizontal", "Uniform 1000")
    assert not ok
    node._end_trial.assert_called_once_with("smartpad_mismatch")
    ok, _ = guard("free_move", "Uniform 1000")
    assert ok
    ok, node = guard("move_horizontal", "Z lock 2500, X/Y 1000, rot 120", need=400.0)
    assert not ok and "disagrees" in node.control.hold.call_args.args[0]
    ok, node = guard("move_horizontal", "Uniform 100", need=0.0)          # guard off
    assert ok and not node.control.smartpad.called


def _outcome_node(cls, *, mode="either", n_choice=False, paid=False):
    node = Mock()
    node._trial_ending = node._stopping = node._ended = False
    node._snatch_sec = 0.5
    node.trial_count = 3
    node.centre_out = None if n_choice else Mock(enabled=True)
    if node.centre_out is not None:
        node.centre_out.mode.return_value = mode
    node.n_choice = Mock() if n_choice else None
    node.long_move = node.free_reach = node.forage = node.maze = None
    node.control.pays.return_value = paid
    node.has_parameter.return_value = False   # centre_out.wrong_timeout_sec absent: no time-out at park
    for name in ("_choice_on", "_centre_out_on", "_n_choice_on", "_end_trial", "_trial_over", "_mark_end",
                 "_play_outcome_tone"):
        setattr(node, name, getattr(cls, name).__get__(node))
    return node


@pytest.mark.parametrize("case", ["cued_wrong", "rule_wrong", "n_choice_unpaid", "n_choice_paid", "reach_paid"])
def test_a_choice_plays_the_reward_or_the_wrong_choice_tone(case, monkeypatch):
    """helpers/standard_cues.py: the reward tone with a reward; the wrong-choice tone for a choice not paid --
    a wrong reach (cued, one choice parks at once; the colour rule holds, then snatches) or an N-Choice ray that
    did not pay. The reward tone is the reward's own, started with its pulse in the outcome's mark
    (test_reward_tone_with_pulse.py), so the orchestrator never starts it here."""
    cls = _free_move_node_class(monkeypatch)
    paid = case.endswith("paid") and not case.endswith("unpaid")
    node = _outcome_node(cls, mode={"cued_wrong": "cued", "rule_wrong": "rule"}.get(case, "either"),
                         n_choice=case.startswith("n_choice"), paid=paid)
    if node.n_choice is not None:
        cls.on_choice(node, "left", paid)
    else:
        cls.on_reach(node, "left", paid)
    node.reward_cue.start.assert_not_called()
    assert node.wrong_cue.start.call_count == (0 if paid else 1)
    if paid:
        node.ring.reward.assert_called_once()
    else:
        node.ring.show.assert_called_with("off")       # no reward: the ring dark
    if case == "cued_wrong":                            # parks at once, no hold
        node.switch_to_joint.start.assert_called_once()
        node.snatch_wait.start.assert_not_called()
    else:                                               # the hold, then the snatch
        node.snatch_wait.start.assert_called_once()


def test_a_session_end_leaves_the_reward_tone_to_the_reward(monkeypatch):
    """A paid session end no longer plays the reward tone as the arm leaves (2026-12-04, Zach): the reward starts it
    with the pulse, at the outcome (test_reward_tone_with_pulse.py). Nothing here starts it, paid or not."""
    cls = _free_move_node_class(monkeypatch)
    for paid in (True, False):                          # session_sec run out; with Long moves it pays nothing
        node = _outcome_node(cls, paid=paid)
        node.centre_out = None
        node._end_trial("session_end")
        cls.on_switched_to_joint(node)
        node.move_park.start.assert_called_once()
        node.reward_cue.start.assert_not_called()
        node.wrong_cue.start.assert_not_called()


def test_first_move_checks_the_measured_elbow_not_the_report():
    """smartpad_link.first_move_check: the MEASURED A4 decides; the report only goes into the reason."""
    check = smartpad_link.first_move_check
    assert check(None, "elbow_pos") == ("wait", "")
    assert check(float("nan"), "elbow_pos")[0] == "wait"
    verdict, why = check(94.0, "elbow_pos", "the SmartPad report from 172.31.1.147, 0.4 s ago says park elbow_pos")
    assert verdict == "go" and "0.4 s ago" in why
    assert check(-96.0, "elbow_neg")[0] == "go"
    # The arm on the other side: refused whatever the report says, and with no report at all.
    for report in ("the SmartPad report from 10.0.0.9 says park elbow_pos", "no SmartPad report (cannot listen)", ""):
        verdict, why = check(-95.0, "elbow_pos", report)
        assert verdict == "refuse" and "elbow_neg" in why and smartpad_link.RESTART_HINT in why and report in why
    assert check(4.0, "elbow_pos")[0] == "refuse"           # nearly straight: no first move from there
    assert check(-9.0, "elbow_neg")[0] == "refuse"


def test_report_described_with_sender_age_and_reason():
    d = smartpad_link.describe_report
    assert "cannot listen on UDP 30001" in d({"received": False, "reason": "cannot listen on UDP 30001"}, None)
    text = d({"received": True, "from": "172.31.1.147", "settings": {"park": "elbow_neg"}}, 1.25)
    assert "172.31.1.147" in text and "1.2 s ago" in text and "park elbow_neg" in text
    assert "before the per-task park" in d({"received": True, "from": "x", "settings": {}}, 0.1)


class _Control:
    def __init__(self):
        self.events, self.refused, self._stopped, self._paused = [], [], False, False

    def on_event(self, token, arg=None):
        self.events.append(token)

    def refuse_first_move(self, why):
        self.refused.append(why)

    def halted(self):
        return self._stopped or self._paused

    def stopped(self):
        return self._stopped


def _first_move_park(monkeypatch, park_a4=95.0):
    import test_early_touch_flash as flash
    flash._ros_stand_ins()
    from sinthlab_bringup.actions import park_move as pm

    class Node(flash._Node):
        def __init__(self, **params):
            super().__init__(**params)
            self.timers, self.destroyed = [], []

        def create_timer(self, period, fn):
            self.timers.append(fn)
            return fn

        def destroy_timer(self, t):
            self.destroyed.append(t)

    p = pm.ParkMove.__new__(pm.ParkMove)                 # without __init__'s robot model and pose checks
    p._node = Node(**{"move_to_park.target_joint_position": [0, 45, 0, park_a4, 0, 90, 0]})
    p._speed_scale, p._first_scale, p._penalty, p._retreat, p._scale_after = 1.0, 0.5, 0.0, False, None
    p._on_first, p._after, p._init, p._q_meas_completion = None, lambda: None, False, np.zeros(7)
    link = Mock()
    link.snapshot.return_value = {"received": False, "reason": "no report from the SmartPad app yet"}
    link.report_age.return_value = None
    monkeypatch.setattr(pm.SmartPadLink, "get", classmethod(lambda cls, log: link))
    starts = []
    monkeypatch.setattr(pm.MoveToPositionJointSpace, "start", lambda self: starts.append(self._speed_scale))
    return p, starts


def _arm_at(p, a4_deg):
    p._init, p._q_meas_completion = True, np.radians([0, 45, 0, a4_deg, 0, 90, 0])


def test_first_move_waits_for_the_joint_state_then_goes_on_the_right_side(monkeypatch):
    p, starts = _first_move_park(monkeypatch)
    c, parked = _Control(), Mock()
    p.start_first(parked, c)
    assert starts == [] and len(p._node.timers) == 1 and p.active()   # a Stop now runs no park move of its own
    _arm_at(p, 94.0)                                     # the app's elbow-positive park, no report at all
    p._node.timers[0]()
    assert starts == [0.5] and c.events == ["parking"] and p._node.destroyed == p._node.timers and not c.refused
    p._done()
    parked.assert_called_once()


def test_first_move_refused_when_the_arm_is_on_the_other_side(monkeypatch):
    p, starts = _first_move_park(monkeypatch)
    _arm_at(p, -95.0)                                    # an older app, or one started for Apple Pluck
    c, parked = _Control(), Mock()
    p.start_first(parked, c)
    assert starts == [] and not parked.called and c.events == []
    assert "restart the SmartPad app" in c.refused[0] and "no report from the SmartPad app yet" in c.refused[0]


def test_stop_or_pause_during_the_wait_holds_without_moving(monkeypatch):
    """Review #39: a Stop during the wait used to let the first move start afterwards."""
    p, starts = _first_move_park(monkeypatch)            # Stop before any joint state: hold, no move
    c, parked = _Control(), Mock()
    p.start_first(parked, c)
    c._stopped = True
    p._node.timers[0]()
    assert starts == [] and parked.call_count == 1 and p._node.destroyed == p._node.timers
    p, starts = _first_move_park(monkeypatch)            # Pause: waits for the side, then holds there
    c, parked = _Control(), Mock()
    p.start_first(parked, c)
    c._paused = True
    p._node.timers[0]()
    assert starts == [] and not parked.called            # side unknown: keep waiting
    _arm_at(p, 95.0)
    p._node.timers[0]()
    assert starts == [] and parked.call_count == 1 and c.events == []
    p, starts = _first_move_park(monkeypatch)            # Pause with the arm on the wrong side: refused
    c = _Control()
    p.start_first(Mock(), c)
    c._paused = True
    _arm_at(p, -95.0)
    p._node.timers[0]()
    assert starts == [] and c.refused


def test_a_park_with_a_straight_elbow_is_refused_not_a_crash(monkeypatch):
    p, starts = _first_move_park(monkeypatch, park_a4=0.0)
    _arm_at(p, 95.0)
    c = _Control()
    p.start_first(Mock(), c)
    assert starts == [] and "A4 = 0" in c.refused[0]
    assert "straight" in live_params.check_same_elbow([0, -55, 0, -95, 0, 10, 0], [0, -55, 0, 0, 0, 10, 0])
    assert "straight" in live_params.check_same_elbow([0, 0, 0, 0, 0, 0, 0], [0, -55, 0, -95, 0, 10, 0])

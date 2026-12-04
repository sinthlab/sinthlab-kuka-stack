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
    node._snatch, node._snatch_sec = True, 0.5
    node.trial_count = 4
    node.centre_out = Mock(enabled=True)
    node.centre_out.mode.return_value = "either"
    node.n_choice = node.long_move = node.free_reach = node.forage = None
    node.control.pays.return_value = True
    for name in ("_choice_on", "_centre_out_on", "_n_choice_on", "_end_trial", "_trial_over", "_mark_end"):
        setattr(node, name, getattr(cls, name).__get__(node))
    cls.on_reach(node, "right", True)
    node.ring.reward.assert_called_once()                 # the reward cue shows during the hold
    node.end_cue.start.assert_called_once()
    node.force_release.start.assert_not_called()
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
def test_choice_deadline_holds_until_release(task, monkeypatch):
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
    node._snatch = False                     # force_release.snatch off: the release wait
    node.trial_count = 2
    node.centre_out = None if task == "n_choice" else Mock(enabled=True)
    node.n_choice = Mock() if task == "n_choice" else None
    node.long_move = None
    node.response_timeout.duration_sec.return_value = 30
    for name in ("_choice_on", "_centre_out_on", "_n_choice_on", "_end_trial", "_trial_over", "_mark_end"):
        setattr(node, name, getattr(cls, name).__get__(node))
    cls.on_response_timeout(node)
    cls.on_response_timeout(node)  # duplicate notification
    assert node.recorder.mark.call_args_list == [
        call("response_timeout", None), call("trial_end", 2), call("release_wait")]
    node.force_release.start.assert_called_once()
    node.switch_to_joint.start.assert_not_called()
    node.end_cue.start.assert_not_called()
    cls.on_force_released(node)
    node.switch_to_joint.start.assert_called_once()
    cls.on_switched_to_joint(node)
    node.move_park.start.assert_called_once()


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

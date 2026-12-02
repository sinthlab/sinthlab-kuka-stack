"""Apple Pluck after the snap: the snatch (force_release.snatch) parks at once from the spring's
equilibrium instead of the release, which let the arm coast on in the pull direction."""
import sys
from pathlib import Path
from unittest.mock import MagicMock, Mock, call

import pytest

import test_centre_out_monitor  # noqa: F401  (installs the ROS stand-ins)

ROOT = Path(__file__).resolve().parents[2]


def _apple_pluck_class(monkeypatch):
    """The Apple Pluck orchestrator's class, its hardware actions substituted."""
    import importlib.util
    for module in ("actions.move_to_position_joint_space", "actions.park_move", "actions.perturb_initial_position",
                   "actions.grasp_detector", "actions.cartesian_impedance_displacement_monitor",
                   "actions.audio_cue", "actions.go_cue", "actions.visual_cue", "actions.wait_action",
                   "actions.quiet_gate", "actions.resistance_softener", "actions.safety_stop_monitor",
                   "actions.trial_recorder", "helpers.experiment_control", "helpers.start_grid"):
        monkeypatch.setitem(sys.modules, "sinthlab_bringup." + module, MagicMock())
    path = ROOT / "sinthlab_bringup/orchestrators/apple_pluck_orchestrator.py"
    spec = importlib.util.spec_from_file_location("apple_pluck_snatch_test", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module, module.ApplePluckOrchestratorNode


def _node(cls, snatch: bool, sec: float = 0.5):
    node = Mock()
    node._stopping = node._ended = node._snatching = False
    node._snatch, node._snatch_sec = snatch, sec
    node._park_wait, node._park_wait_timeout = None, 5.0
    node.trial_count = 3
    node.monitor.current_disp.return_value = 0.1
    node.resistance.elbow_bent.return_value = True
    node.resistance.elbow_flipped.return_value = False
    for name in ("_trial_over", "_mark_end", "_park_when", "_park_if_ready", "_cancel_park_wait", "_check_elbow",
                 "on_snatch", "on_monitor_complete"):
        setattr(node, name, getattr(cls, name).__get__(node))
    return node


def test_snatch_parks_at_once_from_the_equilibrium(monkeypatch):
    _, cls = _apple_pluck_class(monkeypatch)
    node = _node(cls, snatch=True)
    cls.on_monitor_snap(node)
    node.resistance.release.assert_not_called()          # no release: the arm never follows the hand freely
    node.audio_cue_snap.start.assert_called_once()
    node.snatch_wait.set_duration.assert_called_once_with(0.5)
    node.snatch_wait.start.assert_called_once()
    node.move_park.start.assert_not_called()             # not before the hold is up
    assert call("snap", 0.1) in node.recorder.mark.call_args_list
    assert node.recorder.mark.call_args_list[-1] == call("snatch_wait", 0.5)
    cls.on_snatch(node)
    node.monitor.stop.assert_called_once()
    node.move_park.retreat.assert_called_once()          # the quick retreat's speed
    node.resistance.stop.assert_called_once()
    node.safety.stop.assert_called_once()
    node.move_park.start.assert_called_once()
    node.create_timer.assert_not_called()                # elbow bent: no wait at all
    assert node.recorder.mark.call_args_list[-2:] == [call("snatch"), call("recover_start")]
    cls.on_monitor_complete(node)                        # a late dwell does not park a second time
    node.move_park.start.assert_called_once()


def test_snatch_waits_for_a_bent_elbow(monkeypatch):
    module, cls = _apple_pluck_class(monkeypatch)
    node = _node(cls, snatch=True)
    node._snatching = True
    t = [100.0]
    monkeypatch.setattr(module.time, "monotonic", lambda: t[0])
    node.resistance.elbow_bent.return_value = False
    cls.on_snatch(node)
    node.move_park.start.assert_not_called()
    node.create_timer.assert_called_once()
    node.resistance.elbow_bent.return_value = True
    node._park_if_ready()
    node.move_park.start.assert_called_once()
    node.destroy_timer.assert_called_once()


def test_snatch_skipped_after_stop(monkeypatch):
    _, cls = _apple_pluck_class(monkeypatch)
    node = _node(cls, snatch=True)
    node._stopping = True                                # Stop during the hold: _abort_trial has parked
    cls.on_snatch(node)
    node.move_park.start.assert_not_called()


def test_snatch_off_keeps_the_release(monkeypatch):
    _, cls = _apple_pluck_class(monkeypatch)
    node = _node(cls, snatch=False)
    cls.on_monitor_snap(node)
    node.resistance.release.assert_called_once()
    node.snatch_wait.start.assert_not_called()
    assert node.recorder.mark.call_args_list[-1] == call("freeze")
    node.resistance.settled.return_value = False
    cls.on_monitor_complete(node)
    node.move_park.start.assert_not_called()             # waits for the arm to come to rest
    node.resistance.settled.return_value = True
    node._park_if_ready()
    node.move_park.start.assert_called_once()
    node.move_park.retreat.assert_not_called()


@pytest.mark.parametrize("ending,valid", [("snatch", True), ("freeze", True), ("neither", False)])
def test_validator_accepts_snatch_or_release(ending, valid, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "analysis"))
    import validate_recording as validator
    events = ["trial_start", "at_start", "quiet_end", "cue_go", "armed", "snap", "trial_end", "cue_snap"]
    events += {"snatch": ["snatch_wait", "snatch"], "freeze": ["freeze", "release_wait"], "neither": []}[ending]
    events += ["recover_start"]
    for exp in ("apple_pluck", "perturb"):
        order = validator.snatch_or_release(validator.ORDER[exp], events)
        got = events if exp == "apple_pluck" else events[:5] + ["perturb_delay_start", "perturb_applied"] + events[5:]
        assert all(got.count(t) == 1 for t in order) == valid
    bump = validator.snatch_or_release(validator.BUMP_GRASPED, events)
    assert ("snatch" in bump) == (ending == "snatch")


@pytest.mark.parametrize("abort", ["safety_trip", "stop_requested", "paused"])
def test_validator_accepts_an_abort_during_the_snatch_hold(abort, monkeypatch):
    """Ended during the 0.5 s hold (after snatch_wait, before on_snatch): no `snatch`, and no `freeze`."""
    monkeypatch.syspath_prepend(str(ROOT / "analysis"))
    import validate_recording as validator
    events = ["trial_start", "at_start", "quiet_end", "cue_go", "armed", "snap", "trial_end", "cue_snap",
              "snatch_wait", abort, "recover_start"]
    order = validator.snatch_or_release(validator.ORDER["apple_pluck"], events)
    assert "freeze" not in order and "snatch" not in order and "snatch_wait" in order
    assert all(events.count(t) == 1 for t in order)
    idx = [events.index(t) for t in order if t != "trial_end"]
    assert idx == sorted(idx)
    missing = events[:9] + ["recover_start"]          # neither snatch nor an abort: still a failure
    order = validator.snatch_or_release(validator.ORDER["apple_pluck"], missing)
    assert not all(missing.count(t) == 1 for t in order)

"""The force guards need valid, fresh readings: the pre-task tare calibration (helpers/tare_check.py through
actions/admittance_move.py) and the quiet window (actions/quiet_gate.py). A missing torque estimate (NaN
external torques) is not a hand at rest, one cached robot state sampled again and again is not a window of
readings, and a gap in the readings is a stretch nobody watched. A genuinely steady zero force still passes.

Fake time, fake robot states, the real admittance / gate / calibration code; no ROS.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_centre_out_monitor as stubs  # noqa: E402  (ROS stand-ins)
from sinthlab_bringup.helpers import hand_force as hf, tare_check as tc  # noqa: E402
from sinthlab_bringup.actions.admittance_move import AdmittanceMoveAction  # noqa: E402

RATE = 100.0                                        # lbr_state [Hz]
JAC = np.hstack([np.eye(6), np.zeros((6, 1))])      # a well-conditioned stand-in Jacobian: force = tau[0:3]
NAN = [float("nan")] * 7
Q = [0.1] * 7


def hand():
    h = hf.HandForce.__new__(hf.HandForce)
    h._jac, h._lam2 = (lambda q: JAC), 0.0
    return h


def state(tau=(0.0,) * 7, q=Q, stamp=None):
    msg = SimpleNamespace(measured_joint_position=list(q), commanded_joint_position=[0.0] * 7,
                          external_torque=list(tau))
    if stamp is not None:
        msg.time_stamp_sec, msg.time_stamp_nano_sec = int(stamp), int(round((stamp % 1) * 1e9))
    return msg


# ---------------------------------------------------------------- HandForce
def test_measure_reports_an_invalid_reading_and_force_keeps_its_zero():
    h = hand()
    assert h.measure(NAN, np.zeros(7)) is None
    assert h.measure(np.zeros(7), [np.nan] * 7) is None
    assert np.array_equal(h.force(NAN, np.zeros(7)), np.zeros(3))      # the motion loops: as before
    tau = [1.0, -2.0, 3.0, 0, 0, 0, 0]
    assert np.allclose(h.measure(tau, np.zeros(7)), [1, -2, 3]) and np.allclose(h.force(tau, np.zeros(7)), [1, -2, 3])
    assert np.array_equal(h.measure(np.zeros(7), np.zeros(7)), np.zeros(3))   # a true zero is a reading


# ---------------------------------------------------------------- the calibration rule
def held(forces, t0=0.0, rate=RATE):
    return [(t0 + k / rate, np.asarray(f, float)) for k, f in enumerate(forces)]


def test_twenty_readings_are_not_a_four_second_hold():
    rec = tc.calibrate(held([np.zeros(3)] * 20, t0=1.0), 1.0, 12.0, end_sec=4.0)
    assert not rec["ok"] and rec["tare_n"] is None and "no valid reading for 2.8" in rec["why"]
    rec = tc.calibrate(held([np.zeros(3)] * 300, t0=1.0), 1.0, 12.0, end_sec=4.0)
    assert rec["ok"] and rec["tare_n"] == [0.0, 0.0, 0.0] and rec["n"] == 300   # a steady true zero passes


def test_calibration_rejects_gaps_late_starts_repeats_and_nonfinite_input():
    zeros = [np.zeros(3)] * 300
    gap = held(zeros[:100], t0=1.0) + held(zeros[:180], t0=2.2)            # 0.2 s with nothing
    assert "no valid reading for 0.2" in tc.calibrate(gap, 1.0, 12.0, end_sec=4.0)["why"]
    late = held(zeros[:250], t0=1.5)                                        # nothing for the first 0.5 s
    assert not tc.calibrate(late, 1.0, 12.0, end_sec=4.0)["ok"]
    repeated = [(1.0, np.zeros(3))] * 300                                   # one reading, 300 times
    rec = tc.calibrate(repeated, 1.0, 12.0, end_sec=4.0)
    assert not rec["ok"] and rec["n"] == 1
    nonfinite = held([np.full(3, np.nan)] * 300, t0=1.0)
    rec = tc.calibrate(nonfinite, 1.0, 12.0, end_sec=4.0, invalid=7)
    assert not rec["ok"] and rec["n"] == 0 and "not valid" in rec["why"]
    assert "too soon" in tc.calibrate(held(zeros), 3.9, 12.0, end_sec=4.0)["why"]   # settle >= hold


# ---------------------------------------------------------------- the admittance's calibration hold
def admittance(monkeypatch, clock):
    from sinthlab_bringup.actions import admittance_move as am
    from test_switch_rails import flat
    params = flat(yaml.safe_load((ROOT / "sinthlab_bringup/config/pretrain_move_horizontal.yaml").read_text())
                  ["/**"]["ros__parameters"])
    monkeypatch.setattr(am.time, "monotonic", lambda: clock.t)
    adm = AdmittanceMoveAction.__new__(AdmittanceMoveAction)
    adm._node, adm._p = stubs.FakeNode(params), "free_move."
    adm.reload()
    adm._leash, adm._tare_max = params["free_move.leash_m"], params["free_move.tare_max_n"]
    adm._rail, adm._shape, adm._rays, adm._box, adm._plane_n = (np.eye(3)[1], -0.15, 0.15), "y", None, None, None
    adm._tare, adm._tare_history, adm._tare_rec, adm._rest_offset = np.zeros(3), [], {}, np.zeros(3)
    adm._cal_tare, adm._track = None, None
    adm._f_used, adm._debug = np.zeros(3), False
    adm._f_filt, adm._v, adm._v_arm, adm._f_hand = np.zeros(3), np.zeros(3), np.zeros(3), np.zeros(3)
    adm._fk = lambda q: np.eye(4)
    adm._hand = hand()                       # the real _hand_force path, through HandForce.measure
    adm._publish = lambda eq: None
    return adm


def hold(adm, clock, tau_at, sec=4.0, stamps=True):
    """The calibration hold: lbr_state at RATE for `sec`, torques tau_at(t) (t from the hold's start)."""
    adm.start(calibrate=True)
    t0 = clock.t
    for k in range(1, int(sec * RATE) + 1):
        clock.t = t0 + k / RATE
        tau = tau_at(k / RATE)
        if tau is not None:
            adm._on_state(state(tau, stamp=clock.t if stamps else None))
    rec = adm.finish_calibration(1.0, 1.5)
    adm.stop()
    return rec


def test_nan_torques_do_not_calibrate_and_a_true_zero_does(monkeypatch):
    clock = SimpleNamespace(t=100.0)
    adm = admittance(monkeypatch, clock)
    rec = hold(adm, clock, lambda t: NAN)                                   # the review's case: all NaN
    assert not rec["ok"] and not adm.calibrated() and rec["invalid"] == 400 and "valid" in rec["why"]
    # Valid only for 0.19 s after the settle (twenty readings), NaN the rest of the hold.
    rec = hold(adm, clock, lambda t: (0.0,) * 7 if 1.0 <= t < 1.2 else NAN)
    assert rec["n"] == 20 and not rec["ok"] and not adm.calibrated()
    # The retry (Resume) with a genuinely steady zero force: the tare is zero, and the run is calibrated.
    rec = hold(adm, clock, lambda t: (0.0,) * 7)
    assert rec["ok"] and rec["tare_n"] == [0.0, 0.0, 0.0] and rec["invalid"] == 0 and adm.calibrated()


def test_calibration_recovers_after_a_dropout_only_on_a_clean_retry(monkeypatch):
    clock = SimpleNamespace(t=100.0)
    adm = admittance(monkeypatch, clock)
    rest = (0.4, -1.2, 4.8, 0, 0, 0, 0)
    rec = hold(adm, clock, lambda t: None if 2.0 <= t < 2.3 else rest)     # the state stops for 0.3 s
    assert not rec["ok"] and "dropped out" in rec["why"] and rec["max_gap_s"] == pytest.approx(0.31, abs=0.011)
    rec = hold(adm, clock, lambda t: NAN if 2.0 <= t < 2.3 else rest)      # or its torques are NaN for 0.3 s
    assert not rec["ok"] and rec["invalid"] == 30
    rec = hold(adm, clock, lambda t: rest)
    assert rec["ok"] and np.allclose(rec["tare_n"], [0.4, -1.2, 4.8])
    assert np.allclose(adm._tare, [0.4, -1.2, 4.8])


def test_one_state_delivered_again_and_again_is_one_reading(monkeypatch):
    clock = SimpleNamespace(t=100.0)
    adm = admittance(monkeypatch, clock)
    adm.start(calibrate=True)
    t0 = clock.t
    cached = state(stamp=t0)
    for k in range(1, 401):
        clock.t = t0 + k / RATE
        adm._on_state(cached)                     # the same cabinet sample (same time stamp) every time
    rec = adm.finish_calibration(1.0, 1.5)
    assert not rec["ok"] and rec["n"] <= 1


def test_sample_times_follow_the_cabinet_stamps():
    """A stall in the callbacks delays receipt, not the readings: with stamps, each keeps the time it was taken."""
    received = [1.00, 1.01, 1.02, 1.35, 1.35, 1.35, 1.36]       # three readings held up 0.3 s, then handled at once
    stamps = [50.00, 50.01, 50.02, 50.03, 50.04, 50.05, 50.06]
    assert tc.sample_times(received, stamps) == pytest.approx([1.00, 1.01, 1.02, 1.03, 1.04, 1.05, 1.06])
    assert tc.sample_times(received, [None] * 7) == received   # no stamps: when received, as before
    assert tc.sample_times([1.0, 2.0], [None, 7.0]) == pytest.approx([1.0, 2.0])


def test_a_callback_stall_does_not_fail_a_valid_hold(monkeypatch):
    """The executor stalls 0.3 s mid-hold: its readings are handled late, all at once, but every cabinet sample
    is there. Timed by receipt that is a 0.3 s gap; timed by the stamps the hold is complete."""
    clock = SimpleNamespace(t=100.0)
    adm = admittance(monkeypatch, clock)
    adm.start(calibrate=True)
    t0, queued = clock.t, []
    for k in range(1, 401):
        clock.t = t0 + k / RATE
        queued.append(state((0.4, -1.2, 4.8, 0, 0, 0, 0), stamp=clock.t))
        if not 2.0 <= k / RATE < 2.3:                    # the stall: nothing handled, then all of it
            for msg in queued:
                adm._on_state(msg)
            queued = []
    rec = adm.finish_calibration(1.0, 1.5)
    assert rec["ok"] and rec["n"] >= 300 and rec["max_gap_s"] <= 0.011
    adm.stop()
    rec = hold(adm, clock, lambda t: None if 2.0 <= t < 2.3 else (0.4, -1.2, 4.8, 0, 0, 0, 0))
    assert not rec["ok"] and "dropped out" in rec["why"]   # a real dropout (no samples) still fails


def test_per_trial_tare_ignores_invalid_readings(monkeypatch):
    """Without a calibration, the quiet window's tare: a NaN reading is not averaged in as zero."""
    clock = SimpleNamespace(t=100.0)
    adm = admittance(monkeypatch, clock)
    adm.start()
    for k in range(1, 51):
        clock.t += 1 / RATE
        adm._on_state(state(NAN if k % 2 else (0.4, -1.2, 4.8, 0, 0, 0, 0), stamp=clock.t))
    adm.enable_motion()
    assert np.allclose(adm._tare, [0.4, -1.2, 4.8])
    adm.stop()
    adm.start()                                    # nothing valid at all: the previous tare stays
    for k in range(1, 51):
        clock.t += 1 / RATE
        adm._on_state(state(NAN, stamp=clock.t))
    adm.enable_motion()
    assert np.allclose(adm._tare, [0.4, -1.2, 4.8]) and adm.tare_record()["kept"] == "previous"


def test_orchestrator_pauses_for_retry_after_an_invalid_calibration(monkeypatch):
    """The controller-facing transitions: an invalid hold parks and pauses (calibration_failed); Resume redoes
    it, and a valid hold of a steady zero force calibrates and waits for the monkey."""
    import test_trial_guards as tg
    cls = tg._free_move_node_class(monkeypatch)
    clock = SimpleNamespace(t=100.0)
    node = Mock()
    node._stopping = node._calibrating = node._cal_only = False
    node._cal_rec = None
    params = {"tare_calibration.enabled": True, "tare_calibration.hold_sec": 4.0, "tare_calibration.settle_sec": 1.0,
              "tare_calibration.steady_n": 1.5, "tare_calibration.wait_for_resume": True}
    node.has_parameter = lambda n: n in params
    node.get_parameter = lambda n: SimpleNamespace(value=params[n])
    for name in ("_start_calibration", "_calibration_hold", "on_calibration_done", "_calibration_parked",
                 "on_move_complete", "on_switched_to_fixture", "on_park_complete", "on_switched_to_joint"):
        setattr(node, name, getattr(cls, name).__get__(node))
    node.admittance = admittance(monkeypatch, clock)
    node._end_tone_pending = False

    def run_calibration(tau_at):
        node._start_calibration()
        node.on_move_complete()
        node.on_switched_to_fixture()                       # admittance.start(calibrate=True) + the hold timer
        t0 = clock.t
        for k in range(1, 401):
            clock.t = t0 + k / RATE
            tau = tau_at(k / RATE)
            if tau is not None:
                node.admittance._on_state(state(tau, stamp=clock.t))
        node.on_calibration_done()                          # the hold timer fires
        node.on_switched_to_joint()
        node.on_park_complete()

    run_calibration(lambda t: NAN)
    assert node._cal_rec["ok"] is False
    node.control.pause_at_park.assert_called_once()
    assert node.control.pause_at_park.call_args.args[0] == "calibration_failed"
    retry = node.control.begin_trial.call_args.args[0]
    assert retry == node._start_calibration                 # Resume redoes the calibration
    node.recorder.mark.assert_not_called()                  # no trial was recorded
    node.control.reset_mock()
    run_calibration(lambda t: (0.0,) * 7)
    assert node._cal_rec["ok"] and node._cal_rec["tare_n"] == [0.0, 0.0, 0.0]
    assert node.control.pause_at_park.call_args.args[0] == "calibrated"
    assert node.control.begin_trial.call_args.args[0] == node._next_trial


# ---------------------------------------------------------------- the quiet window
QUIET = {"quiet_window_sec": 1.0, "quiet_gate.enabled": True, "quiet_gate.force_n": 5.0, "quiet_gate.move_m": 0.03}


def gate(monkeypatch, clock, **params):
    from sinthlab_bringup.actions import quiet_gate as qg
    model = SimpleNamespace(
        get_global_link_transform_function=lambda link, numpy_output: (
            lambda q: np.block([[np.eye(3), np.array([[q[0]], [0.0], [1.0]])], [np.zeros((1, 3)), np.ones((1, 1))]])),
        get_global_link_geometric_jacobian_function=lambda link, numpy_output: (lambda q: JAC))
    fake_optas = SimpleNamespace(RobotModel=lambda urdf_string: model)
    monkeypatch.setattr(qg, "optas", fake_optas, raising=False)
    monkeypatch.setattr(hf, "optas", fake_optas, raising=False)
    monkeypatch.setattr(qg.time, "monotonic", lambda: clock.t)
    node = stubs.FakeNode({**QUIET, **params})
    node.create_subscription = Mock()
    node.create_timer = Mock()
    done, broken, waiting = Mock(), Mock(), Mock()
    g = qg.QuietGate(node, on_complete=done, on_broken=broken, on_state_wait=waiting)
    return g, done, broken, waiting


def drive(g, clock, until, msg_at):
    """Fake time to `until`: robot states at RATE (msg_at(t) -> msg or None), the gate's 50 Hz step."""
    k_end = int(round(until * 1000))
    for ms in range(int(round(clock.t * 1000)) + 1, k_end + 1):
        clock.t = ms / 1000
        if ms % 10 == 0:
            msg = msg_at(clock.t)
            if msg is not None:
                g._on_state(msg)
        if ms % 20 == 0:
            g._step()


def test_quiet_window_with_no_robot_state_waits_and_says_so(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g.start()
    drive(g, clock, 12.5, lambda t: None)                   # the review's case: no messages at all
    done.assert_not_called()
    broken.assert_not_called()
    waiting.assert_called_once()
    assert "no valid robot state" in waiting.call_args.args[0] and g.active()
    times = []
    done.side_effect = lambda: times.append(clock.t)
    drive(g, clock, 14.0, lambda t: state())                # the state comes back: steady, untouched
    assert waiting.call_args.args == (None,)                # reported back
    assert times == [pytest.approx(13.5, abs=0.021)]        # a full window of readings from 12.5 s
    broken.assert_not_called()


def test_quiet_window_does_not_pass_on_one_cached_state(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g._on_state(state())                                    # one state, before the window
    g.start()
    drive(g, clock, 10.005, lambda t: None)
    g._on_state(state())                                    # and one in it, never another
    drive(g, clock, 12.5, lambda t: None)
    done.assert_not_called()
    waiting.assert_called_once()


def test_quiet_window_does_not_pass_on_invalid_torques(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g.start()
    drive(g, clock, 12.5, lambda t: state(NAN))
    done.assert_not_called()
    broken.assert_not_called()
    waiting.assert_called_once()


def test_steady_zero_force_passes_on_time_and_a_push_still_breaks_it(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    times = []
    done.side_effect = lambda: times.append(clock.t)
    g.start()
    drive(g, clock, 11.5, lambda t: state())
    assert times == [pytest.approx(11.0, abs=0.001)]        # exactly quiet_window_sec, as before
    broken.assert_not_called()
    waiting.assert_not_called()
    g.start()                                               # next trial: a 6 N push at 0.5 s
    drive(g, clock, 13.0, lambda t: state((6.0, 0, 0, 0, 0, 0, 0) if t > 12.0 else (0.0,) * 7))
    broken.assert_called_once()
    assert "pushed" in broken.call_args.args[0]
    assert len(times) == 1


def test_a_gap_restarts_the_window_against_the_same_reference(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    times = []
    done.side_effect = lambda: times.append(clock.t)
    g.start()
    drive(g, clock, 12.0, lambda t: None if 10.5 < t <= 10.8 else state())   # 0.3 s without state
    assert times == [pytest.approx(11.8, abs=0.021)]        # a whole window after the gap
    waiting.assert_not_called()                             # shorter than STALL_SEC: logged, not reported
    g.start()                                               # moved during a gap: caught against the reference
    drive(g, clock, 13.5, lambda t: None if 12.5 < t <= 12.8 else state(q=[0.05 if t > 12.8 else 0.1] + Q[1:]))
    broken.assert_called_once()
    assert "moved" in broken.call_args.args[0]


def test_a_frozen_state_republished_is_not_a_reading(monkeypatch):
    """FRI drops while lbr_state keeps publishing its last sample: fresh arrivals, one cabinet time stamp. It
    must not pass as a quiet window, and the stall is reported."""
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g._on_state(state(stamp=9.99))                          # the last live sample before the window
    g.start()
    drive(g, clock, 12.5, lambda t: state(stamp=t if t < 10.3 else 10.3))   # live, then frozen from 10.3 s
    done.assert_not_called()
    waiting.assert_called_once()
    assert "no valid robot state" in waiting.call_args.args[0]
    clock.t = 13.0
    g.start()                                               # a new window, the same frozen sample: still nothing
    drive(g, clock, 15.0, lambda t: state(stamp=10.3))
    done.assert_not_called()


def test_sparse_readings_are_reported_not_left_hanging(monkeypatch):
    """Valid readings only every 0.2 s: each one restarts the window's clock, so it can never complete. The gate
    says so (it is not one long gap, so the 1 s rule alone never fires), and completes once readings are dense."""
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    times = []
    done.side_effect = lambda: times.append(clock.t)
    g.start()
    drive(g, clock, 13.0, lambda t: state(stamp=t) if round(t * 100) % 20 == 0 else None)
    done.assert_not_called()
    broken.assert_not_called()
    waiting.assert_called_once()
    assert "too sparse" in waiting.call_args.args[0]
    drive(g, clock, 15.0, lambda t: state(stamp=t))
    assert waiting.call_args.args == (None,)
    assert times == [pytest.approx(14.0, abs=0.021)]        # a whole window of dense readings from 13 s


def test_a_grab_in_a_dropout_inside_the_baseline_does_not_become_the_reference(monkeypatch):
    """The state drops out 0.1 s into the window, before the 0.2 s resting reference is complete, and the apple
    is 5 cm away when it returns: the reference is the readings before the gap, so the move is caught."""
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g.start()
    moved = [0.05] + Q[1:]
    drive(g, clock, 12.0, lambda t: None if 10.1 < t <= 10.4 else state(q=moved if t > 10.4 else Q, stamp=t))
    done.assert_not_called()
    broken.assert_called_once()
    assert "moved 5.0 cm" in broken.call_args.args[0]


def test_no_stall_report_once_the_window_is_over(monkeypatch):
    """Waiting for the go after the window (continue_until_go): a dropout then is not a quiet window waiting."""
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g.start()
    drive(g, clock, 11.0, lambda t: state(stamp=t))
    done.assert_called_once()
    g.continue_until_go()
    drive(g, clock, 13.0, lambda t: None)
    waiting.assert_not_called()
    done.assert_called_once()
    assert g.active()


def test_disabled_quiet_gate_is_a_plain_timed_wait(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock, **{"quiet_gate.enabled": False})
    times = []
    done.side_effect = lambda: times.append(clock.t)
    g.start()
    drive(g, clock, 11.5, lambda t: None)                   # no robot state: not guarded, not needed
    assert times == [pytest.approx(11.0, abs=0.001)]
    waiting.assert_not_called()


def test_stop_ends_a_waiting_quiet_window(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    g, done, broken, waiting = gate(monkeypatch, clock)
    g.start()
    drive(g, clock, 11.5, lambda t: None)
    g.stop()
    drive(g, clock, 14.0, lambda t: state())
    done.assert_not_called()
    broken.assert_not_called()


ORCHESTRATORS = ("free_move_orchestrator.py", "apple_pluck_orchestrator.py", "maze_orchestrator.py",
                 "restricted_plane_orchestrator.py")


@pytest.mark.parametrize("name", ORCHESTRATORS)
def test_every_guarded_quiet_window_reports_a_stall(name):
    """Every orchestrator with a QuietGate passes on_state_wait=record_state_wait(self): a window waiting for robot
    state is in the trial record and on the dashboard in every task, not only Free Move."""
    import ast
    tree = ast.parse((ROOT / "sinthlab_bringup/orchestrators" / name).read_text())
    calls = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, "id", None) == "QuietGate"]
    assert calls
    for call in calls:
        kw = {k.arg: k.value for k in call.keywords}
        assert "on_state_wait" in kw, name
        assert ast.unparse(kw["on_state_wait"]) == "record_state_wait(self)"


def test_record_state_wait_marks_the_trial(monkeypatch):
    clock = SimpleNamespace(t=10.0)
    gate(monkeypatch, clock)                                # the quiet_gate module with its stand-ins
    from sinthlab_bringup.actions import quiet_gate as qg
    node = Mock()
    mark = qg.record_state_wait(node)
    mark("no valid robot state for 1.0 s")
    mark(None)
    assert node.recorder.mark.call_args_list == [(("quiet_state_wait", "no valid robot state for 1.0 s"),),
                                                 (("quiet_state_ok",),)]

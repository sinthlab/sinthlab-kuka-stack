"""Free Move's tare check (helpers/tare_check.py): a hand resting on the apple during the quiet window must not
become the zero, or the arm creeps off by itself once he lets go (Cued Reaches, horizontal, 25 Nov).

    python3 -m pytest sinthlab_bringup/test
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import testkit as kit
from sinthlab_bringup.helpers import live_params as lp, tare_check as tc

ROOT = Path(__file__).resolve().parents[2]

ARM = np.array([0.4, -1.2, 4.8])          # the arm's own reading at rest at the start pose [N]
HAND = np.array([0.0, 4.0, 1.5])          # a hand resting on the apple [N]
CONFIGS = sorted(p for p in (ROOT / "sinthlab_bringup" / "config").glob("*.yaml")   # the Free Move node's
                 if "free_move:" in p.read_text() and "force_release:" in p.read_text())
CUED = {"move_horizontal.yaml", "move_vertical.yaml", "move_rails.yaml",
        "move_free.yaml", "chained_reach.yaml"}


def run(raws, tol=2.0, tare_max=10.0):
    history, prev, out = [], np.zeros(3), []
    for raw in raws:
        prev, rec = tc.choose(None if raw is None else np.asarray(raw, float), history, tol, tare_max, prev)
        out.append((prev, rec))
    return out


def test_a_hand_on_the_apple_is_not_learned_once_the_run_has_a_usual_tare():
    out = run([ARM, ARM + 0.2, ARM - 0.1, ARM + HAND, ARM + 0.1])
    assert [rec["kept"] for _, rec in out] == ["own", "own", "own", "usual", "own"]
    used, rec = out[3]
    assert np.linalg.norm(used - ARM) < 0.2 and rec["off_n"] > 4.0
    assert rec["raw_n"] == pytest.approx(list(ARM + HAND), abs=0.01)


def test_the_first_trials_and_tol_zero_use_their_own():
    out = run([ARM + HAND, ARM, ARM])                       # nothing to compare with yet
    assert [rec["kept"] for _, rec in out] == ["own", "own", "own"]
    out = run([ARM, ARM, ARM, ARM + HAND], tol=0.0)        # off: as before
    assert out[-1][1]["kept"] == "own" and np.allclose(out[-1][0], ARM + HAND)


def test_the_median_survives_a_few_hands_and_follows_slow_drift():
    raws = [ARM, ARM + HAND, ARM, ARM + HAND, ARM, ARM]     # a hand on it in a third of the trials
    assert np.linalg.norm(run(raws)[-1][0] - ARM) < 1e-9
    drift = [ARM + [0, 0, 0.15 * k] for k in range(20)]     # 3 N over 20 trials, 0.15 N per trial
    assert all(rec["kept"] == "own" for _, rec in run(drift))


def test_pressing_hard_and_no_samples():
    out = run([ARM, ARM, ARM, ARM + [0, 12.0, 0], None])
    assert out[3][1]["kept"] == "usual" and out[3][1]["over_max"] and np.allclose(out[3][0], ARM)
    assert out[4][1]["kept"] == "previous"
    assert len([r for r in out if r[1]["raw_n"] is not None]) == 4   # the hard press is not in the history


@pytest.mark.parametrize("path", CONFIGS, ids=lambda p: p.name)
def test_every_free_move_task_has_the_check_and_the_new_trial_end_settings(path):
    p = kit.ros_params(path)
    assert p["free_move"]["tare_tol_n"] == 2.0 < p["free_move"]["deadband_n"]   # under the threshold that moves it
    assert lp.check_value("free_move.tare_tol_n", 2.0) is None
    fr = p["force_release"]
    assert set(fr) == {"snatch_after_sec"}                  # the snatch in every task: no release wait, no switch
    assert lp.check_value("force_release.snatch_after_sec", fr["snatch_after_sec"]) is None
    off_at = p["ring_cue"].get("off_at")
    if path.name == "forage.yaml":
        assert off_at is None                                # its ring shows the warm-zone cue
    else:
        assert off_at == "move"                              # lit until he starts, in every task (2026-12-07)
        assert off_at in lp.choices_for("ring_cue.off_at")


# ---------------------------------------------------------------- the real admittance loop
def rail_run(monkeypatch, trials, tol=2.0, sec=1.5, rate=100.0, after_go=(0.0, 0.0, 0.0), on_go=None,
             calibrate=None):
    """The admittance on the horizontal rail through several trials: in each, the quiet window's hold (the
    tare) with the hand force given for it, then the go and `sec` of nobody touching. The arm follows its
    equilibrium with a short lag. Returns how far the arm went in each trial [m] and the adm."""
    rig = kit.Rig(monkeypatch, kit.task_params("move_horizontal", **{"free_move.tare_tol_n": tol}), rate=rate)
    adm, went = rig.adm, []
    if calibrate is not None:                                # the pre-task calibration, before any trial
        adm.start(calibrate=True)
        rig.force = ARM + np.asarray(calibrate, float)       # what touches it during the hold (nothing, normally)
        rig.run(4.0, follow=False)
        adm.cal_rec = adm.finish_calibration(1.0, 1.5)
        adm.stop()
    for resting in trials:
        rig.arm = rig.START.copy()
        adm.start()
        rig.force = ARM + np.asarray(resting, float)
        rig.run(0.5, follow=False)                           # the quiet window (0.5 s): the tare
        adm.enable_motion()
        if on_go is not None:
            on_go(adm)
        rig.force = ARM + np.asarray(after_go, float)        # he lets go at the go (or pushes: after_go)
        rig.run(sec)
        went.append(float(np.linalg.norm(rig.arm - rig.START)))
        adm.stop()
    return went, adm


def test_a_hand_resting_through_the_quiet_window_no_longer_drives_the_arm_off(monkeypatch):
    trials = [np.zeros(3)] * 3 + [HAND]
    went, adm = rail_run(monkeypatch, trials, tol=0.0)        # the old behaviour
    assert max(went[:3]) < 0.002 and went[3] > 0.04          # it crept off along the rail on its own
    went, adm = rail_run(monkeypatch, trials)
    assert max(went) < 0.002                                 # it stays put
    assert adm.tare_record()["kept"] == "usual"


def test_notify_moved_fires_once_when_he_starts_and_stop_drops_it(monkeypatch):
    """ring_cue.off_at move: the go cue's light goes out once the arm has moved 1 cm from where it was at the go."""
    fired = []
    went, adm = rail_run(monkeypatch, [np.zeros(3)], sec=1.0, after_go=(0.0, 8.0, 0.0),
                         on_go=lambda a: a.notify_moved(0.01, lambda: fired.append(round(a.max_excursion_m(), 3))))
    assert went[0] > 0.05 and len(fired) == 1 and 0.01 <= fired[0] < 0.013
    fired.clear()
    rail_run(monkeypatch, [np.zeros(3)], sec=1.0,                       # nobody touches it: no "start"
             on_go=lambda a: a.notify_moved(0.01, lambda: fired.append(1)))
    assert fired == []
    adm.notify_moved(0.01, lambda: fired.append(1))
    adm.stop()
    assert adm._moved_cb is None


# ---------------------------------------------------------------- the pre-task calibration
def held(forces, rate=100.0):
    return [(k / rate, np.asarray(f, float)) for k, f in enumerate(forces)]


def test_calibration_takes_the_steady_reading_after_the_settle():
    rng = np.random.default_rng(1)
    settle = [ARM + [0, 0, 3.0 * (1 - k / 100)] for k in range(100)]       # 1 s settling transient
    still = [ARM + rng.normal(0, 0.4, 3) for _ in range(300)]                # then 3 s at rest, sample noise
    rec = tc.calibrate(held(settle + still), 1.0, 10.0, 1.5, end_sec=4.0)
    assert rec["ok"] and np.linalg.norm(np.array(rec["tare_n"]) - ARM) < 0.1 and rec["n"] == 300


def test_calibration_refuses_a_touch_too_few_readings_and_a_hard_press():
    touched = [ARM] * 200 + [ARM + HAND] * 50 + [ARM] * 150                  # a hand for 0.5 s mid-hold
    rec = tc.calibrate(held(touched), 1.0, 10.0, 1.5, end_sec=4.0)
    assert not rec["ok"] and "touched" in rec["why"]
    assert not tc.calibrate(held([ARM] * 110), 1.0, 10.0, end_sec=1.1)["ok"]  # 10 readings after the settle
    assert not tc.calibrate(held([ARM + [0, 12.0, 0]] * 400), 1.0, 10.0, end_sec=4.0)["ok"]


def test_a_calibrated_run_ignores_the_quiet_window_even_on_its_first_trial(monkeypatch):
    """The monkey grabs early from the very first trial: the per-trial check has nothing to compare with yet,
    so the arm creeps; calibrated before he came in, it stays put, and the trial's record says so."""
    went, _ = rail_run(monkeypatch, [HAND])
    assert went[0] > 0.04
    went, adm = rail_run(monkeypatch, [HAND, np.zeros(3), HAND], calibrate=np.zeros(3))
    assert adm.cal_rec["ok"] and max(went) < 0.002
    rec = adm.tare_record()
    assert rec["kept"] == "calibrated" and rec["hand_likely"] and rec["off_n"] > 4.0


def test_a_touched_calibration_is_not_used(monkeypatch):
    went, adm = rail_run(monkeypatch, [np.zeros(3)], calibrate=[0.0, 0.0, 0.0])
    assert adm.calibrated()
    # Pressed throughout the hold: steady but over tare_max_n -> refused, no calibrated tare.
    went, adm = rail_run(monkeypatch, [np.zeros(3)], calibrate=[0.0, 15.0, 0.0])
    assert not adm.cal_rec["ok"] and not adm.calibrated() and adm.tare_record()["kept"] != "calibrated"


def test_pause_at_park_holds_before_the_next_trial_with_a_note():
    from sinthlab_bringup.helpers.experiment_control import ExperimentControl
    c = ExperimentControl.__new__(ExperimentControl)
    c._stopped = c._paused = c._held = False
    c._pause_note, c._resume_fn, c._phase = None, None, None
    c._log = SimpleNamespace(info=lambda m: None, warn=lambda m: None, error=lambda m: None)
    c._publish = lambda: None
    c._set_phase = lambda phase, arg=None: setattr(c, "_phase", phase)
    c._sequence_rewards, c._reward_ready_at, c._pending = False, 0.0, {}
    started = []
    c.pause_at_park("calibrated", "Calibrated.")
    c.begin_trial(lambda: started.append(1))
    assert started == [] and c._held and c._paused and c._pause_note == "calibrated"
    c._on_resume(None, SimpleNamespace())
    assert started == [1] and c._pause_note is None and not c._paused
    c._stopped = True
    c.pause_at_park("calibrated", "x")                       # never over a Stop
    assert not c._paused


def test_the_orchestrator_calibrates_parks_then_waits_for_resume(monkeypatch):
    from unittest.mock import Mock
    import test_trial_guards as tg
    cls = tg._free_move_node_class(monkeypatch)
    node = Mock()
    node._stopping, node._calibrating, node._cal_only = False, False, False
    node._lost = False
    params = {"tare_calibration.enabled": True, "tare_calibration.hold_sec": 4.0, "tare_calibration.settle_sec": 1.0,
              "tare_calibration.steady_n": 1.5, "tare_calibration.wait_for_resume": True}
    node.has_parameter = lambda n: n in params
    node.get_parameter = lambda n: SimpleNamespace(value=params[n])
    for name in ("_start_calibration", "_calibration_hold", "on_calibration_done", "_calibration_parked",
                 "on_move_complete", "on_switched_to_fixture", "on_park_complete", "_stop_now", "_next_trial"):
        setattr(node, name, getattr(cls, name).__get__(node))
    node.admittance.finish_calibration.return_value = {"ok": True, "tare_n": [0.4, -1.2, 4.8], "spread_n": 0.2,
                                                       "rest_offset_mm": [0, 0, -3], "why": ""}
    node._start_calibration()
    node.move_to_start.start.assert_called_once()
    node.on_move_complete()
    node.recorder.mark.assert_not_called()                    # no trial: nothing recorded
    node.on_switched_to_fixture()
    node.admittance.start.assert_called_once_with(calibrate=True)
    node.calibration_wait.start.assert_called_once()
    node.on_calibration_done()
    node.switch_to_joint.start.assert_called_once()
    node.on_park_complete()
    node.control.pause_at_park.assert_called_once()
    assert node.control.pause_at_park.call_args.args[0] == "calibrated"
    assert node.control.begin_trial.call_args.args[0] == node._next_trial
    node.recorder.stop_and_save.assert_not_called()
    # Stop during the hold: back to park, nothing measured; Resume (begin_trial) redoes the calibration.
    node.reset_mock()
    node._start_calibration()
    node.on_move_complete()
    node.on_switched_to_fixture()
    node.move_to_start.active.return_value = False
    node.switch_to_fixture.active.return_value = node.switch_to_joint.active.return_value = False
    node.move_park.active.return_value = False
    node._stop_now()
    node.calibration_wait.stop.assert_called_once()
    node.switch_to_joint.start.assert_called_once()
    node.on_calibration_done()                                # a late timer: ignored
    node.admittance.finish_calibration.assert_not_called()
    node.on_park_complete()
    assert node.control.begin_trial.call_args.args[0] == node._start_calibration
    node.control.pause_at_park.assert_not_called()

"""The limp arm of 2026-12-11 and the rescue: the command watch (helpers/command_watch.py, actions/command_watch.py)
that ends a run whose arm no longer follows ROS, Park now (ExperimentControl ~/park_now, the orchestrator's
_park_now, the dashboard's button), the joint controller primed before it is switched back on, and Start's check of
the lbr_fri_ros2 command-guard fix (install_check.lbr_guard_problem).

    python3 -m pytest -q sinthlab_bringup/test/test_arm_lost_and_park_now.py
"""
from unittest.mock import Mock

import numpy as np
import pytest

from orchestrator_harness import Run
from sinthlab_bringup.helpers import command_watch as cw

import install_check
from test_launch_identity import go

DEG = np.pi / 180.0
Q0 = np.zeros(7)


def fk(q):
    """A stand-in kinematics: the first three joints, in radians, are the end effector in metres."""
    return np.asarray(q, dtype=float)[:3]


# ---------------------------------------------------------------- the watch's test (no ROS)
def stream(watch, t0, t1, command, cabinet, kind="joints", dt=0.01):
    """ROS commands `command` and the cabinet reports `cabinet` every dt from t0 to t1: what check() said."""
    said = []
    for t in np.arange(t0, t1, dt):
        (watch.expect_joints if kind == "joints" else watch.expect_ee)(command, t)
        said.append(watch.check(t, cabinet, fk))
    return [s for s in said if s]


def test_a_following_arm_is_never_reported():
    w = cw.Watch()
    q = Q0.copy()
    q[3] = 5.0 * DEG                     # a joint move's normal lag behind the setpoint
    assert stream(w, 0.0, 5.0, Q0, q) == []
    ee = np.array([0.03, 0.0, 0.0, 0, 0, 0, 0])    # the CLIK 3 cm behind a fast equilibrium
    assert stream(w, 5.0, 10.0, np.zeros(3), ee, kind="ee") == []


def test_a_joint_command_not_reaching_the_arm_is_reported_once_after_lost_sec():
    w = cw.Watch()
    q = Q0.copy()
    q[1] = 20.0 * DEG                    # the cabinet holds the measured pose, ROS commands park
    assert stream(w, 0.0, cw.LOST_SEC - 0.05, Q0, q) == []
    said = stream(w, cw.LOST_SEC - 0.05, 3.0, Q0, q)
    assert len(said) == 1 and "A2 20 deg" in said[0]


def test_an_equilibrium_not_reaching_the_arm_is_reported():
    w = cw.Watch()
    cabinet = np.array([0.0, 0.10, -0.06, 0, 0, 0, 0])     # the limp arm, pulled off the rail and down
    said = stream(w, 0.0, 2.0, np.zeros(3), cabinet, kind="ee")
    assert len(said) == 1 and "12 cm" in said[0]


def test_a_break_in_the_gap_or_in_the_stream_restarts_the_clock():
    w = cw.Watch()
    far = Q0.copy()
    far[0] = 30 * DEG
    for k in range(10):                  # 0.4 s far, then one sample close: never 0.5 s in a row
        assert stream(w, k * 0.5, k * 0.5 + 0.4, Q0, far) == []
        assert stream(w, k * 0.5 + 0.4, k * 0.5 + 0.5, Q0, Q0) == []
    w = cw.Watch()
    assert stream(w, 0.0, 0.4, Q0, far) == []
    # Nothing streamed for a while (holding at park): no comparison, and the clock starts again after it.
    assert all(w.check(t, far, fk) is None for t in np.arange(0.4, 2.0, 0.01))
    assert stream(w, 2.0, 2.4, Q0, far) == []


def test_invalid_readings_and_commands_are_ignored():
    w = cw.Watch()
    w.expect_joints([np.nan] * 7, 0.0)
    assert w.check(0.0, Q0, fk) is None
    w.expect_joints(Q0, 0.0)
    nan = Q0.copy()
    nan[2] = np.nan
    assert all(w.check(t, nan, fk) is None for t in np.arange(0.0, 0.09, 0.01))


# ---------------------------------------------------------------- the orchestrator, end to end (harness)
def right(run):
    """The hand pushes the apple to the right end once the go cue has sounded, until the trial ends."""
    return np.array([0.0, 0.3, 0.0]) if run.marked("armed") and not run.marked("trial_end") else None


def test_a_normal_trial_primes_the_joint_controller_and_is_not_lost(monkeypatch):
    run = Run(monkeypatch, "move_horizontal")
    run.sim.hand = right
    run.run_until(lambda: run.trial() >= 2, 120)
    assert run.marked("reach", 1) and not run.marked("arm_lost", 1)
    assert getattr(run.sim, "primed", 0) >= 1              # hold_commanded before the switch back to joint
    assert run.status().get("phase") != "arm_lost"


def test_a_limp_arm_ends_the_run(monkeypatch):
    """lbr's command guard latched after an early grab: the arm goes where the hand takes it (off the rail, down),
    whatever ROS commands. The watch sees it within LOST_SEC; the trial and the run end, and nothing moves after."""
    run = Run(monkeypatch, "move_horizontal")
    run.until_marked("armed")
    run.sim.limp = True
    run.sim.hand = lambda r: np.array([0.08, 0.05, -0.08])
    t0 = run.sim.t
    run.run_until(lambda: run.status().get("phase") == "arm_lost", 10)
    assert run.sim.t - t0 < 2.0
    assert run.marked("arm_lost", 1) and run.meta(1).get("saved") is not None
    st = run.status()
    assert st["held"] and "not following ROS" in st["phase_arg"]
    calls = len(run.sim.calls)
    run.run_for(10.0)
    assert run.trial() == 1 and len(run.sim.calls) == calls     # no park, no next trial: the SmartPad takes it
    assert run.stop().message == "already holding at park"
    assert run.park_now().message == "already holding at park"


def test_park_now_during_the_response_parks_quickly_then_holds_paused(monkeypatch):
    run = Run(monkeypatch, "move_horizontal")
    run.sim.hand = lambda r: np.array([0.0, 0.05, 0.0]) if r.marked("armed") else None   # not to an end
    run.until_marked("armed")
    run.run_for(0.3)
    res = run.park_now()
    assert res.success and "until Resume" in res.message
    run.run_until(lambda: run.status().get("held"), 30)
    events = [e for e, _ in run.events(1)]
    assert events.index("park_now") < events.index("paused")
    assert ("switch", "joint") in [c[1:] for c in run.sim.calls]
    assert [c[1:] for c in run.sim.calls if c[1] == "park"][-1] == ("park", "retreat")
    st = run.status()
    assert st["paused"] and st["held"]
    run.resume()
    run.run_until(lambda: run.trial() >= 2, 30)


def test_park_now_during_a_park_move_lets_it_finish_and_holds(monkeypatch):
    run = Run(monkeypatch, "move_horizontal")
    run.sim.hand = right
    run.until_marked("snatch")                     # the snatch: switching back to joint, then the park move
    run.run_for(0.2)
    parks = [c for c in run.sim.calls if c[1] == "park"]
    assert run.park_now().success
    run.run_until(lambda: run.status().get("held"), 30)
    assert [c for c in run.sim.calls if c[1] == "park"] == parks    # no second park move
    assert run.status()["paused"] and run.trial() == 1               # held before trial 2 starts
    run.resume()
    run.run_until(lambda: run.trial() >= 2, 30)


def test_park_now_after_stop_mid_switch_makes_its_park_quick(monkeypatch):
    run = Run(monkeypatch, "move_horizontal")
    run.until_marked("at_start")                   # switching to the CLIK
    run.stop()
    assert run.park_now().success
    run.run_until(lambda: run.status().get("held"), 30)
    assert [c[1:] for c in run.sim.calls if c[1] == "park"][-1] == ("park", "retreat")
    assert run.status()["phase"] == "stopped"


def test_park_now_while_stopping_keeps_the_stop(monkeypatch):
    run = Run(monkeypatch, "move_horizontal")
    run.sim.hand = lambda r: np.array([0.0, 0.05, 0.0]) if r.marked("armed") else None
    run.until_marked("armed")
    run.stop()
    assert "the run then ends" in run.park_now().message
    run.run_until(lambda: run.status().get("held"), 30)
    assert run.status()["phase"] == "stopped" and not run.status()["paused"]


# ---------------------------------------------------------------- the dashboard
def running(dash):
    app = dash
    go(app)
    app.status_box["value"] = {"experiment": "free_move", "node": "/lbr/free_move_orchestrator", "trial": 3,
                               "phase": "armed", "held": False, "t": 1e12}
    app.runner.stop = Mock()
    return app


def test_the_dashboard_park_now_asks_the_orchestrator(dash):
    app = running(dash)
    app.bridge.park_now = Mock(return_value=(True, "parking now; then holding at park until Resume"))
    assert app.post("/api/park_now")["ok"]
    app.bridge.park_now.assert_called_once()
    app.runner.stop.assert_not_called()


def test_the_dashboard_park_now_ends_the_launch_if_the_orchestrator_does_not_answer(dash):
    app = running(dash)
    app.bridge.park_now = Mock(return_value=(False, "did not answer within 5 s"))
    assert "SmartPad" in app.post("/api/park_now")["message"]
    app.runner.stop.assert_called_once()


def test_an_arm_lost_status_ends_the_launch_at_once(dash):
    app = running(dash)
    app._on_status({"phase": "arm_lost", "phase_arg": "the arm is not following ROS's commands", "held": True})
    app.runner.stop.assert_called_once()


# ---------------------------------------------------------------- Start's check of the lbr_fri_ros2 fix
def lbr_install(tmp_path, monkeypatch, content: bytes):
    prefix = tmp_path / "ws" / "install" / "lbr_fri_ros2"
    (prefix / "share" / "lbr_fri_ros2").mkdir(parents=True)
    (prefix / "lib").mkdir()
    (prefix / "lib" / "liblbr_fri_ros2.so").write_bytes(content)
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    monkeypatch.delenv(install_check.ALLOW_UNPATCHED, raising=False)
    return prefix


@pytest.mark.parametrize("patched", [True, False])
def test_start_needs_the_patched_command_guard(tmp_path, monkeypatch, patched):
    lbr_install(tmp_path, monkeypatch, b"\x7fELF ... Velocity not in limits for joint '"
                + (b"' (" + install_check.GUARD_MARK + b": this command only)" if patched else b"'"))
    problem = install_check.lbr_guard_problem()
    if patched:
        assert problem is None
    else:
        assert "command-guard fix" in problem and f"tools/apply_lbr_patches.sh {tmp_path / 'ws'}" in problem


def test_the_way_back_starts_without_the_fix(tmp_path, monkeypatch):
    """After tools/apply_lbr_patches.sh --revert: SINTHLAB_ALLOW_UNPATCHED_LBR=1 lets Start run the upstream guard."""
    lbr_install(tmp_path, monkeypatch, b"\x7fELF upstream")
    assert install_check.lbr_guard_problem() is not None
    monkeypatch.setenv(install_check.ALLOW_UNPATCHED, "1")
    assert install_check.lbr_guard_problem() is None


def test_no_lbr_install_is_not_checked(monkeypatch):
    monkeypatch.setenv("AMENT_PREFIX_PATH", "")
    assert install_check.lbr_guard_problem() is None


def test_the_patch_carries_the_mark_start_looks_for():
    patch = (install_check.Path(install_check.__file__).resolve().parents[1] / "patches" / "lbr_fri_ros2"
             / "command_guard_no_latch.patch").read_text()
    assert install_check.GUARD_MARK.decode() in patch
    assert "prev_measured_joint_position_ = lbr_state.measured_joint_position;\n   for" in patch.replace("+", "")



def test_start_is_refused_without_the_command_guard_fix(dash, monkeypatch):
    monkeypatch.setattr(install_check, "lbr_guard_problem", lambda: "lbr_fri_ros2 lacks the command-guard fix")
    with pytest.raises(RuntimeError, match="command-guard fix"):
        go(dash)
    assert dash.launched == []

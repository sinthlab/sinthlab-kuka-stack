"""The wait before a run ends: the parked arm must be still before the status says `held` (helpers/still_watch.py).

On the rig (2026-12-15) a run stopped right after a move ended 1.0 to 1.9 deg from the park, after 5 s there 0.5 deg, and
the cabinet paused after the runs that ended 1.25 and 1.94 deg away.
"""
import math
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from orchestrator_harness import Run
from sinthlab_bringup.actions import still_wait
from sinthlab_bringup.helpers import still_watch as sw
from sinthlab_bringup.helpers.still_watch import StillWatch
from test_pause import call, control


def watch(angle_deg, until=10.0, step=0.01, joint=5):
    """(verdict, when) for an arm whose joint `joint` follows angle_deg(t); None from angle_deg: no state then."""
    w = StillWatch(0.0)
    t = 0.0
    while t < until:
        a = angle_deg(t)
        if a is not None:
            q = np.zeros(7)
            q[joint] = math.radians(a)
            w.add(t, q)
        v = w.verdict(t)
        if v:
            return v, t, w
        t += step
    return None, t, w


def test_an_arm_at_rest_is_still_after_one_window():
    v, t, _ = watch(lambda t: 0.5)                          # 0.5 deg of sag: where it rests does not matter
    assert v == "still" and t == pytest.approx(sw.WINDOW_SEC, abs=0.03)


@pytest.mark.parametrize("tau", [0.2, 0.5, 1.0])
def test_a_settling_arm_is_waited_for(tau):
    """1.4 deg left to go, as on the rig: at the verdict at most 0.1 deg of it is left."""
    v, t, w = watch(lambda t: 0.5 + 1.4 * math.exp(-t / tau))
    assert v == "still" and t < sw.LIMIT_SEC
    assert 1.4 * math.exp(-t / tau) <= 0.1
    assert w.moved_deg() == pytest.approx(1.4 * (1 - math.exp(-t / tau)), abs=0.02)


def test_a_slow_start_is_not_taken_for_rest():
    v, t, _ = watch(lambda t: 1.0 if t < 0.3 else max(0.0, 1.0 - (t - 0.3)))
    assert v == "still" and t > 1.3


def test_an_arm_that_never_settles_ends_the_wait():
    v, t, _ = watch(lambda t: 0.5 * math.sin(6 * t))
    assert v == "limit" and t == pytest.approx(sw.LIMIT_SEC, abs=0.03)


def test_no_robot_state_ends_the_wait_soon():
    v, t, w = watch(lambda t: None)
    assert v == "no_state" and t == pytest.approx(sw.NO_STATE_SEC, abs=0.03) and w.moved_deg() == 0.0
    v, t, _ = watch(lambda t: math.sin(6 * t) if t < 0.7 else None)      # it stops while the arm still moves
    assert v == "no_state" and t == pytest.approx(0.7 + sw.NO_STATE_SEC, abs=0.03)


def test_a_bad_sample_is_skipped():
    w = StillWatch(0.0)
    w.add(0.1, [float("nan")] * 7)
    assert w.verdict(0.2) is None and w.moved_deg() == 0.0


def test_the_action_listens_only_while_it_waits(monkeypatch):
    clock = [0.0]
    monkeypatch.setattr(still_wait, "time", SimpleNamespace(monotonic=lambda: clock[0]))
    node, then = Mock(), Mock()
    a = still_wait.StillWait(node)
    assert not node.create_subscription.called
    a.start(then)
    a.start(Mock())                                         # already waiting: ignored
    assert node.create_subscription.call_count == 1
    on_state, check = node.create_subscription.call_args.args[2], node.create_timer.call_args.args[1]
    for i in range(60):
        clock[0] = i * 0.01
        on_state(SimpleNamespace(measured_joint_position=[0.1] * 7))
        check()
    assert then.call_count == 1 and node.destroy_subscription.called and node.destroy_timer.called
    a.start(then)                                           # it can wait again
    assert node.create_subscription.call_count == 2


def settled_control():
    """test_pause's control, with a settle wait that ends when waits[-1]() is called."""
    c, o = control()
    waits = []
    c.settle_with(waits.append)
    c.held = lambda: c._held and not c._settling            # what the status says
    return c, o, waits


def test_held_is_reported_only_once_the_arm_is_still_after_stop():
    c, o, waits = settled_control()
    call(c._on_stop)
    assert not waits                                        # still parking
    o.parked()
    assert len(waits) == 1 and c._held and not c.held() and c.phases[-1] == "stopped"
    marks = list(o.marks)
    assert call(c._on_stop).message == "already holding at park"         # a second Stop parks nothing again
    assert len(waits) == 1 and o.marks == marks and not o.parking
    waits[0]()
    assert c.held()


def test_pause_and_the_next_trial_do_not_wait():
    c, o, waits = settled_control()
    o.parked()
    assert o.trials == 1 and not waits                      # between trials
    call(c._on_pause)
    o.parked()
    assert c.held() and not waits                           # Pause
    call(c._on_stop)                                        # ... but Stop while paused ends the run
    assert len(waits) == 1 and not c.held()
    waits[0]()
    assert c.held()


def test_a_finished_calibration_waits_and_any_other_end_does_not():
    c, o, waits = settled_control()
    c.end_run("tare_saved", "x", "saved", settle=True)
    assert len(waits) == 1 and not c.held()
    waits[0]()
    assert c.held()
    c, o, waits = settled_control()
    c.end_run("some_fault", "x", "ended")
    assert c.held() and not waits
    c, o, waits = settled_control()
    c.refuse_first_move("the other park")
    call(c._on_stop)
    assert c.held() and not waits                           # the arm never moved


def test_stop_in_a_real_run_reports_held_after_the_arm_is_still(monkeypatch):
    """The orchestrator itself (orchestrator_harness): parked and `stopped` first, `held` a window later."""
    run = Run(monkeypatch, "free_move")
    run.until_marked("armed")
    run.stop()
    run.run_until(lambda: run.status().get("phase") == "stopped", 30)
    t0 = run.sim.t
    assert not run.status()["held"]
    run.run_until(lambda: run.status().get("held"), 30)
    assert sw.WINDOW_SEC <= run.sim.t - t0 <= sw.WINDOW_SEC + 0.1

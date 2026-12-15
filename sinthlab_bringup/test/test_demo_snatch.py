"""The dashboard's demo shows the snatch's hold only after outcomes the orchestrators end with the snatch."""
from types import SimpleNamespace

import pytest


import ros_bridge


def phases_after(outcome, effective):
    bridge = ros_bridge.DemoBridge(on_status=lambda _s: None)
    bridge._exp = SimpleNamespace(key="move_horizontal", node="free_move_orchestrator")
    bridge._meta, bridge._run, bridge._trial, bridge._subject = None, "run", 1, "M1"
    bridge._params, bridge._effective, bridge._pending = {}, dict(effective), {}
    bridge._stopped = bridge._paused = bridge._held = bridge._stop_now = bridge._in_trial = False
    bridge._run_id = 1
    seen = []
    bridge._publish = lambda: seen.append(bridge._phase)
    bridge._sleep = lambda run_id, sec: True

    def body(run_id):
        bridge._phase_to(outcome)
        return True

    bridge._trial_body = body
    bridge._trial_once(1)
    return seen


SNATCH = {"force_release.snatch_after_sec": 0.5}


@pytest.mark.parametrize("outcome", ["reach", "reach_wrong", "choice", "choice_unrewarded", "goal", "forage_done",
                                     "session_end", "response_timeout"])
def test_outcomes_that_snatch_show_the_hold(outcome):
    assert phases_after(outcome, SNATCH)[-3:] == ["snatch_wait", "snatch", "recover_start"]


@pytest.mark.parametrize("outcome", ["early_touch", "safety_trip"])
def test_outcomes_that_park_at_once_show_no_hold(outcome):
    assert "snatch_wait" not in phases_after(outcome, SNATCH)


def test_a_wrong_reach_snatches_like_a_right_one_in_the_demo_too():
    """Zach, 2026-12-07: every wrong choice holds, then snatches (cued, one choice used to park at once)."""
    assert phases_after("reach_wrong", SNATCH)[-3:] == ["snatch_wait", "snatch", "recover_start"]
    assert not hasattr(ros_bridge.DemoBridge(on_status=lambda _s: None), "_parks_at_once")


def test_tasks_without_the_snatch_show_no_hold():
    assert "snatch_wait" not in phases_after("goal", {})      # a task without the snatch setting

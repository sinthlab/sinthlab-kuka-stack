"""The dashboard's demo shows the snatch's hold only after outcomes the orchestrators end with the snatch."""
import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

import ros_bridge  # noqa: E402


def phases_after(outcome, effective, parks_at_once=False):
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
        bridge._parks_at_once = parks_at_once
        bridge._phase_to(outcome)
        return True

    bridge._trial_body = body
    bridge._trial_once(1)
    return seen


SNATCH = {"force_release.snatch_after_sec": 0.5}


@pytest.mark.parametrize("outcome", ["reach", "reach_wrong", "choice", "choice_unrewarded", "goal", "forage_done",
                                     "session_end", "snap", "response_timeout"])
def test_outcomes_that_snatch_show_the_hold(outcome):
    assert phases_after(outcome, SNATCH)[-3:] == ["snatch_wait", "snatch", "recover_start"]


@pytest.mark.parametrize("outcome", ["early_touch", "safety_trip"])
def test_outcomes_that_park_at_once_show_no_hold(outcome):
    assert "snatch_wait" not in phases_after(outcome, SNATCH)


def test_a_wrong_reach_under_cued_one_choice_parks_at_once():
    assert "snatch_wait" not in phases_after("reach_wrong", SNATCH, parks_at_once=True)


def test_tasks_without_the_snatch_show_no_hold():
    assert "snatch_wait" not in phases_after("goal", {})      # the maze, restricted plane

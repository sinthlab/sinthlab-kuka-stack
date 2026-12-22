"""actions/task_runner.py: the orchestrator drives every task through one TaskRunner. What each task's trials do is in
test_orchestrator_scenarios.py (the real orchestrator, end to end); here, which runner a YAML gets, and that the
orchestrator no longer asks which task it runs."""
import re
from pathlib import Path

import pytest

from orchestrator_harness import Run
from sinthlab_bringup.actions import task_runner as tr
from sinthlab_bringup.helpers import tasks

ROOT = Path(__file__).resolve().parents[2]
EXPECTED = {"move_horizontal": tr.CentreOutRunner, "move_vertical": tr.CentreOutRunner,
            "move_rails": tr.CentreOutRunner, "colour_rule": tr.CentreOutRunner, "move_free": tr.FreeReachRunner,
            "chained_reach": tr.ChainRunner, "n_choice": tr.NChoiceRunner, "maze_gen": tr.MazeRunner,
            "forage": tr.ForageRunner, "free_move": tr.FreeMoveRunner, "reach_map": tr.FreeMoveRunner}


@pytest.mark.parametrize("key", [t.key for t in tasks.TASKS])
def test_each_task_gets_its_runner(key, monkeypatch):
    run = Run(monkeypatch, key)
    assert type(run.node.task) is EXPECTED[key]
    assert run.node.task.choice is (key not in ("free_move", "reach_map"))


def test_two_task_blocks_in_one_yaml_are_refused(monkeypatch):
    with pytest.raises(ValueError, match="settings of 2 tasks"):
        Run(monkeypatch, "move_horizontal", {"n_choice.p_max": 0.9})


def test_a_yaml_with_no_task_block_is_a_plain_session(monkeypatch):
    class Node:
        def has_parameter(self, name):
            return False
    runner = tr.make_runner(Node(), None, None, None)
    assert type(runner) is tr.TaskRunner and not runner.choice
    assert runner.reward_events() == (("goal", "session_end"), False)


def test_centre_out_switched_off_is_a_session_on_the_rail(monkeypatch):
    run = Run(monkeypatch, "move_horizontal", {"centre_out.enabled": False})
    assert not run.node.task.choice
    assert run.node.task.reward_events() == (("goal", "session_end"), False)
    assert run.node.task.prepare(1) == tr.Go()


@pytest.mark.parametrize("key,reward", [("free_move", "each_move"), ("reach_map", "each_move"), ("reach_map", "new_best")])
def test_rewards_for_movements_wait_for_the_one_before(key, reward, monkeypatch):
    """Two movements can end long_move.min_gap_sec apart, less than a burst lasts: the second reward's pulses follow
    the first's instead of merging with them."""
    run = Run(monkeypatch, key, {"long_move.reward": reward, "long_move.min_gap_sec": 1.0})
    control = run.node.control
    control._reward = (4, 500, 3, 300)                              # 3 pulses of 500 ms, 300 ms apart: 2.4 s
    first = control.on_event("long_move", 0.12)
    run.sim.t += 1.0
    second = control.on_event("long_move", 0.12)
    assert "delay_ms" not in first and second["delay_ms"] == 1400.0
    run.sim.t += 10.0
    assert "delay_ms" not in control.on_event("long_move", 0.12)    # the queue is empty again


def test_the_orchestrator_names_no_task_monitor():
    """Each task's part of a trial is its runner's; the orchestrator holds one (self.task)."""
    src = (ROOT / "sinthlab_bringup" / "orchestrators" / "free_move_orchestrator.py").read_text()
    code = "\n".join(line.split("#")[0] for line in src.splitlines())
    code = re.sub(r'"""(.|\n)*?"""', "", code)                      # docstrings may name them
    for name in ("centre_out", "n_choice", "free_reach", "forage", "maze", "chain", "long_move", "haptic"):
        assert not re.search(rf"\bself\.{name}\b|_{name}_on\b", code), name


def test_every_runner_ends_its_trial_with_outcomes_trials_csv_knows():
    from sinthlab_bringup.helpers import outcome_tables as ot
    for cls in set(EXPECTED.values()):
        assert set(cls.outcomes) <= set(ot.OUTCOMES), cls.__name__

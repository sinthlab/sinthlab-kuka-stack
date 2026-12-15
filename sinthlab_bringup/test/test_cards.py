"""The dashboard's task menu: the training-stage groups, the cards and their variants (Cued Reaches: horizontal,
vertical, switchable and free), each experiment with its own config and settings, all on one launch file.

    python3 -m pytest sinthlab_bringup/test
"""
from pathlib import Path

import pytest

from testkit import ros_params

ROOT = Path(__file__).resolve().parents[2]

experiments = pytest.importorskip("experiments")

CONFIG, LAUNCH = ROOT / "sinthlab_bringup" / "config", ROOT / "sinthlab_bringup" / "launch"


def params(e):
    return ros_params(e.params_yaml)


def test_each_task_says_whether_it_runs_in_trials_or_sessions():
    """Experiment.unit, not the dashboard group, decides what a live change waits for, the run view's
    numbers and the demo: regrouping the task list must not change it."""
    assert {e.unit for e in experiments.EXPERIMENTS} <= {"trial", "session"}
    assert {e.key for e in experiments.EXPERIMENTS if e.unit == "session"} == {
        "free_move", "reach_map"}


def test_the_task_menu_is_grouped_by_training_stage():
    groups = {}
    for e in experiments.EXPERIMENTS:
        if (e.card or e.key) not in groups.get(e.group, []):
            groups.setdefault(e.group, []).append(e.card or e.key)
    # The Reach Map is run from the monkey's profile, once or twice per animal, not from the task menu (Zach, 2026-12-05).
    assert [g for g, _ in experiments.GROUPS] == ["profile", "handling", "cued_reaching", "routes", "choices", "search"]
    assert experiments.PROFILE == "profile"
    assert groups == {"profile": ["reach_map"], "handling": ["free_move"], "cued_reaching": ["cued_reach", "chained_reach"], "routes": ["maze_gen"],
                      "choices": ["colour_rule", "n_choice"], "search": ["forage"]}
    assert [e.key for e in experiments.EXPERIMENTS if e.card == "cued_reach"] == ["move_horizontal", "move_vertical",
                                                                                   "move_rails", "move_free"]
    assert set(experiments.CARDS) == {"cued_reach"}
    # The generated maze is the only maze (the fixed rails are archived): its own entry, no card.
    assert experiments.BY_KEY["maze_gen"].card == "" and experiments.BY_KEY["maze_gen"].label == "Maze"


def test_every_experiment_has_its_own_config_and_runs_on_the_one_launch_file():
    yamls = [e.params_yaml for e in experiments.EXPERIMENTS]
    assert len(yamls) == len(set(yamls))                     # nothing shared between experiments
    assert {p.name for p in LAUNCH.glob("*.launch.py")} == {     # no task has a launch file of its own
        "free_move.launch.py", "experiment_base.launch.py", "iiwa7_hardware.launch.py", "iiwa7_moveit_apple.launch.py"}
    for e in experiments.EXPERIMENTS:
        assert e.launch_file == "free_move.launch.py" and (CONFIG / f"{e.task}.yaml").exists(), e.key
        if e.node == "free_move_orchestrator":
            assert params(e)["experiment"] == e.key, e.key   # the node records the dashboard's key


def test_cued_reaches_keep_their_modes():
    for key in ("move_horizontal", "move_vertical"):
        e = experiments.BY_KEY[key]
        assert e.card == "cued_reach" and e.paradigm_param == "centre_out.target"
        assert params(e)["centre_out"]["enabled"] is True
    free = experiments.BY_KEY["move_free"]                     # the free variant: the same tabs' meaning
    assert free.card == "cued_reach" and free.variant == "Free (3-D)" and free.paradigm_param == "free_reach.cue"
    assert [k for k, _ in free.paradigms] == ["either", "cued"]


def test_validator_and_live_view_know_every_free_move_task():
    import validate_recording as vr
    for e in experiments.EXPERIMENTS:       # the live view draws every free_move_orchestrator task (_build)
        assert e.node == "free_move_orchestrator", e.key
        assert e.key in vr.EXTRA, e.key


def test_live_view_draws_the_new_shapes():
    import numpy as np
    import live_view
    a = np.array([0.38, 0.01, 0.98])
    shapes = []
    live_view.draw("rays", {"free_move.rail_axis": "rays", "free_move.ray_layout": "3", "free_move.ray_length_m": 0.07},
                   a, shapes.append)
    assert [s["label"] for s in shapes if s["kind"] == "marker"] == ["down end", "30deg end", "150deg end"]
    shapes = []                 # turned (free_move.ray_rotated): an upside-down Y
    live_view.draw("rays", {"free_move.rail_axis": "rays", "free_move.ray_layout": "3", "free_move.ray_length_m": 0.07,
                            "free_move.ray_rotated": True}, a, shapes.append)
    assert [s["label"] for s in shapes if s["kind"] == "marker"] == ["330deg end", "up end", "210deg end"]
    for n, drawn in (("2", 0), ("4", 1)):      # the open junction: its curved outline; none with 2 choices
        shapes = []
        live_view.draw("rays", {"free_move.rail_axis": "rays", "free_move.ray_layout": n, "free_move.ray_length_m": 0.07,
                                "free_move.ray_junction_m": 0.03}, a, shapes.append)
        edge = [s for s in shapes if s["role"] == "option"]
        assert len(edge) == drawn
    reach = np.linalg.norm(np.array(edge[0]["pts"]) - a, axis=1)
    assert edge[0]["kind"] == "poly" and reach.max() == pytest.approx(0.03) and reach.min() == pytest.approx(0.0124, abs=1e-4)
    shapes = []
    live_view.draw("rule", {"free_move.rail_axis": "frontal", "centre_out.free_reach_m": 0.12}, a, shapes.append)
    assert [s["id"] for s in shapes if s["kind"] == "marker"] == ["end:left", "end:right"]
    shapes = []                 # the Reach Map is free in the same plane, with no choice to make (it drew one once)
    live_view.draw("free", {"free_move.rail_axis": "frontal", "centre_out.free_reach_m": 0.12}, a, shapes.append)
    assert not [s for s in shapes if s["kind"] == "marker"]


def test_live_view_passes_on_each_ends_reward_probability():
    """N-Choice: the node's status carries each end's reward probability now (reward_p); the live view hands
    it to the page, which labels the ends with it (static/live_view.js). Nothing without a status."""
    import live_view
    view = live_view.LiveView(bridge=object())
    view.update("n_choice", {}, {"trial": 2, "phase": "armed", "reward_p": {"up": 0.9, "down": 0.42}})
    assert view.live({"trial": 2, "phase": "armed", "reward_p": {"up": 0.9, "down": 0.42}})["reward_p"] == {
        "up": 0.9, "down": 0.42}
    assert view.live(None)["reward_p"] is None


def test_n_choice_picks_its_number_of_choices_in_the_task_settings():
    """Rig results 2026-12-07, follow-up 4: N-Choice's number of choices is a drop-down among its Task settings, not
    seven tabs. It stays its paradigm (run names, history); every other task keeps its tabs."""
    params = pytest.importorskip("params")
    e = experiments.BY_KEY["n_choice"]
    assert not e.paradigm_tabs and e.paradigm_param == "free_move.ray_layout"
    assert e.task_settings[0] == "free_move.ray_layout" and len(e.paradigms) == 7
    row = next(r for r in params.ExperimentParams(e).describe() if r["name"] == e.paradigm_param)
    assert not row["hidden"] and row["layer"] == "task" and row["choices"] == [k for k, _ in e.paradigms]
    assert row["label"] == "Number of choices"
    for other in experiments.EXPERIMENTS:
        if other.paradigms and other.key != "n_choice":
            assert other.paradigm_tabs, other.key
            hidden = next(r for r in params.ExperimentParams(other).describe() if r["name"] == other.paradigm_param)
            assert hidden["hidden"], other.key          # the tabs choose it


def test_the_elastic_s_return_speed_is_on_the_task_page_while_the_elastic_is_on():
    """Zach, rig 2026-12-15: next to the stiffness, and shown only with the elastic on (the page hides a row whose
    shown_when does not hold), so the front pages stay short. Every setting in a shown_when is on the same Task page."""
    import params as pm
    from sinthlab_bringup.helpers import live_params
    from sinthlab_bringup.helpers.tasks.base import ELASTIC
    ret, stiff = "free_move.spring.return_speed_mps", "free_move.spring.stiffness_n_per_m"
    for e in experiments.EXPERIMENTS:
        rows = {r["name"]: r for r in pm.ExperimentParams(e).describe()}
        for name, when in live_params.SHOWN_WHEN.items():
            if name in e.task_settings:
                for other, want in when.items():
                    row = rows[other]
                    assert other in e.task_settings and (row["type"] == "bool" if want is True else want in row["choices"]), (
                        e.key, name)
        if ret not in e.task_settings:
            assert not set(ELASTIC) & set(e.task_settings), e.key            # the Reach Map, Foraging: none of them
            continue
        assert rows[ret]["layer"] == "task" and rows[ret]["shown_when"] == {"free_move.spring.enabled": True}, e.key
        assert rows[ret]["label"] == "Elastic return speed [m/s]" and rows[stiff]["shown_when"] is None
        names = list(rows)
        assert names.index(ret) == names.index(stiff) + 1, e.key             # drawn in this order: next to it

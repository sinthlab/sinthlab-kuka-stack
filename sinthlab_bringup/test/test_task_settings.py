"""The parts the task monitors share: helpers/task_settings.py (a task's settings, read, checked and kept on a bad
live change; the box check of the dashboard) and helpers/maze_gen.PathProgress (how far along a maze or felt track the
arm has got). What each task's trials do with them is in test_orchestrator_scenarios.py."""
from pathlib import Path
from types import SimpleNamespace

import pytest

from sinthlab_bringup.helpers import free_reach as fr, maze_gen as mg
from sinthlab_bringup.helpers.task_settings import TaskSettings, box_params_problem, ordered

ROOT = Path(__file__).resolve().parents[2]
PKG = ROOT / "sinthlab_bringup" / "sinthlab_bringup"


def settings(params, errors, **kw):
    """Settings of one number, `a.n`, which must be positive."""
    return TaskSettings("Task", ("a.n",), lambda get: {"n": float(get("a.n"))},
                        lambda s: None if s["n"] > 0 else "a.n must be > 0", params.__getitem__, errors.append, **kw)


def test_bad_settings_at_start_up_refuse_to_start():
    with pytest.raises(ValueError, match="^Task: a.n must be > 0$"):
        settings({"a.n": 0}, [])


def test_a_live_change_is_checked_with_the_others_pending():
    s = settings({"a.n": 1}, [])
    assert s.check("a.n", 2, {}) is None
    assert s.check("a.n", -1, {}) == "a.n must be > 0"
    assert s.check("b.other", -1, {}) is None                 # not this task's: someone else's check
    assert s.read({"a.n": 5}) == {"n": 5.0}


def test_reload_keeps_the_previous_settings_on_a_problem_and_says_so():
    params, errors = {"a.n": 1}, []
    s = settings(params, errors)
    params["a.n"] = 3
    assert s.reload() == {"n": 3.0} and s.now == {"n": 3.0} and errors == []
    params["a.n"] = -2
    assert s.reload() == {"n": 3.0}
    assert errors == ["Task: a.n must be > 0; keeping the previous settings."]


def test_carry_keeps_what_stays_for_the_run():
    params = {"a.n": 1}
    s = settings(params, [], carry=lambda new, old: new.update(first=old.get("first", old["n"])))
    params["a.n"] = 4
    assert s.reload() == {"n": 4.0, "first": 1.0}


def test_ordered():
    get = {"x.min": 1, "x.max": 2}.__getitem__
    assert ordered("x.min", "x.max", get) is None
    assert ordered("x.max", "x.min", get) == "x.max must be <= x.min"


def test_box_params_problem_reports_a_missing_setting_and_runs_first_before_the_box():
    box = {"free_move.box.preset": "standard"}
    read = lambda get: float(get("t.m"))                     # noqa: E731
    fits = lambda m, lo, hi: None if m <= hi[1] else "too far"  # noqa: E731
    assert box_params_problem({**box, "t.m": 0.1}, "t", read, fits) is None
    assert box_params_problem({**box, "t.m": 0.5}, "t", read, fits) == "too far"
    assert box_params_problem({**box, "t.m": 0.5}, "t", read, fits, lambda v: "first") == "first"
    assert box_params_problem(box, "t", read, fits) == "t settings: 't.m'"
    assert "t settings: free_move.box.preset" in box_params_problem({"free_move.box.preset": "x", "t.m": 0}, "t", read, fits)


def test_free_reach_and_chain_say_which_point_is_outside_the_box_the_same_way():
    lo, hi = (-0.05, -0.1, -0.1), (0.05, 0.1, 0.1)
    msg = fr.frontal_box_problem([fr.unit("up") * 0.2], lo, hi, "a trial", "do less")
    assert msg == "a trial needs the apple 20.0 cm up from the start, outside the box (free_move.box, 5 mm margin): do less"
    assert fr.frontal_box_problem([fr.unit("left") * 0.09], lo, hi, "a trial", "do less") is None


# ---------------------------------------------------------------- PathProgress
MAZE = SimpleNamespace(route_len_m=0.20, branch_len_m=[0.06])
TOL = 0.01


def walk(*positions):
    p = mg.PathProgress(MAZE, TOL)
    return [p.update(*pos) for pos in positions], p


def test_the_goal_counts_end_tol_short_of_the_route_s_end():
    events, p = walk((0, 0.05), (0, 0.18), (0, 0.19))
    assert events == [[], [], [("goal", None)]]
    assert p.farthest_m == 0.19


def test_a_dead_end_is_entered_reached_once_per_visit_and_left():
    events, p = walk((0, 0.05), (1, 0.0), (1, 0.05), (1, 0.06), (0, 0.05), (1, 0.0), (1, 0.055))
    assert events == [[], [("branch", 1)], [("dead_end", 1)], [], [("route", 1)], [("branch", 1)], [("dead_end", 1)]]
    assert p.farthest_m == 0.05                         # only the route counts


def test_a_dead_end_entered_part_way_along_needs_min_travel_more():
    """A T's bar can put the arm on to a dead end near its end: it must still move MIN_TRAVEL_M along it."""
    entry = MAZE.branch_len_m[0] - TOL / 2                  # already past where its end would count
    events, _ = walk((1, entry), (1, entry + mg.MIN_TRAVEL_M / 2), (1, min(entry + mg.MIN_TRAVEL_M, 0.06)))
    assert events == [[("branch", 1)], [], [("dead_end", 1)]]


def test_maze_and_chain_share_path_progress_and_the_monitors_share_task_settings():
    """The checks the monitors used to keep a copy of each live in one place."""
    for f in ("actions/maze_monitor.py", "helpers/chain_reach.py"):
        assert "_reached_at" not in (PKG / f).read_text(), f
    for f in ("actions/free_reach.py", "actions/chain_reach.py", "actions/forage.py"):
        src = (PKG / f).read_text()
        assert "TaskSettings(" in src and "keeping the previous settings" not in src, f

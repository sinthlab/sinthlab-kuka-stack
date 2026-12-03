"""A reach's end tolerance against its rail, and the generated maze's against its dead ends and goal: an end must
lie at least reach_targets.MIN_TRAVEL_M beyond its tolerance, so a hand that has not moved never counts as reaching
it. Checked in every path a value can take: the shipped YAMLs, a profile's reach, the dashboard's edits and Start,
a live edit (dashboard and node), the node's construction, and the monitors themselves.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_centre_out_monitor as stubs  # noqa: E402  (ROS stand-ins)
from test_live_edits import dashboard  # noqa: E402,F401  (fixture)
from sinthlab_bringup.helpers import live_params, maze_gen as mg, reach_targets as rt  # noqa: E402
from sinthlab_bringup.actions.centre_out import CentreOutMonitor  # noqa: E402
from sinthlab_bringup.actions.maze_monitor import MazeMonitor  # noqa: E402

CONFIG = ROOT / "sinthlab_bringup" / "config"
TOL = "centre_out.end_tol_m"


def task(name):
    return stubs_flat(next(iter(yaml.safe_load((CONFIG / name).read_text()).values()))["ros__parameters"])


def stubs_flat(d, prefix=""):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(stubs_flat(v, f"{prefix}{k}."))
        else:
            out[f"{prefix}{k}"] = v
    return out


# ---------------------------------------------------------------- the rule
def test_each_end_must_lie_beyond_its_tolerance_on_its_own():
    assert rt.tolerance_problem([("left", 0.15), ("right", 0.15)], 0.02) is None
    assert rt.tolerance_problem([("left", 0.01), ("right", 0.01)], 0.005) is None        # 1 cm, 5 mm: usable
    problem = rt.tolerance_problem([("left", 0.01), ("right", 0.15)], 0.02)
    assert "left end" in problem and "at most 0.5 cm" in problem
    assert "right end" in rt.tolerance_problem([("left", 0.15), ("right", 0.012)], 0.01)
    assert rt.tolerance_problem([("left", 0.0), ("right", 0.15)], 0.005)                 # an end at the centre
    # The monitor's own thresholds never reach the centre, whatever the tolerance.
    assert rt.end_thresholds(-0.01, 0.15, 0.02) == (-rt.MIN_TRAVEL_M, pytest.approx(0.13))
    assert rt.end_thresholds(-0.15, 0.15, 0.0) == (-0.15, 0.15)


@pytest.mark.parametrize("yaml_name", ["pretrain_move_horizontal.yaml", "pretrain_move_vertical.yaml",
                                       "pretrain_move_rails.yaml", "colour_rule.yaml"])
def test_the_shipped_tasks_pass(yaml_name):
    assert live_params.choice_geometry_problem(task(yaml_name)) is None


@pytest.mark.parametrize("yaml_name,over,end", [
    ("pretrain_move_horizontal.yaml", {"free_move.rail_min_m": -0.01}, "left"),
    ("pretrain_move_horizontal.yaml", {"free_move.rail_max_m": 0.02}, "right"),
    ("pretrain_move_vertical.yaml", {"free_move.rail_min_m": -0.02}, "down"),
    ("pretrain_move_vertical.yaml", {"free_move.rail_max_m": 0.01}, "up"),
    ("colour_rule.yaml", {"free_move.rail_min_m": -0.02}, "left"),
    # Rails (switchable): all four ends, whichever rail is in force (rails.axis is live).
    ("pretrain_move_rails.yaml", {"rails.left_m": 0.02}, "horizontal rail's left"),
    ("pretrain_move_rails.yaml", {"rails.right_m": 0.02}, "horizontal rail's right"),
    ("pretrain_move_rails.yaml", {"rails.down_m": 0.02, "rails.axis": "horizontal"}, "vertical rail's down"),
    ("pretrain_move_rails.yaml", {"rails.up_m": 0.02}, "vertical rail's up"),
])
def test_an_asymmetric_short_end_is_refused(yaml_name, over, end):
    p = {**task(yaml_name), **over}
    assert p[TOL] == 0.02
    problem = live_params.choice_geometry_problem(p)
    assert problem and f"the {end} end" in problem
    # A tolerance that fits the short end makes it usable again.
    shortest = min(abs(v) for v in over.values() if isinstance(v, float))
    assert live_params.choice_geometry_problem({**p, TOL: shortest - rt.MIN_TRAVEL_M}) is None


def test_off_or_without_a_rail_nothing_is_checked():
    p = {**task("pretrain_move_horizontal.yaml"), "free_move.rail_min_m": -0.01}
    assert live_params.choice_geometry_problem({**p, "centre_out.enabled": False}) is None
    rule = task("colour_rule.yaml")
    assert live_params.choice_geometry_problem({**rule, "free_move.rail_axis": "frontal",
                                                "free_move.rail_min_m": -0.01}) is None


# ---------------------------------------------------------------- edits and live edits
def test_an_edit_is_checked_against_the_other_values():
    p = task("pretrain_move_horizontal.yaml")
    assert live_params.check_value(TOL, 0.02, p) is None
    short = {**p, "free_move.rail_min_m": -0.012}
    assert "left end" in live_params.check_value(TOL, 0.02, short)                    # the tolerance, live
    assert live_params.check_value(TOL, 0.007, short) is None
    assert "left end" in live_params.check_value("free_move.rail_min_m", -0.012, p)  # the rail, per run
    off = {**short, "centre_out.enabled": False}
    assert "left end" in live_params.check_value("centre_out.enabled", True, off)    # turning the reach on
    rails = task("pretrain_move_rails.yaml")
    assert "vertical rail's up" in live_params.check_value("rails.up_m", 0.02, rails)


def test_the_node_refuses_a_live_tolerance_its_rail_cannot_take(monkeypatch):
    """ExperimentControl's gate: the context it builds from the node's parameters includes the rail's ends."""
    import test_reward_burst as burst
    from sinthlab_bringup.helpers import experiment_control as ec
    monkeypatch.setattr(ec, "SetParametersResult", SimpleNamespace)
    node = stubs.FakeNode({**task("pretrain_move_horizontal.yaml"), "free_move.rail_min_m": -0.012,
                           TOL: 0.005})
    ctl = burst.control(None)
    ctl._experiment, ctl._node, ctl._smartpad = "move_horizontal", node, Mock()
    ctl._smartpad.translational_stiffness.return_value = None
    ctl._validators, ctl._pending, ctl._immediate, ctl._change_log = [], {}, {}, None
    ctl._publish = lambda: None
    refused = ctl._gate([SimpleNamespace(name=TOL, value=0.02)])
    assert not refused.successful and "left end" in refused.reason
    assert ctl._gate([SimpleNamespace(name=TOL, value=0.007)]).successful


# ---------------------------------------------------------------- the profile and the dashboard
def short_profile(post):
    post("/api/subject", subject="M1")
    post("/api/profile/save", exp="move_horizontal",
         values={"reach.left_m": 0.01, "reach.right_m": 0.15, "reach.down_m": 0.07, "reach.up_m": 0.07})


def test_a_short_profile_reach_is_flagged_and_start_refuses_it(dashboard):  # noqa: F811
    import profiles
    import experiments as ex
    app, post = dashboard()
    short_profile(post)
    exp = ex.BY_KEY["move_horizontal"]
    p = app.params["move_horizontal"]
    assert p.current()["free_move.rail_min_m"] == -0.01 and p.current()[TOL] == 0.02
    _, notes, _ = profiles.overlay(app.profile, exp, p.base())
    assert "Too long for this monkey" in notes[TOL]
    with pytest.raises(ValueError, match="Not starting: centre_out.end_tol_m .* left end"):
        post("/api/start", experiment="move_horizontal", subject="M1")
    with pytest.raises(ValueError, match="left end"):                 # an edit that keeps it does not pass
        app.edit_params(p, TOL, 0.012)
    app.edit_params(p, TOL, 0.005)                                     # a tolerance that fits: Start runs
    post("/api/start", experiment="move_horizontal", subject="M1")
    assert app.runner.state == "running"


def test_a_dashboard_live_edit_is_checked_against_the_runs_rail(dashboard):  # noqa: F811
    app, post = dashboard()
    short_profile(post)
    app.edit_params(app.params["move_horizontal"], TOL, 0.005)
    post("/api/start", experiment="move_horizontal", subject="M1")
    app.status = lambda: {"experiment": "move_horizontal", "stale": False, "live": {TOL: 0.005}, "pending": {}}
    with pytest.raises(ValueError, match="left end"):
        post("/api/live", name=TOL, value=0.02)
    app.bridge.set_params.assert_not_called()
    post("/api/live", name=TOL, value=0.005)
    app.bridge.set_params.assert_called_once()


def test_the_node_refuses_to_start_with_a_tolerance_its_rail_cannot_take(monkeypatch):
    """FreeMoveOrchestratorNode's construction: the geometry check runs before any action is built."""
    import importlib.util
    for module in ("actions.move_to_position_joint_space", "actions.park_move", "actions.switch_controller",
                   "actions.safety_stop_monitor", "actions.force_release_waiter", "actions.audio_cue",
                   "actions.visual_cue", "actions.ring_state_cue", "actions.quiet_gate", "actions.trial_recorder",
                   "helpers.experiment_control"):
        monkeypatch.setitem(sys.modules, "sinthlab_bringup." + module, MagicMock())
    values = {}

    class Node(stubs.FakeNode):
        def __init__(self, name, **kw):
            super().__init__(values)

    monkeypatch.setattr(sys.modules["rclpy.node"], "Node", Node, raising=False)
    spec = importlib.util.spec_from_file_location("tolerance_construction_test",
                                                  ROOT / "sinthlab_bringup/orchestrators/free_move_orchestrator.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)

    class Built(Exception):
        pass

    monkeypatch.setattr(module, "AdmittanceMoveAction", Mock(side_effect=Built))
    for yaml_name, short in [("pretrain_move_horizontal.yaml", {"free_move.rail_max_m": 0.012}),
                             ("pretrain_move_rails.yaml", {"rails.down_m": 0.012})]:
        values.clear()
        values.update({**task(yaml_name), **short})
        with pytest.raises(ValueError, match="end_tol_m"):
            module.FreeMoveOrchestratorNode()
        values[TOL] = 0.007
        with pytest.raises(Built):                       # past the check, on to the admittance
            module.FreeMoveOrchestratorNode()


# ---------------------------------------------------------------- the centre-out monitor
def monitor(ends, tol, target="either"):
    node = stubs.FakeNode({"centre_out.enabled": True, "centre_out.target": target, "centre_out.max_repeats": 0,
                           TOL: tol, "centre_out.quarter_left": 3, "centre_out.quarter_right": 1})
    arm = stubs.FakeArm("y", ends)
    return node, arm, CentreOutMonitor(node, arm)


def test_a_short_reach_scores_only_after_the_hand_moves():
    node, arm, mon = monitor((-0.01, 0.01), 0.005)
    assert stubs.run_to(node, arm, mon, 0.0) is None
    assert stubs.run_to(node, arm, mon, -0.004) is None
    mon.stop()
    assert stubs.run_to(node, arm, mon, -0.0051) == ("left", True)
    # A tolerance that slipped past the checks (a race) still cannot pay a hand at the start.
    node, arm, mon = monitor((-0.01, 0.15), 0.02)
    assert stubs.run_to(node, arm, mon, 0.0) is None


def test_can_correct_on_a_short_rail_counts_a_second_visit_to_the_wrong_end():
    node, arm, mon = monitor((-0.01, 0.01), 0.005, target="retry")
    mon.pick_target()
    wrong = mon._picker.other(mon._target)
    side = -1 if wrong == "left" else 1
    wrongs = []
    mon.start(lambda end, ok: None, wrongs.append)

    def at(x):
        arm.x = x
        for tick in node.timers:
            tick()

    at(side * 0.008)
    at(side * 0.004)            # out of the end's zone, not yet back past the centre
    at(side * 0.008)
    assert wrongs == [wrong]
    at(-side * 0.001)           # past the centre: the next arrival counts again
    at(side * 0.008)
    assert wrongs == [wrong, wrong]


# ---------------------------------------------------------------- the generated maze
def maze_values(**over):
    p = stubs_flat(yaml.safe_load((CONFIG / "maze_gen.yaml").read_text())["/**"]["ros__parameters"])
    p.update({"maze.turns": 1, "maze.forks": 1, "maze.corner_radius_m": 0.0, "maze.cell_m": 0.02,
              "maze.branch_cells": 1, "maze.seed": 1})
    p.update(over)
    return p


def test_the_shipped_maze_passes():
    p = stubs_flat(yaml.safe_load((CONFIG / "maze_gen.yaml").read_text())["/**"]["ros__parameters"])
    assert mg.params_problem(p, "M1") is None


@pytest.mark.parametrize("r", [0.0, 0.005, 0.015])
def test_the_shortest_dead_end_is_the_generators_own(r):
    s = mg.MazeSettings(turns=4, forks=2, corner_radius_m=r, cell_m=0.02, branch_cells=3)
    short = mg.shortest_branch_m(s)
    drawn = [v for seed in range(1, 40) for v in mg.generate(s, seed).branch_len_m]
    assert min(drawn) == pytest.approx(short, abs=1e-9)
    assert mg.shortest_branch_m(mg.MazeSettings(forks=0)) is None


def test_a_tolerance_too_long_for_the_shortest_dead_end_is_refused_everywhere(dashboard):  # noqa: F811
    p = maze_values(**{"maze.end_tol_m": 0.03})
    assert "shortest dead end" in mg.params_problem(p, "M1") and "at most 1.5 cm" in mg.params_problem(p, "M1")
    assert mg.params_problem({**p, "maze.end_tol_m": 0.015}, "M1") is None
    # The node's live check (MazeMonitor.check_live, through the admittance's maze_problem).
    m = mg.maze_for({**p, "maze.end_tol_m": 0.01}, "M1")
    node = stubs.FakeNode({**p, "maze.end_tol_m": 0.01})
    adm = SimpleNamespace(maze=lambda: m, maze_summary=lambda: "test",
                          maze_problem=lambda over: mg.params_problem({**node.params, **over}, "M1"))
    mon = MazeMonitor(node, adm, lambda *a: None)
    assert "shortest dead end" in mon.check_live("maze.end_tol_m", 0.03, {})
    assert mon.check_live("maze.end_tol_m", 0.015, {}) is None
    assert "shortest dead end" in mon.check_live("maze.cell_m", 0.012, {})            # the layout, with it
    # The dashboard: an edit for the next run, and Start.
    app, post = dashboard()
    post("/api/subject", subject="M1")
    q = app.params["maze_gen"]
    for k in ("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.cell_m", "maze.branch_cells", "maze.seed"):
        app.edit_params(q, k, p[k])
    with pytest.raises(ValueError, match="shortest dead end"):
        app.edit_params(q, "maze.end_tol_m", 0.03)
    app.edit_params(q, "maze.end_tol_m", 0.015)


def test_a_maze_without_dead_ends_checks_only_its_goal():
    p = maze_values(**{"maze.forks": 0, "maze.end_tol_m": 0.03, "maze.turns": 2})
    m = mg.maze_for(p, "M1")
    assert not m.branch_len_m and mg.tolerance_problem(m) is None
    assert m.route_len_m - 0.03 >= rt.MIN_TRAVEL_M
    # A straight route as short as the tolerance: another draw is taken, or it is refused with the reason.
    s = mg.MazeSettings(turns=0, forks=0, corner_radius_m=0.0, cell_m=0.01, branch_cells=1, end_tol_m=0.03,
                        left_m=0.03, right_m=0.03, depth_m=0.02)
    with pytest.raises(ValueError, match="goal would count"):
        mg.generate(s, 1)
    long_enough = mg.generate(mg.MazeSettings(**{**s.__dict__, "left_m": 0.04, "right_m": 0.04}), 1)
    assert long_enough.route_len_m - 0.03 >= rt.MIN_TRAVEL_M


def test_entering_a_dead_end_and_reaching_it_stay_distinct():
    p = maze_values(**{"maze.end_tol_m": 0.015})
    m = mg.maze_for(p, "M1")
    assert m.branch_len_m == [pytest.approx(0.02)]
    marks = []
    node = stubs.FakeNode(p)
    arm = Mock()
    arm.maze.return_value = m
    arm.rest_offset_from_anchor.return_value = np.zeros(3)
    mon = MazeMonitor(node, arm, lambda t, a: marks.append((t, a)))
    mon.start(Mock())
    for s, want in [(0.0001, []), (0.0049, []), (0.0051, [1])]:
        arm.maze_position.return_value = (1, s)
        mon._tick()
        assert mon.result()["branches_entered"] == [1] and mon.result()["dead_ends_reached"] == want
    assert [t for t, _ in marks] == ["maze_branch", "dead_end"]
    # A tolerance that slipped past the checks (a race) still counts neither end at its entry.
    node.params["maze.end_tol_m"] = 0.03
    mon.reload()
    mon.start(Mock())
    arm.maze_position.return_value = (1, 0.0001)
    mon._tick()
    assert mon.result()["dead_ends_reached"] == []
    arm.maze_position.return_value = (0, 0.0001)
    mon._tick()
    assert not mon.result()["goal"]

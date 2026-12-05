"""Cued Reaches, Rails (switchable): helpers/switch_rails.py, the centre-out monitor following a switch, the
admittance changing rail on reload, the profile's reach and the trial table.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

import test_centre_out_monitor as stubs  # noqa: E402  (ROS stand-ins)
from sinthlab_bringup.helpers import switch_rails as sr, live_params  # noqa: E402
from sinthlab_bringup.actions.centre_out import CentreOutMonitor  # noqa: E402

CFG = ROOT / "sinthlab_bringup" / "config" / "pretrain_move_rails.yaml"


def flat(d, prefix=""):
    out = {}
    for k, v in d.items():
        if isinstance(v, dict):
            out.update(flat(v, f"{prefix}{k}."))
        else:
            out[f"{prefix}{k}"] = v
    return out


def params():
    return flat(next(iter(yaml.safe_load(CFG.read_text()).values()))["ros__parameters"])


def test_the_rail_in_force_and_its_ends():
    p = params()
    assert p["free_move.rail_axis"] == "switch" and p["rails.axis"] == "horizontal"
    assert sr.current(p.__getitem__) == ("y", -0.15, 0.15)
    assert sr.current({**p, "rails.axis": "vertical"}.__getitem__) == ("z", -0.07, 0.07)
    with pytest.raises(ValueError):
        sr.base_axis("diagonal")
    # The dashboard's view of any task's rail: a fixed one, this one, or none.
    assert sr.effective({"free_move.rail_axis": "z", "free_move.rail_min_m": -0.07, "free_move.rail_max_m": 0.07}) \
        == ("z", -0.07, 0.07)
    assert sr.effective({**p, "rails.axis": "vertical"}) == ("z", -0.07, 0.07)
    assert sr.effective({"free_move.rail_axis": "none"}) is None


def test_the_switch_is_live_and_the_ends_per_run():
    assert live_params.is_live("move_rails", "rails.axis")
    assert not live_params.is_live("move_rails", "rails.left_m")       # both rails are checked at start-up
    assert not live_params.is_live("move_vertical", "rails.axis")
    assert live_params.check_value("rails.axis", "vertical") is None
    assert live_params.check_value("rails.axis", "diagonal")
    # Same start pose and CLIK posture as Move Vertical: nothing else changes with the rail.
    v = flat(next(iter(yaml.safe_load((CFG.parent / "pretrain_move_vertical.yaml").read_text()).values()))["ros__parameters"])
    assert params()["move_to_start.target_joint_position"] == v["move_to_start.target_joint_position"]


class SwitchArm(stubs.FakeArm):
    """The admittance with a rail that reload() may change (rails.axis), as actions/admittance_move.py."""

    def __init__(self, node):
        self.node = node
        super().__init__(*self._rail())

    def _rail(self):
        axis, lo, hi = sr.current(lambda n: self.node.params[n])
        return axis, (lo, hi)

    def reload(self):
        self.axis, self.ends = self._rail()


def test_the_centre_out_follows_a_switch_from_the_next_trial():
    p = {k: v for k, v in params().items() if k.startswith(("centre_out.", "rails."))}
    node = stubs.FakeNode(p)
    arm = SwitchArm(node)
    mon = CentreOutMonitor(node, arm)
    node.params["centre_out.target"] = "cued"
    mon.reload()
    assert mon.pick_target() in ("left", "right")
    node.params["rails.axis"] = "vertical"                      # set live; applies at the trial boundary
    arm.reload()
    mon.reload()
    assert mon.mode() == "cued" and mon.pick_target() in ("down", "up")
    goal = mon._target
    assert mon.quarters() == [2 if goal == "down" else 0]
    got = []
    mon.start(lambda end, ok: got.append((end, ok)))
    arm.x = -0.065 if goal == "down" else 0.065                 # within end_tol_m of the cued end
    for tick in node.timers:
        tick()
    assert got == [(goal, True)]


def _cfg(name):
    return flat(next(iter(yaml.safe_load((CFG.parent / name).read_text()).values()))["ros__parameters"])


def test_rails_has_everything_the_fixed_rails_have():
    """Rails (switchable) is to replace Cued Reaches Horizontal and Vertical: it has every setting they have
    (the haptic guidance and the force sensor included), apart from their fixed rail ends, with the haptic and
    sensor values they share. The buzz's start differs (10 cm on the horizontal rail, 5 cm on the vertical one):
    one value serves both rails here, the vertical rail's, since 10 cm would buzz from the centre of a 7 cm rail.
    The Color Rule never gets haptics: the buzz would point at the rule's answer."""
    rails = params()
    h, v = _cfg("pretrain_move_horizontal.yaml"), _cfg("pretrain_move_vertical.yaml")
    for name, fixed in (("horizontal", h), ("vertical", v)):
        missing = set(fixed) - set(rails) - {"free_move.rail_min_m", "free_move.rail_max_m"}
        assert not missing, (name, sorted(missing))
    for k in h:
        if k.startswith(("haptic.", "end_effector.")) and h[k] == v.get(k):
            assert rails[k] == h[k], k
    assert rails["haptic.enabled"] is True and rails["end_effector.fsr_rate_hz"] > 0
    assert rails["haptic.ramp_start_m"] == v["haptic.ramp_start_m"] < rails["rails.up_m"]
    assert not any(k.startswith("haptic.") for k in _cfg("colour_rule.yaml"))


def test_the_haptic_distance_follows_a_switch():
    """The buzz is driven by the distance to the goal end of the rail in force (centre_out.distance_to_goal)."""
    p = {k: v for k, v in params().items() if k.startswith(("centre_out.", "rails."))}
    node = stubs.FakeNode(p)
    arm = SwitchArm(node)
    mon = CentreOutMonitor(node, arm)
    node.params["centre_out.target"] = "either"
    mon.reload()
    mon.pick_target()
    mon.start(lambda end, ok: None)
    arm.x = 0.12
    assert mon.distance_to_goal() == pytest.approx(0.03)        # 3 cm short of the right end (0.15)
    mon.stop()
    node.params["rails.axis"] = "vertical"
    arm.reload()
    mon.reload()
    mon.pick_target()
    mon.start(lambda end, ok: None)
    arm.x = 0.06
    assert mon.distance_to_goal() == pytest.approx(0.01)        # 1 cm short of the up end (0.07)


def test_the_profile_reach_sets_all_four_ends():
    sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))
    profiles = pytest.importorskip("profiles")
    ex = pytest.importorskip("experiments")
    exp = ex.BY_KEY["move_rails"]
    reach = {"reach.left_m": 0.12, "reach.right_m": 0.13, "reach.down_m": 0.05, "reach.up_m": 0.06}
    ctx = params()
    assert profiles.reach_values(exp, reach, ctx) == {"rails.left_m": 0.12, "rails.right_m": 0.13,
                                                     "rails.down_m": 0.05, "rails.up_m": 0.06}
    assert profiles.mapped(exp, ctx)["rails.up_m"] == "reach.up_m"
    assert profiles.from_task(exp, ctx)["reach.left_m"] == 0.15


def test_the_trial_table_names_the_rail():
    from sinthlab_bringup.helpers import outcome_tables as ot
    ev = lambda n, dt, a=None: {"event": n, "arg": a, "t_wall": 1.8e9 + dt}   # noqa: E731
    meta = {"experiment": "move_rails", "trial_index": 1,
            "params": {"centre_out.target": "cued", "rails.axis": "vertical"},
            "events": [ev("trial_start", 0, 1), ev("cue_go", 3), ev("target", 3, "up"), ev("reach", 4, "up"),
                       ev("trial_end", 4, 1)]}
    row = ot.trial_row(meta)
    assert (row["rail"], row["chosen_end"], row["correct"]) == ("vertical", "up", 1)
    fixed = ot.trial_row({**meta, "experiment": "move_horizontal",
                          "params": {"centre_out.target": "cued", "free_move.rail_axis": "y"}})
    assert fixed["rail"] == "horizontal"


def test_the_admittance_changes_rail_on_reload():
    from sinthlab_bringup.actions.admittance_move import AdmittanceMoveAction
    adm = AdmittanceMoveAction.__new__(AdmittanceMoveAction)      # without the robot model and posture checks
    adm._node, adm._p, adm._shape = stubs.FakeNode(params()), "free_move.", "switch"
    adm._rail, adm._open = adm._switch_rail(), (-0.15, 0.0)        # a restricted trial left half the rail closed
    assert adm.rail_axis() == "y" and adm.rail_ends() == (-0.15, 0.15)
    adm._node.params["rails.axis"] = "vertical"
    adm.reload()
    assert adm.rail_axis() == "z" and adm.rail_ends() == (-0.07, 0.07) and adm._open is None
    assert np.allclose(adm._rail[0], [0, 0, 1])
    assert any("vertical rail" in m for _, m in adm._node.log.lines)


class _RosNode(stubs.FakeNode):
    """The fake node, with what AdmittanceMoveAction's constructor also asks of a real one."""

    def get_namespace(self):
        return "/lbr"

    def create_subscription(self, *args):
        return None

    def create_publisher(self, *args):
        from unittest.mock import Mock
        return Mock()


def _construct(monkeypatch, task_params, problem_for=lambda direction: None):
    """AdmittanceMoveAction built the way the orchestrator builds it, from a task's YAML values. The robot model is a
    stand-in; the rail posture check records each rail it is asked about (base direction, min, max) and answers
    problem_for(direction)."""
    from unittest.mock import Mock
    from sinthlab_bringup.actions import admittance_move as am
    monkeypatch.setattr(am.optas, "RobotModel", lambda **kw: Mock(), raising=False)
    monkeypatch.setattr(am, "HandForce", Mock())
    monkeypatch.setattr(am.StartGrid, "__init__", lambda self, *a, **kw: None)
    checked = []

    def directed_rail_problem(self, start, direction, lo, hi, steps=15):
        checked.append(("xyz"[int(np.argmax(direction))], lo, hi))
        return problem_for("xyz"[int(np.argmax(direction))])

    monkeypatch.setattr(am.StartGrid, "directed_rail_problem", directed_rail_problem)
    node = _RosNode(task_params)
    return am.AdmittanceMoveAction(node, param_prefix="free_move"), node, checked


def test_the_switchable_rails_construct_from_their_yaml_with_both_rails_checked(monkeypatch):
    """The shipped move_rails YAML: both rails' posture checks run, once each, and the constructor finishes (it used
    to repeat the fixed-rail check with the axis "switch" and raise ValueError: substring not found)."""
    adm, node, checked = _construct(monkeypatch, params())
    assert checked == [("y", -0.15, 0.15), ("z", -0.07, 0.07)]
    assert adm.rail_axis() == "y" and adm.rail_ends() == (-0.15, 0.15)
    assert any("Both rails" in m for _, m in node.log.lines)
    node.params["rails.axis"] = "vertical"
    adm.reload()
    assert adm.rail_axis() == "z" and adm.rail_ends() == (-0.07, 0.07)


@pytest.mark.parametrize("unsafe,name", [("y", "horizontal"), ("z", "vertical")])
def test_the_switchable_rails_still_refuse_an_unsafe_rail(monkeypatch, unsafe, name):
    with pytest.raises(ValueError, match=f"The {name} rail is not safe"):
        _construct(monkeypatch, params(), lambda axis: "out of reach" if axis == unsafe else None)


@pytest.mark.parametrize("task,axis,ends", [("pretrain_move_horizontal.yaml", "y", (-0.15, 0.15)),
                                            ("pretrain_move_vertical.yaml", "z", None)])
def test_a_fixed_rail_is_still_checked_once_on_its_own_axis(monkeypatch, task, axis, ends):
    p = flat(next(iter(yaml.safe_load((CFG.parent / task).read_text()).values()))["ros__parameters"])
    adm, _, checked = _construct(monkeypatch, p)
    expected = ends or (p["free_move.rail_min_m"], p["free_move.rail_max_m"])
    assert checked == [(axis, *expected)]
    assert adm.rail_axis() == axis and adm.rail_ends() == expected
    with pytest.raises(ValueError, match=f"The {axis} rail is not safe"):
        _construct(monkeypatch, p, lambda a: "out of reach")

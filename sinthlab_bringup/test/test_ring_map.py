"""The ring map (helpers/ring_map.py): where each direction is on the ring, one map for every task, and the pixels
of any arc. Turning the ring (a new A7 at the start, or a remount) moves every task's cue together.

    python3 -m pytest sinthlab_bringup/test/test_ring_map.py
"""
import random

import pytest

import testkit as kit
from sinthlab_bringup.actions import chain_reach as cra
from sinthlab_bringup.actions import free_reach as fra
from sinthlab_bringup.actions.centre_out import CentreOutMonitor
from sinthlab_bringup.actions.ring_state_cue import RingStateCue
from sinthlab_bringup.helpers import ring_map
from sinthlab_bringup.helpers import free_reach as pt
from sinthlab_bringup.helpers.ring_map import Geometry
from test_chain_reach import FakeArm as ChainArm
from test_free_reach import FakeArm as FreeArm

# The four arcs of 15 the ring was cued with before the map: up 0-14, right 15-29, down 30-44, left 45-59.
QUARTERS = {"up": list(range(0, 15)), "right": list(range(15, 30)), "down": list(range(30, 45)),
            "left": list(range(45, 60))}
DEFAULT = {"ring_cue.led0_deg": 135.0, "ring_cue.clockwise": True, "ring_cue.arc_deg": 90.0}
# The map in the tasks: pixel 0 at 150 deg at A7 2 (Zach's photo, up lit from 10 to 1 o'clock), turned +116.5 deg with A7
# to 118.5 at the start (2026-12-15), counter-clockwise as he sees it.
TASKS = {**DEFAULT, "ring_cue.led0_deg": 266.5}


def _tasks():
    return sorted(p.stem for p in kit.CONFIG.glob("*.yaml")
                  if any(n.startswith(("ring_cue.", "quiet_gate.")) for n in kit.task_params(p.stem)))


def _lit(path):
    """The pixels a /arcs request lights, and in what colour, drawn as the board draws them (draw_arcs)."""
    assert path.startswith("/arcs?arcs="), path
    out = {}
    for part in path.split("=", 1)[1].split("."):
        v = [int(x) for x in part.split(",")]
        first, count, colour = v[0], v[1], tuple(v[2:6])
        lit = v[6] if len(v) > 6 else count
        for i in range(lit):
            out[(first + (2 * i + 1) * count // (2 * lit)) % 60] = colour
    return out


def _ring(task, **over):
    p = kit.task_params(task, **over)
    return RingStateCue(kit.FakeNode({k: v for k, v in p.items() if k.startswith(("ring_cue.", "visual_cue."))}))


# ---------------------------------------------------------------- one map, in every task with a ring
def test_every_task_with_a_ring_has_the_one_map_and_no_quarter_setting():
    tasks = _tasks()
    assert len(tasks) == 11
    for task in tasks:
        params = kit.task_params(task)
        assert {n: params.get(n) for n in ring_map.NAMES} == TASKS, task
        assert not [n for n in params if "quarter" in n], task
        assert ring_map.arc_problem(params["ring_cue.lit"]) is None, task


def test_the_default_map_is_the_ring_as_it_was_cued_before():
    geo = Geometry()
    for direction, pixels in QUARTERS.items():
        assert geo.lit([direction]) == pixels, direction
    assert geo.pixels("all") == (0, 60)


# ---------------------------------------------------------------- the geometry
@pytest.mark.parametrize("seed", range(5))
def test_the_four_directions_share_the_ring_out_wherever_it_is_turned(seed):
    rng = random.Random(seed)
    for _ in range(200):
        geo = Geometry(rng.uniform(-360, 360), rng.random() < 0.5, 90.0)
        arcs = [geo.lit([d]) for d in ring_map.DIRECTIONS]
        assert sorted(len(a) for a in arcs) == [15] * 4
        assert sorted(p for a in arcs for p in a) == list(range(60))      # every pixel once: no gap, no overlap


def test_a_turned_ring_moves_each_direction_by_the_turn():
    # Pixel 0's edge 142.5 deg further on: every arc starts 142.5 / 6 = 23.75 pixels further back, so up, which
    # was pixels 0-14, now crosses the old quarters' joins (the reason arcs are free, not quarters).
    geo = Geometry(135.0 + 142.5, True, 90.0)
    assert geo.pixels("up") == (24, 15)
    assert geo.pixels("down") == (54, 15) and geo.lit(["down"]) == list(range(0, 9)) + list(range(54, 60))
    assert Geometry(135.0 + 360.0).lit(["up"]) == QUARTERS["up"]


def test_counter_clockwise_pixels_mirror_the_ring():
    geo = Geometry(45.0, False, 90.0)              # pixel 0 at 45 deg, numbers running counter-clockwise
    assert geo.lit(["up"]) == QUARTERS["up"]       # 45 -> 135 deg: up's arc
    assert geo.lit(["left"]) == QUARTERS["right"]  # 135 -> 225 deg
    assert geo.lit(["right"]) == QUARTERS["left"]


def test_any_arc_by_angle_or_by_centre_and_width():
    geo = Geometry()
    assert geo.pixels(90.0) == geo.pixels("up")                 # an angle: arc_deg wide
    assert geo.pixels((90.0, 30.0)) == (5, 5)                   # 30 deg = 5 pixels, centred on up
    assert geo.pixels((45.0, 60.0)) == (10, 10)                 # between up and right, across the old join
    assert len(geo.lit([(0.0, 6.0)])) == 1                      # one pixel
    assert Geometry(arc_deg=60.0).lit(["up"]) == list(range(2, 12))   # narrower directions leave gaps between them
    assert geo.pixels((0.0, 360.0)) == (0, 60)
    with pytest.raises(ValueError, match="unknown ring arc"):
        geo.pixels("north")
    with pytest.raises(ValueError, match="covers no pixel"):
        geo.pixels((3.0, 1.0))                                  # between two pixel centres


def test_a_bad_map_is_refused():
    assert ring_map.problem(DEFAULT) is None
    assert ring_map.geometry(DEFAULT.get) == Geometry()
    assert ring_map.geometry({**DEFAULT, "ring_cue.clockwise": "false"}.get).clockwise is False
    assert "missing" in ring_map.problem({k: v for k, v in DEFAULT.items() if k != "ring_cue.arc_deg"})
    assert "half the ring" in ring_map.problem({**DEFAULT, "ring_cue.arc_deg": 181.0})
    assert "half the ring" in ring_map.problem({**DEFAULT, "ring_cue.arc_deg": 5.0})
    assert "-360 to 360" in ring_map.problem({**DEFAULT, "ring_cue.led0_deg": float("nan")})
    assert "angles" in ring_map.problem({**DEFAULT, "ring_cue.led0_deg": "west"})
    assert "true or false" in ring_map.problem({**DEFAULT, "ring_cue.clockwise": 1})
    with pytest.raises(ValueError, match="half the ring"):
        ring_map.geometry({**DEFAULT, "ring_cue.arc_deg": 270.0}.get)
    assert ring_map.arc_problem(["all", "left", "UP"]) is None
    assert "unknown ring arc" in ring_map.arc_problem([0, 2])           # the old quarter numbers


def test_the_board_request():
    geo = Geometry()
    assert ring_map.arcs_path(geo, []) == "/off"
    assert ring_map.arcs_path(geo, [("up", (0, 0, 0, 0))]) == "/off"    # a dark colour lights nothing
    assert ring_map.arcs_path(geo, [("up", (0, 255, 0, 0)), ((90.0, 30.0), (255, 0, 255, 0))]) == \
        "/arcs?arcs=0,15,0,255,0,0.5,5,255,0,255,0"


def test_the_serial_link_sends_an_arc_request_as_arc():
    from sinthlab_bringup.actions.visual_cue_serial import command_for, reply_owner
    assert command_for("/arcs?arcs=52,15,0,255,0,0.20,5,255,0,255,0") == "ARC 52,15,0,255,0,0 20,5,255,0,255,0"
    assert command_for("/arcs?arcs=") == "OFF"
    assert reply_owner("ACK ARC") == "ARC" and reply_owner("ERR ARC arc '0,99': length must be 1-60") == "ARC"


# ---------------------------------------------------------------- the tasks' cues follow the map
TURN = {"ring_cue.led0_deg": 135.0 + 142.5}       # a turned ring: every direction's arc crosses an old join


@pytest.mark.parametrize("task,ends,axis", [("move_horizontal", ("left", "right"), "y"),
                                            ("move_vertical", ("down", "up"), "z")])
def test_a_turned_ring_moves_the_rails_cue(task, ends, axis):
    geo = Geometry(**{"led0_deg": TURN["ring_cue.led0_deg"]})
    ring = _ring(task, **TURN)
    for seed in range(6):
        random.seed(seed)
        params = {**kit.task_params(task, **TURN), "centre_out.target": "cued"}
        mon = CentreOutMonitor(kit.FakeNode(params), kit.FakeArm(axis, (-0.07, 0.07)))
        goal = mon.pick_target()
        state, arcs = mon.ring_cue()
        assert goal in ends and sorted(_lit(ring.path_for(state, arcs))) == geo.lit([goal])


def test_a_turned_ring_moves_the_free_reach_cue():
    geo, ring = Geometry(TURN["ring_cue.led0_deg"]), _ring("move_free", **TURN)
    node, arm = kit.FakeNode(kit.task_params("move_free", **TURN)), FreeArm()
    mon = fra.FreeReachMonitor(node, arm, lambda *a: None, rng=random.Random(1))
    for direction in ring_map.DIRECTIONS:
        mon.plan = pt.TrialPlan("cued", direction)
        assert sorted(_lit(ring.path_for("go", mon.arcs()))) == geo.lit([direction])


def test_a_turned_ring_moves_both_chained_cues():
    geo, ring = Geometry(TURN["ring_cue.led0_deg"]), _ring("chained_reach", **TURN)
    mon = cra.ChainReachMonitor(kit.FakeNode(kit.task_params("chained_reach", **TURN)), ChainArm(),
                                rng=random.Random(2))
    for _ in range(4):
        plan = mon.pick()
        assert sorted(_lit(ring.path_for("go", mon.first_arcs()))) == geo.lit([plan.first])
        assert sorted(_lit(ring.path_for("go", mon.second_arcs()))) == geo.lit([plan.second])


def test_the_whole_ring_and_ring_cue_lit():
    ring = _ring("move_horizontal", **TURN)
    assert _lit(ring.path_for("reward", ["all"])) == {p: (0, 0, 0, 255) for p in range(60)}
    geo = Geometry(TURN["ring_cue.led0_deg"])
    assert sorted(_lit(ring.path_for("go"))) == geo.lit(["left", "right"])    # ring_cue.lit, the task's default
    with pytest.raises(ValueError, match="unknown ring arc"):
        _ring("move_horizontal", **{"ring_cue.lit": [1, 3]})


def test_ring_cue_lit_is_checked_as_a_live_edit():
    from sinthlab_bringup.helpers import live_params
    assert live_params.is_live("move_horizontal", "ring_cue.lit")
    assert live_params.check_value("ring_cue.lit", ["left", "right"]) is None
    assert live_params.check_value("ring_cue.lit", ["all"]) is None
    assert "unknown ring arc" in live_params.check_value("ring_cue.lit", [1, 3])
    assert not live_params.is_live("move_horizontal", "ring_cue.led0_deg")          # the map is per-run
    assert "6.0, 180.0" in live_params.check_value("ring_cue.arc_deg", 200.0)


def test_after_the_a7_turn_each_direction_is_on_its_side():
    """A7 118.5 at the start: pixel 0 (by the wires, which now hang at 6 o'clock) is at the bottom, and each direction's
    arc crosses a join between the ring's strips of 15."""
    geo = ring_map.geometry(kit.task_params("move_horizontal").get)
    assert geo.led0_deg == 266.5 and geo.pixels("down") == (52, 15)          # 52-59 and 0-6: around pixel 0
    assert geo.pixels("up") == (22, 15) and geo.pixels("right") == (37, 15) and geo.pixels("left") == (7, 15)
    for task in _tasks():
        start = kit.task_params(task)["move_to_start.target_joint_position"]
        assert start[6] == 118.5, task


def test_the_faint_warm_cue_stays_amber_and_its_fade_steps_differ():
    """Foraging's warm-zone cue fades over warm.fade_trials. On the rig (2026-12-14, visual_cue.brightness 0.02)
    dimming the colour itself turned amber red at the third step and dark at the fifth: (255, 96, 0) x 0.02 is
    (5.1, 1.9, 0), and the board keeps whole steps. It now fades by how many pixels light, each the full amber."""
    from sinthlab_bringup.helpers import forage as fg
    ring = _ring("forage")
    brightness = kit.task_params("forage")["visual_cue.brightness"]
    s = fg.ForageSettings(**{**fg.ForageSettings().__dict__, "warm_mode": "schedule", "warm_shrink_trials": 5,
                             "warm_fade_trials": 5})
    counts = []
    for trial in range(1, 11):
        _, scale = fg.warm_state(s, trial)
        lit = _lit(ring.path_for("warm", ["all"], scale=scale))
        shown = {tuple(int(v * brightness) for v in c) for c in lit.values()}     # what the board shows
        assert shown == {(5, 1, 0, 0)}, (trial, shown)                            # amber on every lit pixel
        counts.append(len(lit))
    assert counts == [60] * 5 + [50, 40, 30, 20, 10]           # five fade steps, each clearly fewer pixels
    assert ring.path_for("warm", ["all"], scale=0.0) == "/off"
    assert ring.path_for("warm", ["all"], scale=0.001) == "/arcs?arcs=0,60,255,96,0,0,1"   # never 0 while above 0

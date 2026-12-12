"""One direction-to-quarter map (helpers/ring_map.py) for every task that lights a direction: the rails' ends,
Cued Reaches, Free and Chained Reaches. Remapping the ring moves every task's cue together.

    python3 -m pytest sinthlab_bringup/test/test_ring_map.py
"""
import random

import pytest

import testkit as kit
from sinthlab_bringup.actions import chain_reach as cra
from sinthlab_bringup.actions import free_reach as fra
from sinthlab_bringup.actions.centre_out import CentreOutMonitor
from sinthlab_bringup.helpers import ring_map
from sinthlab_bringup.helpers import free_reach as pt
from test_chain_reach import FakeArm as ChainArm
from test_free_reach import FakeArm as FreeArm

DEFAULT = {"up": 0, "right": 1, "down": 2, "left": 3}
# The ring mounted upside down: up and down swap, and so do left and right.
TURNED = {"up": 2, "right": 3, "down": 0, "left": 1}
# The blocks whose tasks light a direction (centre_out, free_reach, chain); the others light no direction.
CUES_A_DIRECTION = ("centre_out", "free_reach", "chain")


def _tasks():
    return sorted(p.stem for p in kit.CONFIG.glob("*.yaml")
                  if any(n.startswith(("ring_cue.", "quiet_gate.")) for n in kit.task_params(p.stem)))


def _map(params):
    return {d: params[ring_map.PREFIX + d] for d in ring_map.DIRECTIONS if ring_map.PREFIX + d in params}


def _turned(task):
    return kit.task_params(task, **{ring_map.PREFIX + d: q for d, q in TURNED.items()})


def test_every_task_that_cues_a_direction_has_the_one_map():
    tasks = _tasks()
    assert len(tasks) == 11
    cueing = []
    for task in tasks:
        params = kit.task_params(task)
        blocks = {n.split(".", 1)[0] for n in params}
        assert not [n for n in params if ".quarter_" in n and not n.startswith(ring_map.PREFIX)], task
        if blocks & set(CUES_A_DIRECTION):
            cueing.append(task)
            assert _map(params) == DEFAULT, task
        else:
            assert _map(params) == {}, f"{task} lights no direction, so has no direction map"
    assert cueing == ["chained_reach", "colour_rule", "move_free", "move_horizontal", "move_rails", "move_vertical"]


def test_a_map_needs_one_quarter_per_direction():
    assert ring_map.problem(DEFAULT) is None
    assert ring_map.quarter_map(lambda n: DEFAULT[n.rsplit(".", 1)[1]]) == DEFAULT
    assert "missing" in ring_map.problem({"up": 0, "right": 1, "down": 2})
    assert "own quarter" in ring_map.problem({**DEFAULT, "left": 1})
    assert "0-3" in ring_map.problem({**DEFAULT, "left": 4})
    assert "whole number" in ring_map.problem({**DEFAULT, "left": "west"})
    with pytest.raises(ValueError, match="own quarter"):
        ring_map.quarter_map(lambda n: 0)


@pytest.mark.parametrize("task,ends,axis", [("move_horizontal", ("left", "right"), "y"),
                                            ("move_vertical", ("down", "up"), "z")])
def test_a_remapped_ring_moves_the_rails_cue(task, ends, axis):
    for seed in range(6):
        random.seed(seed)
        params = {**_turned(task), "centre_out.target": "cued"}
        mon = CentreOutMonitor(kit.FakeNode(params), kit.FakeArm(axis, (-0.07, 0.07)))
        goal = mon.pick_target()
        assert goal in ends and mon.quarters() == [TURNED[goal]]


def test_a_remapped_ring_moves_the_free_reach_cue():
    node, arm = kit.FakeNode(_turned("move_free")), FreeArm()
    mon = fra.FreeReachMonitor(node, arm, lambda *a: None, rng=random.Random(1))
    for direction in DEFAULT:
        mon.plan = pt.TrialPlan("cued", direction)
        assert mon.quarters() == [TURNED[direction]]


def test_a_remapped_ring_moves_both_chained_cues():
    node = kit.FakeNode(_turned("chained_reach"))
    mon = cra.ChainReachMonitor(node, ChainArm(), rng=random.Random(2))
    for _ in range(4):
        plan = mon.pick()
        assert mon.first_quarters() == [TURNED[plan.first]]
        assert mon.second_quarters() == [TURNED[plan.second]]

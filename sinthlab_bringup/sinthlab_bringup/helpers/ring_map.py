"""Which ring quarter lights for each direction: one map for every task that cues a direction.

The ring turns with A7, so which of its four quarters faces up, right, down or left depends on how it is
mounted (docs/tasks/cued-reaches.md, "The rails and the ring"). Every task that lights a direction reads it
from the same settings, `ring_cue.quarter_of.<direction>`: the rails' ends (actions/centre_out.py), Cued
Reaches, Free (actions/free_reach.py) and Chained Reaches (actions/chain_reach.py). The directions are named
as the tasks name them: up = +Z, right = +Y, down = -Z, left = -Y.

The map is per-run and shared: config_source/shared.yaml holds it once, and CI checks that every task with
it has the same one (test/test_ring_map.py). If the ring is remounted, change it there and run build.py.
The dashboard checks a map edited for one run (settings_check.py) before the node would refuse it.
Pure Python, no ROS.
"""
from __future__ import annotations

from typing import Callable, Dict, Mapping, Optional

DIRECTIONS = ("up", "right", "down", "left")
PREFIX = "ring_cue.quarter_of."
NAMES = tuple(PREFIX + d for d in DIRECTIONS)
QUARTERS = 4


def problem(values: Mapping[str, object]) -> Optional[str]:
    """What is wrong with a map (direction -> quarter), or None: each direction must have its own quarter, 0-3."""
    missing = [d for d in DIRECTIONS if d not in values]
    if missing:
        return f"{PREFIX}{missing[0]} is missing: every direction needs its ring quarter (0-3)"
    try:
        quarters = [int(values[d]) for d in DIRECTIONS]
    except (TypeError, ValueError):
        return f"{PREFIX}*: each quarter is a whole number 0-3, got {[values[d] for d in DIRECTIONS]}"
    if any(not 0 <= q < QUARTERS for q in quarters):
        return f"{PREFIX}*: each quarter is 0-3, got {quarters}"
    if len(set(quarters)) != QUARTERS:
        return f"{PREFIX}*: each direction needs its own quarter, got {dict(zip(DIRECTIONS, quarters))}"
    return None


def settings_problem(values: Mapping[str, object]) -> Optional[str]:
    """A task's settings (dotted names -> values): what is wrong with its map, or None. A task without the map
    (it lights no direction) has nothing to check. The dashboard runs this on an edit and at Start
    (settings_check.py), so a bad map is refused before the node would refuse to start."""
    if not any(name.startswith(PREFIX) for name in values):
        return None
    return problem({d: values[PREFIX + d] for d in DIRECTIONS if PREFIX + d in values})


def quarter_map(get: Callable[[str], object]) -> Dict[str, int]:
    """The map from the task's settings (get(name) -> value): direction -> ring quarter. Raises ValueError if
    it is not one quarter per direction."""
    values = {d: get(PREFIX + d) for d in DIRECTIONS}
    bad = problem(values)
    if bad:
        raise ValueError(bad)
    return {d: int(values[d]) for d in DIRECTIONS}

"""Where each direction is on the cue ring, and which pixels light for an arc: one map for every task.

The ring's 60 pixels are numbered in data order from its DIN (end_effector_metro_code/README.md, "Ring addressing
on the arm"). It turns with A7, so which pixels face up, right, down or left depends on how it is mounted and on
A7 at the start pose. Three settings, shared by every task with a ring (config_source/shared.yaml, per-run),
describe it as seen from the monkey's chair, with angles counter-clockwise from his right (0 = right, 90 = up,
180 = left, 270 = down):

    ring_cue.led0_deg    the angle of pixel 0's leading edge, where the pixels start counting
    ring_cue.clockwise   true when the pixel numbers run clockwise as he sees the ring
    ring_cue.arc_deg     how wide a direction's arc is (90 = a quarter of the ring)

A direction's arc is centred on that direction, so a remounted ring or a new A7 at the start changes led0_deg
and nothing else: every task's cue moves with it. With led0_deg 135 and clockwise, the four directions are the
ring's four arcs of 15 (up = pixels 0-14, right 15-29, down 30-44, left 45-59), the quarters used before this map.

An arc can be named by a direction (up, right, down, left; the tasks name them so: up = +Z, right = +Y, down = -Z,
left = -Y), by `all` (the whole ring), by an angle (an arc_deg-wide arc centred there), or by (centre, width) in
degrees. Geometry.pixels() gives its first pixel and its length, and arcs_path() the board's /arcs request
(ARC over the serial link), which can light any arc, including one across pixel 59 -> 0.

The dashboard checks a geometry edited for one run (settings_check.py) before the node would refuse it.
Pure Python, no ROS.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable, Iterable, List, Mapping, Optional, Sequence, Tuple, Union

PIXELS = 60
DEG_PER_PIXEL = 360.0 / PIXELS
DIRECTIONS = {"right": 0.0, "up": 90.0, "left": 180.0, "down": 270.0}   # angle as he sees it, CCW from his right
ALL = "all"
PREFIX = "ring_cue."
LED0, CLOCKWISE, ARC = PREFIX + "led0_deg", PREFIX + "clockwise", PREFIX + "arc_deg"
NAMES = (LED0, CLOCKWISE, ARC)
ARC_RANGE = (DEG_PER_PIXEL, 180.0)      # one pixel up to half the ring (wider, two opposite directions would meet)

Arc = Union[str, float, int, Tuple[float, float]]
Colour = Tuple[int, int, int, int]


def _bool(value) -> Optional[bool]:
    if isinstance(value, bool):
        return value
    if isinstance(value, str) and value.strip().lower() in ("true", "false"):
        return value.strip().lower() == "true"
    return None


@dataclass(frozen=True)
class Geometry:
    """The ring as the monkey sees it at the start pose. The defaults are the ring before the A7 turn."""
    led0_deg: float = 135.0
    clockwise: bool = True
    arc_deg: float = 90.0

    def _pixel_pos(self, angle: float) -> float:
        """Where `angle` falls, in pixel widths from pixel 0's leading edge along the data order (0 to 60)."""
        d = (self.led0_deg - angle) if self.clockwise else (angle - self.led0_deg)
        return round((d / DEG_PER_PIXEL) % PIXELS, 9)

    def pixels(self, arc: Arc) -> Tuple[int, int]:
        """(first pixel, how many) of an arc: the pixels whose centres lie within it, counting up from the first
        and wrapping past pixel 59. Two arcs that meet share no pixel and leave none out between them."""
        if isinstance(arc, str):
            name = arc.strip().lower()
            if name == ALL:
                return 0, PIXELS
            if name not in DIRECTIONS:
                raise ValueError(f"unknown ring arc {arc!r}: a direction ({', '.join(DIRECTIONS)}), {ALL}, "
                                 "an angle or (centre, width)")
            centre, width = DIRECTIONS[name], self.arc_deg
        elif isinstance(arc, (tuple, list)):
            centre, width = float(arc[0]), float(arc[1])
        else:
            centre, width = float(arc), self.arc_deg
        if width >= 360.0:
            return 0, PIXELS
        mid, half = self._pixel_pos(centre), width / DEG_PER_PIXEL / 2.0
        # pixel i's centre is at i + 0.5: the first centre at or after mid - half, up to (not at) mid + half
        first = math.ceil(round(mid - half - 0.5, 9))
        last = math.ceil(round(mid + half - 0.5, 9)) - 1
        count = last - first + 1
        if count <= 0:
            raise ValueError(f"ring arc {arc!r} covers no pixel: make it at least {DEG_PER_PIXEL:g} deg wide")
        return first % PIXELS, min(count, PIXELS)

    def lit(self, arcs: Iterable[Arc]) -> List[int]:
        """Every pixel the arcs light, sorted (for tests and the docs)."""
        out = set()
        for arc in arcs:
            first, count = self.pixels(arc)
            out.update((first + k) % PIXELS for k in range(count))
        return sorted(out)


def problem(values: Mapping[str, object]) -> Optional[str]:
    """What is wrong with a geometry (dotted names -> values), or None."""
    missing = [n for n in NAMES if n not in values]
    if missing:
        return f"{missing[0]} is missing: the ring map needs {', '.join(NAMES)}"
    try:
        led0, arc = float(values[LED0]), float(values[ARC])
    except (TypeError, ValueError):
        return f"{LED0} and {ARC} are angles in degrees, got {values[LED0]!r} and {values[ARC]!r}"
    if not (math.isfinite(led0) and -360.0 <= led0 <= 360.0):
        return f"{LED0} is an angle from -360 to 360 deg, got {led0:g}"
    if not ARC_RANGE[0] <= arc <= ARC_RANGE[1]:
        return f"{ARC} is {ARC_RANGE[0]:g} to {ARC_RANGE[1]:g} deg (one pixel to half the ring), got {arc:g}"
    if _bool(values[CLOCKWISE]) is None:
        return f"{CLOCKWISE} is true or false, got {values[CLOCKWISE]!r}"
    return None


def settings_problem(values: Mapping[str, object]) -> Optional[str]:
    """A task's settings: what is wrong with its ring map, or None. A task without the map (no ring) has nothing
    to check. The dashboard runs this on an edit and at Start (settings_check.py)."""
    if not any(n in values for n in NAMES):
        return None
    return problem(values)


def geometry(get: Callable[[str], object]) -> Geometry:
    """The map from the task's settings (get(name) -> value). Raises ValueError on a bad one."""
    values = {n: get(n) for n in NAMES}
    bad = problem(values)
    if bad:
        raise ValueError(bad)
    return Geometry(float(values[LED0]), bool(_bool(values[CLOCKWISE])), float(values[ARC]))


def arc_problem(arcs: Sequence[object]) -> Optional[str]:
    """What is wrong with a list of arc names (ring_cue.lit), or None."""
    names = [str(a).strip().lower() for a in arcs]
    bad = [a for a in names if a != ALL and a not in DIRECTIONS]
    if bad:
        return f"unknown ring arc {bad[0]!r}: {ALL} or a direction ({', '.join(DIRECTIONS)})"
    return None


def lit_count(count: int, fraction: float) -> int:
    """How many of an arc's `count` pixels light for a fainter cue (0-1): at least one while above 0. The board
    spreads them evenly, each in the full colour, so a faint cue keeps its hue at any brightness."""
    if fraction >= 1.0:
        return count
    if fraction <= 0.0:
        return 0
    return max(1, min(count, int(round(count * fraction))))


def arcs_path(geo: Geometry, coloured: Iterable[Tuple], fraction: float = 1.0) -> str:
    """The board's /arcs request for (arc, colour) pairs, in order (a later arc paints over an earlier one), or
    /off when nothing is lit. `fraction` (0-1) lights only that share of each arc's pixels, spread evenly
    (lit_count): how a cue fades. Over the serial link it goes out as ARC (visual_cue_serial.command_for)."""
    parts = []
    for arc, colour in coloured:
        if not any(colour):
            continue
        first, count = geo.pixels(arc)
        lit = lit_count(count, fraction)
        if lit <= 0:
            continue
        values = (first, count, *colour) + ((lit,) if lit < count else ())
        parts.append(",".join(str(int(v)) for v in values))
    return "/arcs?arcs=" + ".".join(parts) if parts else "/off"

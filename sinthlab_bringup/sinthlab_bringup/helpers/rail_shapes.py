"""Shapes the free-move admittance can hold the arm to, beyond one straight rail -- no ROS, unit-tested.

actions/admittance_move.py moves the cabinet spring's equilibrium from the hand's force, then clamps it to
the shape set by free_move.rail_axis:

    none        free in every direction (Free Move)
    x | y | z   one straight rail along that base axis through the start (Move Horizontal: y)
    frontal     free in the FRONTAL plane through the start -- base Y (right) and Z (up), the plane facing
                the monkey; no movement toward or away from him. The colour rule's "No rail" option.
    rays        an ASTERISK of straight rails from the start, in the frontal plane, free_move.ray_length_m
                long: free_move.ray_layout of them (2-8), EVENLY SPACED, so no two choices are closer than
                any others (layout_degs below); free_move.ray_rotated turns them by half a step, 180/n deg
                (per run); within free_move.ray_junction_m of the start the hand moves freely in the plane,
                so he can change his mind there without coming back exactly to the junction. The N-choice task.

Offsets here are from the start (the anchor), in the base frame, in metres.
"""
from __future__ import annotations

from typing import Callable, Optional, Sequence, Tuple

import numpy as np

SHAPES = ("none", "x", "y", "z", "frontal", "rays", "switch", "maze", "chain")   # switch: helpers/switch_rails.py; maze: helpers/maze_gen.py; chain: helpers/chain_reach.py
# Shapes whose recording also has the path the equilibrium is on and how far along it (maze_path, maze_s): the
# admittance writes them (record_extra_header), validate_recording expects them.
TRACKED_SHAPES = ("maze", "chain")
FRONTAL_NORMAL = np.array([1.0, 0.0, 0.0])     # base X: toward the monkey

# How many choices: the N-Choice card's tabs (free_move.ray_layout, per run), to work up from 2 over sessions.
LAYOUT_COUNTS = (2, 3, 4, 5, 6, 7, 8)


def is_rotated(value) -> bool:
    """free_move.ray_rotated as a bool, from the node (a bool) or the dashboard (a bool or its text)."""
    return value is True or str(value).strip().lower() in ("true", "1", "yes", "on")


def layout_degs(n, rotated=False) -> list:
    """The directions [deg] of n EVENLY SPACED rails, 360/n apart, so no two choices are closer than any
    others. Always mirror-symmetric left to right: an even number starts at right (2 = left/right, 4 = the
    cross, 8 = every compass direction), an odd number starts straight down (3 = down, up-right, up-left).

    rotated (free_move.ray_rotated): every rail turned by half a step, 180/n deg, which keeps the left-right
    mirror symmetry: 2 = up/down, 3 = up, down-left, down-right (an upside-down Y), 4 = the diagonals (an X)."""
    try:
        n = int(str(n).strip())
    except ValueError:
        n = 0
    if n not in LAYOUT_COUNTS:
        raise ValueError(f"free_move.ray_layout must be one of {list(LAYOUT_COUNTS)} (how many choices), got {n!r}")
    first = (0.0 if n % 2 == 0 else 270.0) + (180.0 / n if is_rotated(rotated) else 0.0)
    return [round((first + k * 360.0 / n) % 360.0, 6) for k in range(n)]


def _rotated(get: Callable[[str], object], prefix: str = "free_move.") -> bool:
    """free_move.ray_rotated through get(full name); False when it is not set (KeyError or the node's ValueError)."""
    try:
        return is_rotated(get(prefix + "ray_rotated"))
    except (KeyError, ValueError):
        return False


def frontal_dir(deg: float) -> np.ndarray:
    """Unit vector in the frontal plane: 0 deg = right (+Y), 90 = up (+Z), as the monkey sees it."""
    r = np.radians(float(deg))
    return np.array([0.0, np.cos(r), np.sin(r)])


def ray_dirs(degs: Sequence[float]) -> np.ndarray:
    if len(degs) < 2:
        raise ValueError("an asterisk needs at least 2 rays")
    d = np.array([frontal_dir(a) for a in degs])
    for i in range(len(d)):
        for j in range(i + 1, len(d)):
            if float(d[i] @ d[j]) > np.cos(np.radians(10.0)):
                raise ValueError(f"rays {degs[i]} and {degs[j]} deg are less than 10 deg apart")
    return d


def on_plane(offset: np.ndarray, normal: np.ndarray = FRONTAL_NORMAL) -> np.ndarray:
    """The offset with its component along `normal` removed."""
    offset = np.asarray(offset, dtype=float)
    return offset - normal * float(offset @ normal)


def _nearest_ray(offset: np.ndarray, dirs: np.ndarray, length: float) -> Tuple[np.ndarray, int, float]:
    t = np.clip(dirs @ offset, 0.0, float(length))             # how far along each ray
    pts = dirs * t[:, None]
    i = int(np.argmin(np.linalg.norm(pts - offset, axis=1)))
    return pts[i], i, float(t[i])


def on_rays(offset: np.ndarray, dirs: np.ndarray, length: float, zone: float = 0.0) -> Tuple[np.ndarray, int, float]:
    """The nearest point of the asterisk to `offset` (in the plane): (that point, which ray, how far along it [m]).

    Each ray is the segment from the start to `length` along its direction. Near the start every ray is
    close, so a push in some direction moves the point along the ray closest to that direction; once out
    along a ray, the point stays on it (a sideways push only slides it back toward the start).

    zone (free_move.ray_junction_m): the JUNCTION ZONE, a disc of that radius round the start, joined to the rays.
    Inside it the point is free in the plane, so he can move from one rail toward another without coming back
    exactly to the start; outside it the point goes to whichever is nearer, the disc's edge or a ray, so a push
    against the edge slides round it to the next rail. The ray and distance returned are those of the nearest ray
    to the point (inside the disc, a short way along one: never a choice)."""
    offset = np.asarray(offset, dtype=float)
    p, i, t = _nearest_ray(offset, dirs, length)
    if zone <= 0.0:
        return p, i, t
    r = float(np.linalg.norm(offset))
    if r <= zone:
        return offset, i, t
    if r - zone < float(np.linalg.norm(p - offset)):          # the disc's edge is nearer than any ray
        edge = offset * (zone / r)
        _, i, t = _nearest_ray(edge, dirs, length)
        return edge, i, t
    return p, i, t


def junction_m(get: Callable[[str], object], prefix: str = "free_move.") -> float:
    """free_move.ray_junction_m through get(full name); 0 (no zone) when it is not set."""
    try:
        return max(0.0, float(get(prefix + "ray_junction_m")))
    except (KeyError, ValueError):
        return 0.0


def shape_problem(get: Callable[[str], object], grid, start_deg, prefix: str = "free_move.") -> Optional[str]:
    """None if the shape free_move.rail_axis names keeps the arm's posture safe from this start pose (grid: a
    helpers/start_grid.StartGrid), else what is not safe, why, and what to change. Checked once, over the whole shape,
    so anything the shape lets the arm do is safe without solving it again:

        x | y | z               the rail, from rail_min_m to rail_max_m
        switch                  both rails rails.axis can pick, horizontal and vertical (helpers/switch_rails.py)
        none | frontal | chain  the box (helpers/free_move_box.py)
        rays                    every ray of the asterisk, in the orientation ray_rotated picks (rays_problem)
        maze                    the maze's whole area, as a box (maze.left_m / right_m / depth_m)

    The node runs it at start-up (actions/admittance_move.py); the dashboard at Start and on an edit
    (helpers/floor.setup_problem). get(full name) -> value."""
    axis = str(get(prefix + "rail_axis")).strip().lower()
    if axis in ("x", "y", "z"):
        problem = grid.rail_problem(start_deg, axis, float(get(prefix + "rail_min_m")), float(get(prefix + "rail_max_m")))
        return problem and (f"The {axis} rail is not safe at this start pose: {problem}. Shorten it "
                            f"({prefix}rail_min_m / rail_max_m).")
    if axis == "switch":
        from sinthlab_bringup.helpers import switch_rails
        for which, name in (("y", "horizontal"), ("z", "vertical")):
            lo, hi = switch_rails.rail(which, get)
            problem = grid.rail_problem(start_deg, which, lo, hi)
            if problem:
                return (f"The {name} rail is not safe at this start pose: {problem}. Shorten it "
                        f"({' / '.join(switch_rails.LENGTHS[which])}).")
        return None
    if axis in ("none", "frontal", "chain"):
        from sinthlab_bringup.helpers.free_move_box import box_bounds
        lo, hi = box_bounds(get, prefix + "box.")
        problem = grid.box_problem(start_deg, lo, hi)
        return problem and (f"The box ({prefix}box.preset {get(prefix + 'box.preset')}) is not safe at this start "
                            f"pose: {problem}. Pick a smaller one ({prefix}box.preset, or custom and its x/y/z_min_m / "
                            f"_max_m).")
    if axis == "rays":
        problem = rays_problem(grid, start_deg, layout_degs(get(prefix + "ray_layout"), _rotated(get, prefix)),
                               float(get(prefix + "ray_length_m")))
        zone = junction_m(get, prefix)
        if not problem and zone > 0:           # the junction zone: the square in the plane round its disc
            problem = grid.box_problem(start_deg, [0.0, -zone, -zone], [0.0, zone, zone])
            problem = problem and f"the junction zone ({prefix}ray_junction_m {zone:g} m): {problem}"
        return problem and (f"The N-choice asterisk is not safe at this start pose: {problem}. Use fewer or shorter "
                            f"rails ({prefix}ray_layout, {prefix}ray_length_m), or the other orientation "
                            f"({prefix}ray_rotated).")
    if axis == "maze":
        area_min = [0.0, -float(get("maze.left_m")), -float(get("maze.depth_m"))]
        area_max = [0.0, float(get("maze.right_m")), 0.0]
        problem = grid.box_problem(start_deg, area_min, area_max)
        return problem and (f"The maze's area is not safe at this start pose: {problem}. Make it smaller "
                            f"(maze.left_m / right_m / depth_m).")
    return None


def rays_problem(grid, start_deg, degs: Sequence[float], length: float) -> Optional[str]:
    """Check every ray with the same sampled posture guard as a straight rail."""
    if not np.isfinite(length) or length <= 0:
        return "rail length must be positive and finite"
    for a in degs:
        problem = grid.directed_rail_problem(start_deg, frontal_dir(a), 0.0, length)
        if problem:
            return f"{direction_name(a)}: {problem}"
    return None


def direction_name(deg: float) -> str:
    """right, up-right, up, ... for the 8 compass angles; else the angle, e.g. "30deg" (0 = right, 90 = up)."""
    names = {0: "right", 45: "up-right", 90: "up", 135: "up-left", 180: "left", 225: "down-left",
             270: "down", 315: "down-right"}
    a = int(round(float(deg))) % 360
    return names.get(a, f"{a}deg")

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
                (per run). Round the start is an open area, free_move.ray_junction_m out along each rail, with
                curved sides that lead onto the rails, so he can change his mind there without coming back
                exactly to the start (on_rays). The N-choice task.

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

    zone (free_move.ray_junction_m): the JUNCTION, an open area round the start that reaches this far out along
    every ray. Between each two neighbouring rays its edge is the arc tangent to both at that distance, as at the
    head of a maze's T (helpers/maze_gen.py, THE ROOM; for 4 rays, the same arc with corner_radius_m = zone). Inside
    it the point is free in the plane, so he can move from one rail toward another without coming back exactly to
    the start. The arcs bulge toward the start and end along the rays, so a push against one slides round it and
    onto a rail with no corner, and no push but one exactly between two rays is held there. Past `zone` along a ray
    the point is held to that ray. Two opposite rays have no corner to round: they stay one straight rail.

    The rays must be evenly spaced (layout_degs). The ray and distance returned are those of the nearest ray."""
    offset = np.asarray(offset, dtype=float)
    p, i, t = _nearest_ray(offset, dirs, length)
    if zone <= 0.0 or len(dirs) < 3:
        return p, i, t
    near = dirs @ offset
    if near[i] > zone:                                       # past the arcs: held to the ray
        return p, i, t
    j = int(np.argsort(near)[-2] if np.argmax(near) == i else np.argmax(near))     # the ray on the other side
    centre, radius = _arc(dirs[i], dirs[j], zone)
    out = offset - centre
    d = float(np.linalg.norm(out))
    if d >= radius:                                          # on the start's side of the arc: free
        return offset, i, t
    if d < 1e-9:                                             # the arc's centre itself: every point of it is as near
        return dirs[i] * zone, i, float(zone)
    edge = centre + out * (radius / d)
    _, i, t = _nearest_ray(edge, dirs, length)
    return edge, i, t


def _arc(u: np.ndarray, v: np.ndarray, reach: float) -> Tuple[np.ndarray, float]:
    """(centre, radius) of the circle tangent to the rays along u and v at `reach` from the start."""
    half = 0.5 * np.arccos(np.clip(float(u @ v), -1.0, 1.0))
    mid = (u + v) / np.linalg.norm(u + v)
    return mid * (reach / np.cos(half)), reach * float(np.tan(half))


def junction_outline(dirs: np.ndarray, zone: float, steps: int = 12) -> np.ndarray:
    """The junction's edge (on_rays), closed: from each ray at `zone` round the arc to the next. Empty when there is
    none (zone 0, or two opposite rays)."""
    if zone <= 0.0 or len(dirs) < 3:
        return np.zeros((0, 3))
    pts = []
    for u, v in zip(dirs, np.roll(dirs, -1, axis=0)):
        centre, radius = _arc(u, v, zone)
        for k in range(steps):
            w = (1 - k / steps) * (u * zone - centre) + (k / steps) * (v * zone - centre)
            pts.append(centre + w * (radius / np.linalg.norm(w)))
    return np.array(pts + [pts[0]])


def junction_m(get: Callable[[str], object], prefix: str = "free_move.") -> float:
    """free_move.ray_junction_m through get(full name); 0 (no junction area) when it is not set."""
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
        rays                    every ray of the asterisk, in the orientation ray_rotated picks, and the open
                                junction between them (rays_problem)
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
                               float(get(prefix + "ray_length_m")), junction_m(get, prefix))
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


def rays_problem(grid, start_deg, degs: Sequence[float], length: float, zone: float = 0.0) -> Optional[str]:
    """Check every ray with the same sampled posture guard as a straight rail, and the open junction (zone) along
    the lines half way between the rays, out to its arcs. The rest of it lies between those lines and the rays."""
    if not np.isfinite(length) or length <= 0:
        return "rail length must be positive and finite"
    for a in degs:
        problem = grid.directed_rail_problem(start_deg, frontal_dir(a), 0.0, length)
        if problem:
            return f"{direction_name(a)}: {problem}"
    if zone > 0 and len(degs) > 2:
        dirs = ray_dirs(degs)
        for u, v in zip(dirs, np.roll(dirs, -1, axis=0)):
            centre, radius = _arc(u, v, zone)
            far = float(np.linalg.norm(centre))
            problem = grid.directed_rail_problem(start_deg, centre / far, 0.0, far - radius)
            if problem:
                return f"the open junction (free_move.ray_junction_m {zone:g} m): {problem}"
    return None


def direction_name(deg: float) -> str:
    """right, up-right, up, ... for the 8 compass angles; else the angle, e.g. "30deg" (0 = right, 90 = up)."""
    names = {0: "right", 45: "up-right", 90: "up", 135: "up-left", 180: "left", 225: "down-left",
             270: "down", 315: "down-right"}
    a = int(round(float(deg))) % 360
    return names.get(a, f"{a}deg")

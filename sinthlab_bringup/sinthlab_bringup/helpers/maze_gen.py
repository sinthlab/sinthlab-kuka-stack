"""The generated maze: its layout from a few numbers, and holding the arm to it -- no ROS, unit-tested.

The task (actions/maze_monitor.py on the free-move node, free_move.rail_axis maze; design: robot tasks doc,
section 2.1): a FELT maze in the plane facing the monkey, below the start, so every vertical leg is travelled
DOWN (climbing fights the arm's gravity residual). The arm is held to the maze's rails by the admittance; he
pushes the apple along them from the start to the goal. Cues only for the trial's start and the reward.

THE LAYOUT, from these settings (all but the area are live, from the next trial):

    maze.turns            the route from the start to the goal turns this many times (its complexity)
    maze.forks            this many dead ends (the choices), each at a T junction (below)
    maze.junction_room    true: the head of each T is open to move about in (THE ROOM, below)
    maze.corner_radius_m  every corner, and every branch where it leaves the route, is an arc of this radius;
                          0 = the sharp corners and T junctions of the original maze
    maze.cell_m           the grid the rails run on: every straight leg is a whole number of cells
    maze.branch_cells     a dead end is at most this many cells long
    maze.seed             which maze: 0 = today's (from the date and the monkey, as Foraging's environment:
                          a restart the same day gets the same maze, the next day a new one); any other
                          number always gives the same maze
    maze.left_m, right_m, depth_m   THE AREA (per-run): how far the maze may reach sideways and down from
                          the start. The arm's posture is checked over the whole area at start-up, so any
                          maze drawn inside it is safe.

The route is a staircase on the grid: straight legs alternately sideways and DOWN, a turn between each two,
never up, so it cannot cross itself. A leg between two turns is at least 2 radii long, so both arcs fit;
the first and last legs at least one radius. EVERY FORK IS A T: at a corner where the route comes down and turns
sideways, a dead end goes sideways the other way, 1..branch_cells cells into free grid points. The leg he comes
down ends in a wall and both choices leave it at 90 degrees, each rounded by the corner radius (both arcs start
at the junction, one radius above the grid point), so he meets the end, feels the choice, and pushes left or
right. (A first version let branches peel off a straight leg tangentially: on the rig the forks could not be
felt.) Coordinates are offsets from the start in the plane facing him: a = base +Y (right, as
he sees it; helpers/rail_shapes.frontal_dir), b = base +Z (up); the start is (0, 0).

HOLDING THE ARM TO IT (MazeTrack). The maze is a graph: nodes (start, goal, junctions, dead ends) joined by
edges, each a dense polyline (DS_M) through its straight legs and arcs. The arm is on ONE edge at a time: each
step the equilibrium is projected onto that edge, near where it was (WINDOW_M along it), never onto the whole
maze -- so a push can never jump it onto a neighbouring corridor through a wall. At an edge's end:
    dead end, goal, start      it stops there: a wall
    junction                   it carries on along the branch the hand's force points into most: each
                               branch's direction is the chord from the junction to LOOK_M along it, so a
                               curve is chosen by pushing toward the side it curves to
Along an edge only the force along the rail moves the arm (the admittance takes the tangent part), so leaning
on a wall does nothing; within ZONE_M of a junction or a sharp corner the whole in-plane force counts, so he
can push into the new direction. A push straight into the head of a T (favouring neither branch by
CHOICE_MARGIN) is held there: the wall that says "choose".

THE HEAD OF A ROUNDED T. The stem's two arcs end one radius either side of the grid point, on the row the two
exits run along; a straight BAR joins those two ends through the grid point, as the head of a T has. So coming
back out of a dead end he carries straight on along the bar into the route (or the other way), without going
back up round the curve to the stem. At corner_radius_m 0 the bar has no length: the T is a plain cross point.

THE ROOM (maze.junction_room): the head of each T -- the area the stem's two arcs and the bar enclose -- is
open: inside it the apple goes wherever it is pushed, so neither choice feels constrained, and it leaves by
whichever rail he pushes it across. It is exactly the area between rails already there, so it adds no way
through the maze that the rails do not have. Its size is set by the corner radius (none at 0). While the arm
is in the room the marks stay with the path it came from.

THE ELASTIC AT A T (helpers/admittance_step.Track). A let-go apple that comes back to a fork stops at the middle of the
bar, the grid point under the stem, where both exits are open to him (Zach, rig 2026-12-15), not up at the stem's end.
With the room open, a let-go anywhere in it goes there too. The distance the spring's force counts is still measured
from the maze's start (from_start): down the stem, then (r - up) + (pi/2 - 1) x side, with `up` and `side` the distances
from the grid point along the stem and along the bar. That is r more than the stem's end at the grid point and an arc
more at either end of the bar, so the force runs on smoothly into both exits.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from sinthlab_bringup.helpers.forage import day_seed   # noqa: F401  (today's maze: the same seed rule)
from sinthlab_bringup.helpers.reach_targets import MIN_TRAVEL_M

DS_M = 0.002            # the polylines' spacing [m]
WINDOW_M = 0.02         # each step looks this far along the edge either side of where the arm was [m]
LOOK_M = 0.02           # a branch's direction at a junction: the chord to this far along it (or 2 radii) [m]
ZONE_M = 0.02           # the whole in-plane force counts this close to a junction or a sharp corner [m]
SHARP_DEG = 20.0        # a polyline vertex turning more than this is a sharp corner (corner_radius_m 0)
SNAP_M = 0.003          # a push turns into a junction's branch from this close to the junction [m]
CHOICE_MARGIN = 0.15    # at a junction the push must favour one branch over the next best by this (x its size)
END_STRAIGHT_M = 0.005  # the first and last legs keep this much straight beyond their arc [m]
DIRS = {"L": (-1, 0), "R": (1, 0), "D": (0, -1), "U": (0, 1)}
OPP = {"L": "R", "R": "L", "D": "U", "U": "D"}

PARAMS = ("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.cell_m", "maze.branch_cells", "maze.seed",
          "maze.end_tol_m", "maze.left_m", "maze.right_m", "maze.depth_m", "maze.junction_room")
AREA = ("maze.left_m", "maze.right_m", "maze.depth_m")       # per-run: the posture is checked over it at start-up
LAYOUT = tuple(p for p in PARAMS if p not in AREA and p != "maze.end_tol_m")


# ---------------------------------------------------------------- settings
@dataclass
class MazeSettings:
    turns: int = 3
    forks: int = 0
    corner_radius_m: float = 0.015
    cell_m: float = 0.035
    branch_cells: int = 2
    seed: int = 0
    end_tol_m: float = 0.01
    left_m: float = 0.12
    right_m: float = 0.12
    depth_m: float = 0.105
    junction_room: bool = False

    def record(self) -> dict:
        return {k.split(".", 1)[1]: getattr(self, k.split(".", 1)[1]) for k in PARAMS}


_INTS = ("turns", "forks", "branch_cells", "seed")


def settings_from(get: Callable[[str], object]) -> MazeSettings:
    """MazeSettings from parameter values (get(name) -> value)."""
    s = MazeSettings()
    for name in PARAMS:
        attr = name.split(".", 1)[1]
        v = get(name)
        if attr == "junction_room":
            setattr(s, attr, v if isinstance(v, bool) else str(v).strip().lower() in ("true", "1", "yes", "on"))
        else:
            setattr(s, attr, int(round(float(v))) if attr in _INTS else float(v))
    return s


def settings_problem(s: MazeSettings) -> Optional[str]:
    if s.turns < 0 or s.forks < 0 or s.branch_cells < 1:
        return "maze.turns and maze.forks must not be negative, and maze.branch_cells must be at least 1"
    if s.cell_m < 0.01:
        return "maze.cell_m must be at least 0.01 m"
    if not 0.0 <= s.corner_radius_m < s.cell_m:
        return (f"maze.corner_radius_m ({s.corner_radius_m:g}) must be 0 or more and smaller than maze.cell_m "
                f"({s.cell_m:g}), so a corner's arc stays clear of the next corridor")
    if s.end_tol_m <= 0.0:
        return "maze.end_tol_m must be positive"
    longest = s.branch_cells * s.cell_m - s.corner_radius_m      # the longest dead end, from where it is entered
    if s.forks > 0 and longest - s.end_tol_m < MIN_TRAVEL_M - 1e-9:
        return (f"maze.end_tol_m ({s.end_tol_m * 100:g} cm) is too long for the longest dead end these settings "
                f"allow ({longest * 100:.1f} cm from where it is entered, past its arc with a corner radius): "
                f"reaching a dead end must take at least {MIN_TRAVEL_M * 1000:g} mm more than entering it. Use a "
                f"tolerance of at most {max(0.0, longest - MIN_TRAVEL_M) * 100:.1f} cm, or more maze.branch_cells "
                f"or a larger maze.cell_m")
    if min(s.left_m, s.right_m) < 0.0 or s.depth_m <= 0.0:
        return "maze.left_m and maze.right_m must not be negative, and maze.depth_m must be positive"
    return None


# ---------------------------------------------------------------- the layout on the grid
@dataclass
class Branch:
    root: int                 # index into Maze.route_nodes
    direction: str            # L | R | D
    cells: int

    def record(self) -> dict:
        return {"root": self.root, "direction": self.direction, "cells": self.cells}


@dataclass
class Maze:
    settings: MazeSettings
    seed: int
    route_nodes: List[Tuple[int, int]]          # grid (column, row) points of the route, start to goal, every cell
    corners: List[int]                          # indices into route_nodes where the route turns
    branches: List[Branch]
    # Built by _build():
    edges: List["Edge"] = field(default_factory=list)
    node_xy: List[np.ndarray] = field(default_factory=list)
    node_kind: List[str] = field(default_factory=list)      # start | goal | junction | dead_end
    route_len_m: float = 0.0
    branch_len_m: List[float] = field(default_factory=list)
    branch_run_m: List[float] = field(default_factory=list)  # each dead end from its nearer entry (A with a radius)
    rooms: List[dict] = field(default_factory=list)          # per T (radius > 0): {poly, edges, node}

    def route_pts(self) -> np.ndarray:
        """The route as one polyline, start to goal (the T's bars are on the route's path but not on the route)."""
        bars = {r["edges"][1] for r in self.rooms}
        legs = [e.pts for i, e in enumerate(self.edges) if e.path == 0 and i not in bars]
        return np.concatenate([p if i == 0 else p[1:] for i, p in enumerate(legs)])

    def dead_end_pts(self, k: int) -> np.ndarray:
        """Dead end k as one polyline, from its junction to its end."""
        legs = [e.pts for e in self.edges if e.path == k]
        return np.concatenate([p if i == 0 else p[1:] for i, p in enumerate(legs)])

    def record(self) -> dict:
        """For the trial's sidecar: what was asked for, the seed, and the layout as drawn (grid and metres)."""
        return {"settings": self.settings.record(), "seed": self.seed,
                "route_cells": [list(n) for n in self.route_nodes], "corners": list(self.corners),
                "branches": [b.record() for b in self.branches], "route_len_m": round(self.route_len_m, 4),
                "branch_len_m": [round(v, 4) for v in self.branch_len_m],
                "goal": [round(float(v), 4) for v in self.node_xy[1]]}

    def drawing(self) -> dict:
        """For the dashboard: every edge as a polyline (a, b) [m], the start, the goal and the dead ends."""
        return {"edges": [{"path": e.path, "pts": np.round(e.pts, 4).tolist()} for e in self.edges],
                "nodes": [{"kind": k, "p": np.round(p, 4).tolist()} for k, p in zip(self.node_kind, self.node_xy)],
                "route_len_m": round(self.route_len_m, 4), "turns": self.settings.turns,
                "rooms": [np.round(r["poly"], 4).tolist() for r in self.rooms] if self.settings.junction_room else [],
                "forks": len(self.branches), "seed": self.seed}


def _grid_bounds(s: MazeSettings) -> Tuple[int, int, int]:
    eps = 1e-9
    return (int(math.floor(s.left_m / s.cell_m + eps)), int(math.floor(s.right_m / s.cell_m + eps)),
            int(math.floor(s.depth_m / s.cell_m + eps)))


def _cells(length_m: float, cell: float) -> int:
    return max(1, int(math.ceil(length_m / cell - 1e-9)))


def _route(s: MazeSettings, rng: random.Random) -> Optional[Tuple[List[Tuple[int, int]], List[int]]]:
    """One random staircase route with s.turns turns inside the grid, or None if this draw does not fit."""
    nl, nr, nj = _grid_bounds(s)
    r, n = s.corner_radius_m, s.turns + 1
    first_h = rng.random() < 0.5
    orient = ["H" if (k % 2 == 0) == first_h else "V" for k in range(n)]
    need = []
    for k in range(n):
        m = (r if k > 0 else 0.0) + (r if k < n - 1 else 0.0)
        if n > 1 and (k == 0 or k == n - 1):
            m += END_STRAIGHT_M
        need.append(_cells(m, s.cell_m) if n > 1 else 2)
    if sum(need[k] for k in range(n) if orient[k] == "V") > nj:
        return None
    x, y = 0, 0
    nodes = [(0, 0)]
    corners: List[int] = []
    for k in range(n):
        if orient[k] == "V":
            reserve = sum(need[m] for m in range(k + 1, n) if orient[m] == "V")
            room = nj + y - reserve                    # y is minus the rows used so far
            if room < need[k]:
                return None
            length, d = rng.randint(need[k], min(room, need[k] + 1)), "D"
        else:
            opts = [(d, (x + nl) if d == "L" else (nr - x)) for d in ("L", "R")]
            opts = [(d, room) for d, room in opts if room >= need[k]]
            if not opts:
                return None
            d, room = rng.choice(opts)
            length = rng.randint(need[k], min(room, need[k] + 2))
        dx, dy = DIRS[d]
        if k > 0:
            corners.append(len(nodes) - 1)
        for _ in range(length):
            x, y = x + dx, y + dy
            nodes.append((x, y))
    return nodes, corners


def _dir(a: Tuple[int, int], b: Tuple[int, int]) -> str:
    d = (b[0] - a[0], b[1] - a[1])
    return next(k for k, v in DIRS.items() if v == d)


def _branches(s: MazeSettings, rng: random.Random, nodes: List[Tuple[int, int]],
              corners: List[int]) -> Optional[List[Branch]]:
    """s.forks dead ends off the route, or None if they do not fit this route. Every fork is a T: where the route
    comes DOWN and turns sideways, the dead end goes the other way, so the leg he is on ends in a wall and both
    choices leave it at 90 degrees (rounded by the corner radius, as the route's own corners)."""
    nl, nr, nj = _grid_bounds(s)
    taken = set(nodes)
    out: List[Branch] = []
    cands = [i for i in corners if _dir(nodes[i - 1], nodes[i]) == "D"]
    rng.shuffle(cands)
    lo = _min_branch_cells(s)                                  # the arc, then some straight
    if lo > s.branch_cells and s.forks > 0:
        return None
    for i in cands:
        if len(out) == s.forks:
            break
        d = OPP[_dir(nodes[i], nodes[i + 1])]
        dx, dy = DIRS[d]
        for cells in range(rng.randint(lo, s.branch_cells), lo - 1, -1):
            pts = [(nodes[i][0] + dx * m, nodes[i][1] + dy * m) for m in range(1, cells + 1)]
            if all(-nl <= px <= nr and (px, py) not in taken for px, py in pts):
                out.append(Branch(i, d, cells))
                taken.update(pts)
                break
    return out if len(out) == s.forks else None


def _min_branch_cells(s: MazeSettings) -> int:
    """The fewest cells a dead end has: its arc, then enough straight that its end counts (end_tol_m short of it)
    at least MIN_TRAVEL_M past A, where the T's bar enters it (shortest_branch_m), and never less than
    END_STRAIGHT_M. Longer than the arc alone needs only for settings whose shortest dead end would otherwise count
    as reached on entry, so every other maze is drawn as before."""
    return _cells(s.corner_radius_m + max(END_STRAIGHT_M, s.end_tol_m + MIN_TRAVEL_M), s.cell_m)


def shortest_branch_m(s: MazeSettings) -> Optional[float]:
    """The shortest run these settings can draw from where a dead end is entered to its end [m]; None with no forks
    (or when none fit). With a radius a dead end has two entries: its arc from the junction J, and the T's bar at A,
    the arc's end on the row, where its distance along it is already the arc's length. So the run is the straight
    from A (the fewest cells * cell_m - radius, as _build draws it); at radius 0 A is J. _min_branch_cells keeps it
    at least end_tol_m + MIN_TRAVEL_M, so every maze the settings give, on any day, keeps entering a dead end
    distinct from reaching it."""
    if s.forks <= 0 or _min_branch_cells(s) > s.branch_cells:
        return None
    return s.cell_m * _min_branch_cells(s) - s.corner_radius_m


def tolerance_problem(maze: Maze) -> Optional[str]:
    """None if the goal and every dead end of this maze lie at least MIN_TRAVEL_M beyond maze.end_tol_m of where
    they are entered (the start, a junction), else the reason."""
    tol = maze.settings.end_tol_m
    if maze.route_len_m - tol < MIN_TRAVEL_M - 1e-9:
        return (f"maze.end_tol_m ({tol * 100:g} cm) is too long for a route of {maze.route_len_m * 100:.1f} cm: the "
                f"goal would count within {MIN_TRAVEL_M * 1000:g} mm of the start")
    for k, length in enumerate(maze.branch_run_m, start=1):
        if length - tol < MIN_TRAVEL_M - 1e-9:
            return (f"maze.end_tol_m ({tol * 100:g} cm) is too long for dead end {k} ({length * 100:.1f} cm from "
                    f"where it is entered): "
                    f"reaching it would count within {MIN_TRAVEL_M * 1000:g} mm of entering it")
    return None


def generate(s: MazeSettings, seed: int, tries: int = 3000) -> Maze:
    """The maze for these settings and this seed (always the same for the same two); raises ValueError with the
    reason if none fits."""
    problem = settings_problem(s)
    if problem:
        raise ValueError(problem)
    rng = random.Random(seed)
    route_ok = False
    too_short: Optional[str] = None
    for _ in range(tries):
        got = _route(s, rng)
        if got is None:
            continue
        route_ok = True
        nodes, corners = got
        branches = _branches(s, rng, nodes, corners)
        if branches is None:
            continue
        maze = Maze(s, seed, nodes, corners, branches)
        _build(maze)
        too_short = tolerance_problem(maze)
        if too_short:                   # a short route (the branches were checked in settings_problem): draw again
            continue
        return maze
    if too_short:
        raise ValueError(f"{too_short}: use a smaller maze.end_tol_m, or more turns or a larger maze.cell_m")
    nl, nr, nj = _grid_bounds(s)
    if not route_ok:
        raise ValueError(
            f"a route with {s.turns} turn(s) and {s.corner_radius_m * 100:g} cm corners does not fit in the area "
            f"({nl + nr + 1} x {nj + 1} grid points of {s.cell_m * 100:g} cm): use fewer turns, a smaller corner "
            f"radius or a smaller cell, or a bigger area")
    raise ValueError(f"{s.forks} fork(s) do not fit a route with {s.turns} turn(s) in this area: every fork is a T where "
                     f"the route turns from down to sideways, and {s.turns} turn(s) give at most {(s.turns + 1) // 2} "
                     f"of those. Use fewer forks or more turns, shorter dead ends, or a bigger area")


# ---------------------------------------------------------------- the geometry
@dataclass
class Edge:
    pts: np.ndarray           # (n, 2) polyline, from node a to node b
    a: int
    b: int
    path: int                 # 0 = the route, k = dead end k
    s: np.ndarray             # (n,) arclength along its path at each point [m]


def _line(p0, p1) -> List[np.ndarray]:
    """Points from p0 (excluded) to p1 (included), DS_M apart or less."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    n = max(1, int(math.ceil(float(np.linalg.norm(p1 - p0)) / DS_M - 1e-9)))
    return [p0 + (p1 - p0) * (k / n) for k in range(1, n + 1)]


def _arc(corner, d1: str, d2: str, r: float) -> List[np.ndarray]:
    """The arc rounding a turn at `corner` from heading d1 to d2: from corner - r d1 (excluded) to corner + r d2."""
    c = np.asarray(corner, float)
    u1, u2 = np.array(DIRS[d1], float), np.array(DIRS[d2], float)
    centre = c - r * u1 + r * u2
    p0, p1 = c - r * u1, c + r * u2
    t0 = math.atan2(*(p0 - centre)[::-1])
    t1 = math.atan2(*(p1 - centre)[::-1])
    dt = (t1 - t0 + math.pi) % (2 * math.pi) - math.pi
    n = max(2, int(math.ceil(abs(dt) * r / DS_M)))
    return [centre + r * np.array([math.cos(t0 + dt * k / n), math.sin(t0 + dt * k / n)]) for k in range(1, n + 1)]


def _path_s(pts: np.ndarray, s0: float = 0.0) -> np.ndarray:
    return s0 + np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]


def _build(maze: Maze) -> None:
    """Polylines and the graph from the grid layout."""
    s = maze.settings
    r, cell = s.corner_radius_m, s.cell_m
    nodes, corners = maze.route_nodes, set(maze.corners)
    xy = [np.array(n, float) * cell for n in nodes]
    # Where each branch leaves the route: one radius before its grid point, along the route's heading there.
    junction_at: Dict[int, np.ndarray] = {}
    for b in maze.branches:
        d_in = _dir(nodes[b.root - 1], nodes[b.root])
        junction_at[b.root] = xy[b.root] - r * np.array(DIRS[d_in], float)
    # The route: straight legs (split at the junctions on them), an arc at each corner.
    pts: List[np.ndarray] = [xy[0]]
    jidx: Dict[int, int] = {}                     # branch root -> index of its junction in the route polyline
    i = 0
    n = len(nodes)
    while i < n - 1:
        d = _dir(nodes[i], nodes[i + 1])
        j = i + 1
        while j < n - 1 and j not in corners:
            j += 1
        end = xy[j] - (r * np.array(DIRS[d], float) if j in corners else 0.0)
        stops = sorted((float((junction_at[k] - pts[-1]) @ np.array(DIRS[d], float)), k)
                       for k in junction_at if i < k <= j)
        for _, k in stops:
            if np.linalg.norm(junction_at[k] - pts[-1]) > 1e-9:
                pts += _line(pts[-1], junction_at[k])
            jidx[k] = len(pts) - 1
        if np.linalg.norm(end - pts[-1]) > 1e-9:
            pts += _line(pts[-1], end)
        if j in corners:
            d2 = _dir(nodes[j], nodes[j + 1])
            if r > 0:
                pts += _arc(xy[j], d, d2, r)
        i = j
    route = np.array(pts)
    for k, v in jidx.items():                     # a junction at a corner with r = 0 is the corner itself
        assert np.linalg.norm(route[v] - junction_at[k]) < 1e-6, "junction off the route"
    route_s = _path_s(route)
    maze.route_len_m = float(route_s[-1])
    # Nodes: 0 = start, 1 = goal, then the junctions and the dead ends.
    maze.node_xy, maze.node_kind = [route[0], route[-1]], ["start", "goal"]
    # With a radius, each T's route arc ends at B, one radius along the route's exit from the grid point: a node
    # too (the bar joins there).
    bidx: Dict[int, int] = {}
    if r > 0:
        for b in maze.branches:
            B = xy[b.root] + r * np.array(DIRS[_dir(nodes[b.root], nodes[b.root + 1])], float)
            bidx[b.root] = jidx[b.root] + int(np.argmin(np.linalg.norm(route[jidx[b.root]:] - B, axis=1)))
            assert np.linalg.norm(route[bidx[b.root]] - B) < 1e-6, "the T's arc does not end on its row"
    cuts = sorted(set(jidx.values()) | set(bidx.values()))
    node_of_cut = {}
    for c in cuts:
        node_of_cut[c] = len(maze.node_xy)
        maze.node_xy.append(route[c])
        maze.node_kind.append("junction")
    bounds = [0] + cuts + [len(route) - 1]
    ends = [0] + [node_of_cut[c] for c in cuts] + [1]
    for (lo, hi), (na, nb) in zip(zip(bounds[:-1], bounds[1:]), zip(ends[:-1], ends[1:])):
        maze.edges.append(Edge(route[lo:hi + 1].copy(), na, nb, 0, route_s[lo:hi + 1].copy()))
    # The dead ends.
    maze.branch_len_m, maze.branch_run_m = [], []
    for k, b in enumerate(maze.branches, start=1):
        J = route[jidx[b.root]]
        d_in = _dir(nodes[b.root - 1], nodes[b.root])
        P = xy[b.root]
        u = np.array(DIRS[b.direction], float)
        bp = [J]
        if r > 0:
            bp += _arc(P, d_in, b.direction, r)
        n_arc = len(bp) - 1                        # bp[n_arc] = A, the arc's end on the row
        bp += _line(bp[-1], P + u * cell * b.cells)
        arr = np.array(bp)
        bs = _path_s(arr)
        maze.branch_len_m.append(float(bs[-1]))
        maze.branch_run_m.append(float(bs[-1] - bs[n_arc]))      # from A, entered by the bar (A = J at radius 0)
        nj = node_of_cut[jidx[b.root]]
        maze.node_xy.append(arr[-1])
        maze.node_kind.append("dead_end")
        nd = len(maze.node_xy) - 1
        if r <= 0:
            maze.edges.append(Edge(arr, nj, nd, k, bs))
            continue
        maze.node_xy.append(arr[n_arc])            # A: a node, the bar's other end
        maze.node_kind.append("junction")
        na = len(maze.node_xy) - 1
        e_arc = len(maze.edges)
        maze.edges.append(Edge(arr[:n_arc + 1].copy(), nj, na, k, bs[:n_arc + 1].copy()))
        maze.edges.append(Edge(arr[n_arc:].copy(), na, nd, k, bs[n_arc:].copy()))
        # The bar A -> B, on the route's path (its s runs up to B's, so the goal's progress is unaffected).
        bi = bidx[b.root]
        bar = np.array([arr[n_arc]] + _line(arr[n_arc], route[bi]))
        e_bar = len(maze.edges)
        maze.edges.append(Edge(bar, na, node_of_cut[bi], 0,
                               route_s[bi] - np.linalg.norm(bar - route[bi], axis=1)))
        e_route_arc = next(i for i, e in enumerate(maze.edges) if e.a == nj and e.b == node_of_cut[bi])
        poly = np.concatenate([arr[:n_arc + 1], bar[1:], route[jidx[b.root]:bi + 1][::-1][1:-1]])
        maze.rooms.append({"poly": poly, "edges": [e_arc, e_bar, e_route_arc], "node": nj})


# ---------------------------------------------------------------- holding the arm to it
class MazeTrack:
    """Which edge the arm is on, and the projection onto it -- see the module doc. Half-edges: each edge both
    ways, half-edge 2e runs a -> b, 2e + 1 runs b -> a; twin(h) = h ^ 1."""

    def __init__(self, maze: Maze) -> None:
        self.maze = maze
        self._pts, self._s, self._end, self._start, self._path = [], [], [], [], []
        for e in maze.edges:
            for fwd in (True, False):
                p = e.pts if fwd else e.pts[::-1]
                self._pts.append(np.ascontiguousarray(p))
                self._s.append(e.s if fwd else e.s[::-1])
                self._start.append(e.a if fwd else e.b)
                self._end.append(e.b if fwd else e.a)
                self._path.append(e.path)
        self._out: Dict[int, List[int]] = {}
        for h, a in enumerate(self._start):
            self._out.setdefault(a, []).append(h)
        self._d = [np.diff(p, axis=0) for p in self._pts]
        self._cum = [_path_s(p) for p in self._pts]            # arclength along each half-edge from its start
        self._l2 = [np.maximum((d * d).sum(axis=1), 1e-18) for d in self._d]
        self._win = max(2, int(math.ceil(WINDOW_M / DS_M)))
        self._chord = []
        look = max(LOOK_M, 2.0 * maze.settings.corner_radius_m)   # past a rounded exit's arc, so a curve and a
        for p in self._pts:                                       # straight leaving together point apart
            s = _path_s(p)
            q = p[min(len(p) - 1, int(np.searchsorted(s, look)))] - p[0]
            self._chord.append(q / max(float(np.linalg.norm(q)), 1e-12))
        self._zone = [self._zones(h) for h in range(len(self._pts))]
        self.path_start_m = self._path_starts(maze)         # where each path begins, along the maze from its start
        # The rooms (maze.junction_room): each T's head, a polygon, and the edges round it.
        self._rooms = maze.rooms if maze.settings.junction_room else []
        self._room = None                                      # the room the arm is in, or None
        # The heads of the Ts (with or without their rooms), for the elastic: the grid point P in the middle of the bar,
        # the unit direction from it up the stem, and how far from the start the stem's end is.
        self._heads = []
        for k, room in enumerate(maze.rooms, start=1):
            bar = maze.edges[room["edges"][1]]
            P, J = (bar.pts[0] + bar.pts[-1]) / 2.0, maze.node_xy[room["node"]]
            r = float(np.linalg.norm(J - P))
            self._heads.append({"P": P, "up": (J - P) / r, "r": r, "s": self.path_start_m.get(k, 0.0)})
        self._bar_of = {room["edges"][1]: i for i, room in enumerate(maze.rooms)}
        self._curves = {e for room in maze.rooms for e in (room["edges"][0], room["edges"][2])}
        self._bar_ends = {n for e in self._bar_of for n in (maze.edges[e].a, maze.edges[e].b)}
        self.reset()

    def _zones(self, h: int) -> np.ndarray:
        """Per segment of half-edge h: within ZONE_M of a junction at either end, or of a sharp corner."""
        s = _path_s(self._pts[h])
        mid = (s[:-1] + s[1:]) / 2
        near = np.zeros(len(mid), dtype=bool)
        for node, at in ((self._start[h], 0.0), (self._end[h], s[-1])):
            if self.maze.node_kind[node] == "junction":
                near |= np.abs(mid - at) <= ZONE_M
        d = self._d[h]
        u = d / np.sqrt(self._l2[h])[:, None]
        cos = (u[:-1] * u[1:]).sum(axis=1)
        for v in np.nonzero(cos < math.cos(math.radians(SHARP_DEG)))[0] + 1:
            near |= np.abs(mid - s[v]) <= ZONE_M
        return near

    @staticmethod
    def _path_starts(maze: Maze) -> Dict[int, float]:
        """How far from the start, along the maze, each path begins [m]: 0 for the route; for dead end k, the route's
        s at its junction (the spring measures a dead end's distance through it: helpers/admittance_step.Track)."""
        out = {0: 0.0}
        for e in maze.edges:
            if e.path > 0 and e.path not in out and abs(float(e.s[0])) < 1e-9:
                on_route = [r.s[-1] if r.b == e.a else r.s[0] for r in maze.edges
                            if r.path == 0 and e.a in (r.a, r.b)]
                out[e.path] = float(on_route[0]) if on_route else 0.0
        return out

    def reset(self) -> None:
        """At the start, on the route's first edge (a new trial)."""
        self.h = self._out[0][0]
        self.k = 0
        self.t = 0.0
        self._committed = 0
        self._room = None

    # -------------------------------------------------------------- where it is
    def tangent(self) -> np.ndarray:
        d = self._d[self.h][self.k]
        return d / math.sqrt(float(self._l2[self.h][self.k]))

    def in_zone(self) -> bool:
        return self._room is not None or bool(self._zone[self.h][self.k])

    def in_room(self) -> bool:
        return self._room is not None

    def path(self) -> int:
        """0 on the route, k on dead end k: the path the arm is on (in a room: the one it came from)."""
        return self._committed

    def _s_on_committed(self, h: int, s_here: float) -> float:
        """s on the committed path: where the arm is, or -- in a room, beside another path's rail -- the T's
        junction on the committed path."""
        if self._path[h] == self._committed or self._room is None:
            return s_here
        for hh in self._out.get(self._rooms[self._room]["node"], []):
            if self._path[hh] == self._committed:
                return float(self._s[hh][0])
        return s_here

    def s(self) -> float:
        """How far along its path the arm is [m] (on the route: from the start; on a dead end: from its junction)."""
        s = self._s[self.h]
        return self._s_on_committed(self.h, float(s[self.k] + (s[self.k + 1] - s[self.k]) * self.t))

    def _head(self) -> Optional[dict]:
        """The head of the T the arm is in (its room) or on (its bar), or None."""
        i = self._room if self._room is not None else self._bar_of.get(self.h // 2)
        return None if i is None else self._heads[i]

    def from_start(self, q: Optional[Sequence[float]] = None) -> float:
        """How far from the start the arm is along the maze [m]: s() plus where its path begins (path_start_m); at the
        head of a T, see the module doc. q: where it is, (a, b) [m]; None: the point of the rails it is kept at."""
        head = self._head()
        if head is None:
            return self.path_start_m.get(self._committed, 0.0) + self.s()
        d = (self.point() if q is None else np.asarray(q, dtype=float)) - head["P"]
        up = float(d @ head["up"])
        side = float(np.linalg.norm(d - up * head["up"]))
        return head["s"] + (head["r"] - up) + (math.pi / 2.0 - 1.0) * side

    def back(self) -> np.ndarray:
        """The unit direction (a, b) along the edge the arm is on that leads back toward the start (s decreasing); on a
        T's bar toward its middle, from either side (zeros there)."""
        if self.h // 2 in self._bar_of:
            return self._unit(self._heads[self._bar_of[self.h // 2]]["P"] - self.point())
        s = self._s[self.h]
        return -self.tangent() if s[self.k + 1] >= s[self.k] else self.tangent()

    @staticmethod
    def _unit(v: np.ndarray) -> np.ndarray:
        n = float(np.linalg.norm(v))
        return v / n if n > 1e-9 else np.zeros(2)

    def home(self, q: Sequence[float]) -> Tuple[np.ndarray, float]:
        """Where a let-go apple at q goes: (the unit direction (a, b), how far to where it stops [m]). At the head of a
        T, straight to the middle of the bar; elsewhere back along the rail (to the start, or a junction before it:
        project holds it there)."""
        head = self._head()
        if head is None:
            return self.back(), self.from_start()
        v = head["P"] - np.asarray(q, dtype=float)
        return self._unit(v), float(np.linalg.norm(v))

    def turns_onto_bar(self) -> bool:
        """Whether the rail the arm is on leads back (s decreasing) on to a T's bar: an exit, at the bar's end. A let-go
        apple carries on along it there, as a push would, rather than stopping at the junction."""
        if self.h // 2 in self._bar_of or self.h // 2 in self._curves:
            return False
        s = self._s[self.h]
        return (self._start[self.h] if s[-1] >= s[0] else self._end[self.h]) in self._bar_ends

    @staticmethod
    def _inside(q: np.ndarray, poly: np.ndarray) -> bool:
        """Is q inside the closed polygon (or within 1e-6 m of its edge)?"""
        x, y = poly[:, 0], poly[:, 1]
        x2, y2 = np.roll(x, -1), np.roll(y, -1)
        d = np.stack([x2 - x, y2 - y], axis=1)
        t = np.clip(((q - poly) * d).sum(axis=1) / np.maximum((d * d).sum(axis=1), 1e-18), 0.0, 1.0)
        if float(np.min(np.linalg.norm(poly + d * t[:, None] - q, axis=1))) < 1e-6:
            return True
        cross = ((y > q[1]) != (y2 > q[1])) & (q[0] < x + (q[1] - y) * (x2 - x) / np.where(y2 != y, y2 - y, 1e-18))
        return bool(np.count_nonzero(cross) % 2)

    def _room_near(self, point: np.ndarray) -> Optional[int]:
        """The room within WINDOW_M of this point of the maze, or None."""
        for i, room in enumerate(self._rooms):
            if float(np.min(np.linalg.norm(room["poly"] - point, axis=1))) < WINDOW_M:
                return i
        return None

    def _room_foot(self, i: int, q: np.ndarray):
        """The point of room i's rails nearest q: (half-edge, segment, t) -- where the arm is kept track of while in
        the room, and where it leaves from."""
        best = None
        for e in self._rooms[i]["edges"]:
            h = 2 * e
            p0, d, l2 = self._pts[h], self._d[h], self._l2[h]
            t = np.clip(((q - p0[:-1]) * d).sum(axis=1) / l2, 0.0, 1.0)
            dist = np.linalg.norm(p0[:-1] + d * t[:, None] - q, axis=1)
            j = int(np.argmin(dist))
            if best is None or dist[j] < best[0]:
                best = (float(dist[j]), h, j, float(t[j]))
        return best[1:]

    def point(self) -> np.ndarray:
        return self._pts[self.h][self.k] + self._d[self.h][self.k] * self.t

    # -------------------------------------------------------------- the projection
    def _choose(self, node: int, exclude: int, hint: Optional[np.ndarray]) -> Optional[int]:
        """At a node, the half-edge to carry on along: the one the hint (the hand's force) points into most,
        never back the way it came. None at a dead end, the start or the goal, or a hint pointing nowhere."""
        cands = [h for h in self._out.get(node, []) if h != exclude]
        if not cands or hint is None or float(np.linalg.norm(hint)) < 1e-12:
            return None
        score = [float(self._chord[h] @ hint) for h in cands]
        order = sorted(range(len(cands)), key=lambda i: -score[i])
        if score[order[0]] <= 0.0:
            return None
        if len(order) > 1 and score[order[0]] - score[order[1]] < CHOICE_MARGIN * float(np.linalg.norm(hint)):
            return None                     # straight into the head of a T: held there until he picks a side
        return cands[order[0]]

    def _window(self, h: int, k: int, q: np.ndarray):
        """Nearest point to q on half-edge h, near segment k: (segment, t unclipped, t clipped, point)."""
        p0, d, l2 = self._pts[h], self._d[h], self._l2[h]
        lo, hi = max(0, k - self._win), min(len(d) - 1, k + self._win)
        t_raw = ((q - p0[lo:hi + 1]) * d[lo:hi + 1]).sum(axis=1) / l2[lo:hi + 1]
        t = np.clip(t_raw, 0.0, 1.0)
        near = p0[lo:hi + 1] + d[lo:hi + 1] * t[:, None]
        i = int(np.argmin(((q - near) ** 2).sum(axis=1)))
        return lo + i, float(t_raw[i]), float(t[i]), near[i]

    def along(self, q: Sequence[float]) -> float:
        """How far along the path the arm is on q lies [m] (as s()), never crossing to another edge."""
        k, _, t, _ = self._window(self.h, self.k, np.asarray(q, dtype=float))
        s = self._s[self.h]
        return self._s_on_committed(self.h, float(s[k] + (s[k + 1] - s[k]) * t))

    def project(self, q: Sequence[float], force: Optional[Sequence[float]] = None, commit: bool = True) -> np.ndarray:
        """The point of the maze for q (an offset from the start, (a, b) [m]), along the edge the arm is on and
        across a junction into the branch `force` points into. At an edge's end the push counts in ANY direction
        but back (at a sharp junction it is square to the edge, so q is not past the end, only off it). With no
        push (`force` None) it never crosses a junction, so a hand resting there never hops edges on reading
        noise. commit False: look only (the edge the arm is on stays)."""
        q = np.asarray(q, dtype=float)
        f = None if force is None else np.asarray(force, dtype=float)
        if f is not None and float(np.linalg.norm(f)) < 1e-9:
            f = None
        h, k = self.h, self.k
        out, t_out = None, 0.0
        if self._rooms:                                         # the head of a T: open inside it
            i = self._room if self._room is not None else self._room_near(self.point())
            if i is not None and self._inside(q, self._rooms[i]["poly"]):
                if commit:
                    self.h, self.k, self.t = self._room_foot(i, q)
                    self._room = i
                return q.copy()
            if i is not None and self._room is not None:        # leaving it: from the rail nearest where it left
                h, k, _ = self._room_foot(i, q)
        entered = False                                         # just crossed a junction: not straight back
        for _ in range(4):                                      # at most a few nodes in one step
            p0, d = self._pts[h], self._d[h]
            gi, t_raw, t, near = self._window(h, k, q)
            seg = math.sqrt(float(self._l2[h][gi]))
            cum = self._cum[h]
            for at_end in (True, False):
                node_i, t_edge = (len(d) - 1, 1.0) if at_end else (0, 0.0)
                node_p = p0[-1] if at_end else p0[0]
                # How far beyond the node q lies [m]; negative: short of it, along the edge.
                if at_end:
                    past = (t_raw - 1.0) * seg if gi == node_i else -(cum[-1] - cum[gi] - t * seg)
                else:
                    past = -t_raw * seg if gi == node_i else -(cum[gi] + t * seg)
                if past < -SNAP_M or float(np.linalg.norm(q - node_p)) <= 1e-9 or (entered and not at_end):
                    continue
                if past < 0.0:              # short of the node: only a push turning off the edge, not one along it
                    toward = d[-1] if at_end else -d[0]
                    if f is None or abs(float(f @ toward)) / math.sqrt(float(toward @ toward)) > 0.5 * float(np.linalg.norm(f)):
                        continue
                nxt = self._choose(self._end[h] if at_end else self._start[h], h ^ 1 if at_end else h, f)
                if nxt is not None:
                    h, k, entered = nxt, 0, True
                    break
                if past >= -1e-9:                               # a wall (a dead end, the start, the goal), or
                    out, k, t_out = node_p.copy(), gi, t_edge   # no push into any branch: held at the node
                    break
            else:
                out, k, t_out = near, gi, t
                break
            if out is not None:
                break
        if out is None:                                         # (not reached: nodes are cm apart)
            out, h, k, t_out = self.point(), self.h, self.k, self.t
        if commit:
            self._set(h, k, t_out)
        return out

    def _set(self, h: int, k: int, t: float) -> None:
        self.h, self.k, self.t = h, k, t
        self._room = None
        self._committed = self._path[h]


# ---------------------------------------------------------------- watching the arm go along it
class PathProgress:
    """Where the arm has got to on a maze or a felt track, tick by tick, for the actions that watch it
    (actions/maze_monitor.py, helpers/chain_reach.ChainJudge). Feed update(path, s) with MazeTrack's position (path
    0 = the route, k = dead end k, the felt T's other arm being 1; s = how far along it [m]); it returns what happened,
    in order:

        ("branch", k)      on to dead end k
        ("route", k)       back on the route, out of dead end k
        ("dead_end", k)    dead end k's end reached (once per visit)
        ("goal", None)     the route's end reached (every tick from then on: the caller stops)

    A path's end counts end_tol_m short of it, never within MIN_TRAVEL_M of where the arm came on to it."""

    def __init__(self, maze: Maze, end_tol_m: float) -> None:
        self._maze, self._end_tol = maze, float(end_tol_m)
        self.path = 0                      # 0 = the route, k = dead end k
        self._entry = 0.0                  # how far along the current path [m] the arm came on to it
        self._at_end = False               # at the end of the dead end it is on
        self.farthest_m = 0.0              # the farthest along the route it has been

    def reached_at(self, length: float, entry: float) -> float:
        """How far along a path [m] its end counts as reached: end_tol_m short of it, never within MIN_TRAVEL_M of
        `entry`, where along it the arm came on (a dead end with a radius can be entered by its arc at 0 or by the
        T's bar part way along; the settings are checked for both, this guards a race past the check)."""
        return max(length - self._end_tol, min(entry + MIN_TRAVEL_M, length))

    def update(self, path: int, s: float) -> List[tuple]:
        out: List[tuple] = []
        if path != self.path:
            left, self.path, self._entry, self._at_end = self.path, path, s, False
            out.append(("branch", path) if path > 0 else ("route", left))
        if path > 0:
            if not self._at_end and s >= self.reached_at(self._maze.branch_len_m[path - 1], self._entry):
                self._at_end = True
                out.append(("dead_end", path))
            return out
        self.farthest_m = max(self.farthest_m, s)
        if s >= self.reached_at(self._maze.route_len_m, 0.0):
            out.append(("goal", None))
        return out


# ---------------------------------------------------------------- for the dashboard and the node
def maze_for(values: Dict[str, object], subject: str = "") -> Maze:
    """The maze a full set of parameter values gives (seed 0 = today's for this monkey); raises ValueError."""
    s = settings_from(lambda n: values[n])
    return generate(s, s.seed or day_seed(subject))


def params_problem(values: Dict[str, object], subject: str = "") -> Optional[str]:
    """None if the maze parameters make a maze, else the reason. What the dashboard checks before Start."""
    if "maze.turns" not in values:
        return None
    try:
        maze_for(values, subject)
    except (KeyError, TypeError) as exc:
        return f"maze settings: {exc}"
    except ValueError as exc:
        return f"maze: {exc}"
    return None

"""The generated maze: its layout from a few numbers, and holding the arm to it -- no ROS, unit-tested.

The task (actions/maze_monitor.py on the free-move node, free_move.rail_axis maze; design: robot tasks doc,
section 2.1): a FELT maze in the plane facing the monkey, below the start, so every vertical leg is travelled
DOWN (climbing fights the arm's gravity residual). The arm is held to the maze's rails by the admittance; he
pushes the apple along them from the start to the goal. Cues only for the trial's start and the reward.

THE LAYOUT, from these settings (all but the area are live, from the next trial):

    maze.turns            the route from the start to the goal turns this many times (its complexity)
    maze.forks            this many dead-end side branches off the route (the choices)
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
the first and last legs at least one radius. A dead end leaves the route at one of its grid points, in a
direction the route does not take there (never up), and runs 1..branch_cells cells into free grid points.
With a radius, a branch peels off the route SMOOTHLY in the direction of travel: one radius before the grid
point (the junction), as an arc, so arriving at a fork the choice is "carry on" or "curve off", as at the
route's own corners. Coordinates are offsets from the start in the plane facing him: a = base +Y (right, as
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
can push into the new direction.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from sinthlab_bringup.helpers.forage import day_seed   # noqa: F401  (today's maze: the same seed rule)

DS_M = 0.002            # the polylines' spacing [m]
WINDOW_M = 0.02         # each step looks this far along the edge either side of where the arm was [m]
LOOK_M = 0.02           # a branch's direction at a junction: the chord to this far along it [m]
ZONE_M = 0.02           # the whole in-plane force counts this close to a junction or a sharp corner [m]
SHARP_DEG = 20.0        # a polyline vertex turning more than this is a sharp corner (corner_radius_m 0)
OVERSHOOT_M = 0.001     # with no push to go by, an edge is left only for a point this far past its end [m]
SNAP_M = 0.003          # a push turns into a junction's branch from this close to the junction [m]
END_STRAIGHT_M = 0.005  # the first and last legs keep this much straight beyond their arc [m]
DIRS = {"L": (-1, 0), "R": (1, 0), "D": (0, -1), "U": (0, 1)}
OPP = {"L": "R", "R": "L", "D": "U", "U": "D"}

PARAMS = ("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.cell_m", "maze.branch_cells", "maze.seed",
          "maze.end_tol_m", "maze.left_m", "maze.right_m", "maze.depth_m")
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

    def record(self) -> dict:
        return {k.split(".", 1)[1]: getattr(self, k.split(".", 1)[1]) for k in PARAMS}


_INTS = ("turns", "forks", "branch_cells", "seed")


def settings_from(get: Callable[[str], object]) -> MazeSettings:
    """MazeSettings from parameter values (get(name) -> value)."""
    s = MazeSettings()
    for name in PARAMS:
        attr = name.split(".", 1)[1]
        v = get(name)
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

    def grid_xy(self, node: Tuple[int, int]) -> np.ndarray:
        return np.array(node, dtype=float) * self.settings.cell_m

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
    """s.forks dead ends off the route, or None if they do not fit this route."""
    nl, nr, nj = _grid_bounds(s)
    r, cell = s.corner_radius_m, s.cell_m
    taken = set(nodes)
    turns = set(corners)
    out: List[Branch] = []
    cands = list(range(1, len(nodes) - 1))
    for _ in range(s.forks):
        rng.shuffle(cands)
        placed = False
        for i in cands:
            if any(b.root == i for b in out):
                continue
            d_in, d_out = _dir(nodes[i - 1], nodes[i]), _dir(nodes[i], nodes[i + 1])
            if i not in turns:
                # The junction is one radius before the grid point: it must lie on the straight part after the
                # previous corner's arc (or the start).
                prev = max([c for c in corners if c < i], default=0)
                room = (i - prev) * cell - (r if prev > 0 else END_STRAIGHT_M)
                if room < r - 1e-9:
                    continue
            dirs = [d for d in ("L", "R", "D") if d != d_out and d != OPP[d_in]]
            rng.shuffle(dirs)
            for d in dirs:
                lo = 1 if d == d_in else _cells(r + END_STRAIGHT_M, cell)
                for cells in range(rng.randint(lo, max(lo, s.branch_cells)), lo - 1, -1):
                    if cells > s.branch_cells:
                        continue
                    dx, dy = DIRS[d]
                    pts = [(nodes[i][0] + dx * m, nodes[i][1] + dy * m) for m in range(1, cells + 1)]
                    if all(-nl <= px <= nr and -nj <= py <= 0 and (px, py) not in taken for px, py in pts):
                        out.append(Branch(i, d, cells))
                        taken.update(pts)
                        placed = True
                        break
                if placed:
                    break
            if placed:
                break
        if not placed:
            return None
    return out


def generate(s: MazeSettings, seed: int, tries: int = 3000) -> Maze:
    """The maze for these settings and this seed (always the same for the same two); raises ValueError with the
    reason if none fits."""
    problem = settings_problem(s)
    if problem:
        raise ValueError(problem)
    rng = random.Random(seed)
    route_ok = False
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
        return maze
    nl, nr, nj = _grid_bounds(s)
    if not route_ok:
        raise ValueError(
            f"a route with {s.turns} turn(s) and {s.corner_radius_m * 100:g} cm corners does not fit in the area "
            f"({nl + nr + 1} x {nj + 1} grid points of {s.cell_m * 100:g} cm): use fewer turns, a smaller corner "
            f"radius or a smaller cell, or a bigger area")
    raise ValueError(f"{s.forks} dead end(s) do not fit around a route with {s.turns} turn(s) in this area: use "
                     f"fewer forks or turns, shorter dead ends, or a bigger area")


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
    cuts = sorted(set(jidx.values()))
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
    maze.branch_len_m = []
    for k, b in enumerate(maze.branches, start=1):
        J = route[jidx[b.root]]
        d_in = _dir(nodes[b.root - 1], nodes[b.root])
        P = xy[b.root]
        u = np.array(DIRS[b.direction], float)
        bp = [J]
        if b.direction != d_in and r > 0:
            bp += _arc(P, d_in, b.direction, r)
        bp += _line(bp[-1], P + u * cell * b.cells)
        arr = np.array(bp)
        bs = _path_s(arr)
        maze.branch_len_m.append(float(bs[-1]))
        maze.node_xy.append(arr[-1])
        maze.node_kind.append("dead_end")
        maze.edges.append(Edge(arr, node_of_cut[jidx[b.root]], len(maze.node_xy) - 1, k, bs))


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
        for p in self._pts:
            s = _path_s(p)
            q = p[min(len(p) - 1, int(np.searchsorted(s, LOOK_M)))] - p[0]
            self._chord.append(q / max(float(np.linalg.norm(q)), 1e-12))
        self._zone = [self._zones(h) for h in range(len(self._pts))]
        self.reset()

    def _zones(self, h: int) -> np.ndarray:
        """Per segment of half-edge h: within ZONE_M of a junction at either end, or of a sharp corner."""
        p, s = self._pts[h], _path_s(self._pts[h])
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

    def reset(self) -> None:
        """At the start, on the route's first edge (a new trial)."""
        self.h = self._out[0][0]
        self.k = 0
        self.t = 0.0

    # -------------------------------------------------------------- where it is
    def tangent(self) -> np.ndarray:
        d = self._d[self.h][self.k]
        return d / math.sqrt(float(self._l2[self.h][self.k]))

    def in_zone(self) -> bool:
        return bool(self._zone[self.h][self.k])

    def path(self) -> int:
        """0 on the route, k on dead end k."""
        return self._path[self.h]

    def s(self) -> float:
        """How far along its path the arm is [m] (on the route: from the start; on a dead end: from its junction)."""
        s = self._s[self.h]
        return float(s[self.k] + (s[self.k + 1] - s[self.k]) * self.t)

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
        best = int(np.argmax(score))
        return cands[best] if score[best] > 0.0 else None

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
        """How far along the path of the edge the arm is on q lies [m] (as s()), never crossing to another edge."""
        k, _, t, _ = self._window(self.h, self.k, np.asarray(q, dtype=float))
        s = self._s[self.h]
        return float(s[k] + (s[k + 1] - s[k]) * t)

    def project(self, q: Sequence[float], force: Optional[Sequence[float]] = None, commit: bool = True) -> np.ndarray:
        """The point of the maze for q (an offset from the start, (a, b) [m]), along the edge the arm is on and
        across a junction into the branch `force` points into. At an edge's end the push counts in ANY direction
        but back (at a sharp junction it is square to the edge, so q is not past the end, only off it); with no
        push, only a point OVERSHOOT_M past the end crosses, so a hand resting at a junction never hops edges on
        noise. commit False: look only (the edge the arm is on stays)."""
        q = np.asarray(q, dtype=float)
        f = None if force is None else np.asarray(force, dtype=float)
        if f is not None and float(np.linalg.norm(f)) < 1e-9:
            f = None
        h, k = self.h, self.k
        out, t_out = None, 0.0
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
                hint = f if f is not None else (q - node_p if past > OVERSHOOT_M else None)
                nxt = self._choose(self._end[h] if at_end else self._start[h], h ^ 1 if at_end else h, hint)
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
            self.h, self.k, self.t = h, k, t_out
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

"""Chained Reaches: two cued reaches linked at a right angle -- the trial logic, no ROS, unit-tested.

The step between Cued Reaches (one cued reach per trial) and the Maze (a felt route with turns and forks, no
cues): actions/chain_reach.py on the free-move node, free_move.rail_axis chain. In the plane facing the monkey,
from the start:

    cue 1   one quarter of the ring lights the FIRST direction (right, left, down or up) with the go cue
    leg 1   he pushes the apple chain.leg_m that way, to the corner
    cue 2   at the corner the ring lights the SECOND direction, a quarter turn from the first (either side)
    leg 2   he pushes the apple chain.leg_m that way: the goal, ONE reward (`reach`)

THE MODES (chain.mode, the card's tabs, live from the next trial), from most guided to least:

    felt_l          FELT L: the arm is held to an L-shaped rail, leg 1 then leg 2, round a rounded corner, as
                    the maze's rails hold it (helpers/maze_gen.MazeTrack). Both cues show; there is only one way
                    to go. Teaches following a turn, and that the second cue comes at the corner.
    felt_t_retry    FELT T, CAN CORRECT: leg 1 is a rail ending in the head of a T, open both ways (the maze's
                    T junction, with its room). Cue 2 says which way. The wrong arm's end is `wrong_end`, with
                    nothing else: he can come back along the T's bar and go on to the goal.
    felt_t          FELT T, ONE CHOICE: the same T; the wrong arm's end ends the trial (`reach_wrong`, no juice).
    free            FREE: no rail, the apple free in the plane facing him inside the box. Leg 1 ends when the
                    apple has gone chain.leg_m from the start: inside chain.cone_deg of the first direction, cue 2
                    lights; outside it, `reach_wrong`. Leg 2 is measured from where leg 1 ended, the same way.

On the felt tracks the second cue lights CUE2_LEAD_M before the corner's junction (the end of leg 1's straight,
chain.leg_m - chain.corner_radius_m along it), so in a T he knows the way before he has to choose it.

THE SCHEDULE (ChainSchedule): shuffled blocks in which every pair (first direction, second direction) the
settings allow comes once: each first direction in chain.first, then both of its quarter turns. A change of
chain.first starts a new block.

Directions are named from the monkey's side, as in Cued Reaches, Free (helpers/free_reach.py): right = base
+Y, up = +Z. The felt track is a helpers/maze_gen.Maze with one corner (and, in a T, one dead end at it), its
grid cell chain.leg_m, built per trial: offsets (a, b) from the start, a = right, b = up.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import numpy as np

from sinthlab_bringup.helpers import maze_gen
from sinthlab_bringup.helpers.free_reach import (BOX_MARGIN_M, DIRECTIONS, QUARTER, angle_of, crossing, frontal,
                                                 unit)

MODES = ("felt_l", "felt_t_retry", "felt_t", "free")
FELT = ("felt_l", "felt_t_retry", "felt_t")
T_MODES = ("felt_t_retry", "felt_t")
# The second leg turns a quarter either way from the first.
TURNS: Dict[str, Tuple[str, str]] = {"right": ("up", "down"), "left": ("up", "down"),
                                     "up": ("right", "left"), "down": ("right", "left")}
_LETTER = {"right": "R", "left": "L", "up": "U", "down": "D"}
CUE2_LEAD_M = 0.005       # felt: the second cue lights this far before the corner's junction [m]
MIN_CUE2_M = 0.02         # ...which must be at least this far along leg 1, well after the go cue's light goes out [m]


# ---------------------------------------------------------------- settings and their checks
@dataclass
class ChainSettings:
    mode: str = "felt_l"
    first: List[str] = field(default_factory=lambda: ["right", "left", "down", "up"])
    leg_m: float = 0.05
    corner_radius_m: float = 0.015
    end_tol_m: float = 0.01
    cone_deg: float = 20.0

    def felt(self) -> bool:
        return self.mode in FELT

    def cue2_at_m(self) -> float:
        """Felt: how far along leg 1 the second cue lights [m]."""
        return self.leg_m - self.corner_radius_m - CUE2_LEAD_M


PARAMS = ("chain.mode", "chain.first", "chain.leg_m", "chain.corner_radius_m", "chain.end_tol_m", "chain.cone_deg")
_FLOATS = {"chain.leg_m": "leg_m", "chain.corner_radius_m": "corner_radius_m", "chain.end_tol_m": "end_tol_m",
           "chain.cone_deg": "cone_deg"}


def settings_from(get: Callable[[str], object]) -> ChainSettings:
    """ChainSettings from parameter values (get(name) -> value)."""
    s = ChainSettings(mode=str(get("chain.mode")).strip().lower(),
                      first=[str(d).strip().lower() for d in (get("chain.first") or [])])
    for name, attr in _FLOATS.items():
        setattr(s, attr, float(get(name)))
    return s


def settings_problem(s: ChainSettings) -> Optional[str]:
    """None if the settings make sense together, else the reason (how they fit the box is box_problem's)."""
    if s.mode not in MODES:
        return f"chain.mode must be one of {list(MODES)}, got {s.mode!r}"
    if not s.first:
        return "chain.first needs at least one direction"
    bad = [d for d in s.first if d not in DIRECTIONS]
    if bad:
        return f"chain.first: unknown {bad}; use {list(DIRECTIONS)}"
    if len(set(s.first)) != len(s.first):
        return "chain.first lists a direction twice"
    if not 0.0 < s.cone_deg < 45.0:
        return "chain.cone_deg must be between 0 and 45 (wider and two directions' targets overlap)"
    if s.leg_m <= 0.0:
        return "chain.leg_m must be positive"
    if not 0.0 <= s.corner_radius_m < s.leg_m / 2:
        return (f"chain.corner_radius_m ({s.corner_radius_m:g}) must be 0 or more and under half of chain.leg_m "
                f"({s.leg_m:g}), so each leg keeps a straight part")
    if s.cue2_at_m() < MIN_CUE2_M - 1e-9:
        return (f"the second cue would light {s.cue2_at_m() * 100:.1f} cm along the first leg (chain.leg_m - "
                f"chain.corner_radius_m - {CUE2_LEAD_M * 1000:g} mm); it needs at least {MIN_CUE2_M * 100:g} cm: "
                f"use a longer leg or a smaller corner radius")
    run = s.leg_m - s.corner_radius_m           # leg 2's straight, and a T's dead end from where the bar enters it
    if s.end_tol_m <= 0.0 or run - s.end_tol_m < maze_gen.MIN_TRAVEL_M - 1e-9:
        return (f"chain.end_tol_m ({s.end_tol_m * 100:g} cm) must be positive and at most "
                f"{max(0.0, run - maze_gen.MIN_TRAVEL_M) * 100:.1f} cm with these legs, so the goal and the T's ends "
                f"count only once the arm has moved {maze_gen.MIN_TRAVEL_M * 1000:g} mm along them")
    return None


def needed_points(s: ChainSettings) -> List[np.ndarray]:
    """Every frontal-plane offset from the start a trial under these settings can need the arm at: each first
    leg's corner, and both ends of its T (a goal or the other arm). The legs are straight between them."""
    pts = []
    for name in s.first:
        c = s.leg_m * unit(name)
        pts.append(c)
        for turn in TURNS[name]:
            pts.append(c + s.leg_m * unit(turn))
    return pts


def box_problem(s: ChainSettings, lo3: Sequence[float], hi3: Sequence[float]) -> Optional[str]:
    """None if every point needed_points() lists is inside the box (offsets from the start, base frame) with
    BOX_MARGIN_M to spare; else which one is not. Checked whatever the mode, so a switch between trials can
    never ask for a leg the box cuts off."""
    lo, hi = frontal(lo3) + BOX_MARGIN_M, frontal(hi3) - BOX_MARGIN_M
    for p in needed_points(s):
        if np.any(p < lo - 1e-9) or np.any(p > hi + 1e-9):
            where = ", ".join(f"{abs(v) * 100:.1f} cm {name[int(v < 0)]}" for v, name in
                              ((p[0], ("right", "left")), (p[1], ("up", "down"))) if abs(v) > 1e-6)
            return (f"a trial needs the apple {where} from the start, outside the box (free_move.box, "
                    f"{BOX_MARGIN_M * 1000:.0f} mm margin): shorten chain.leg_m or drop a first direction "
                    f"(chain.first)")
    return None


def params_problem(values: Dict[str, object]) -> Optional[str]:
    """None if a full set of parameter values (flat names, the box included) makes sense together and fits the
    box; else the reason. What the dashboard checks before a run or a live change; the node checks the same."""
    if "chain.mode" not in values:
        return None
    from sinthlab_bringup.helpers.free_move_box import box_bounds
    try:
        s = settings_from(lambda n: values[n])
        lo, hi = box_bounds(lambda n: values[n])
    except (KeyError, TypeError, ValueError) as exc:
        return f"chained reach settings: {exc}"
    if str(values.get("free_move.rail_axis", "chain")) != "chain":
        return "Chained Reaches needs free_move.rail_axis chain"
    return settings_problem(s) or box_problem(s, lo, hi)


# ---------------------------------------------------------------- the per-trial plan and the schedule
@dataclass
class ChainPlan:
    first: str
    second: str
    block: int = 0

    def name(self) -> str:
        """The trial's target, as recorded: first-second, e.g. up-right."""
        return f"{self.first}-{self.second}"

    def other(self) -> str:
        """The T's other arm: the quarter turn not cued."""
        return next(t for t in TURNS[self.first] if t != self.second)

    def record(self) -> dict:
        return {"first": self.first, "second": self.second, "block": self.block}


def pairs(s: ChainSettings) -> List[Tuple[str, str]]:
    return [(f, t) for f in s.first for t in TURNS[f]]


class ChainSchedule:
    """Shuffled blocks: every allowed (first, second) pair once per block; a change of chain.first starts a new
    block. The same pair never runs twice in a row across a block's edge."""

    def __init__(self, settings: ChainSettings, rng: Optional[random.Random] = None) -> None:
        self._rng = rng or random.Random()
        self._s = settings
        self._queue: List[ChainPlan] = []
        self._key = None
        self._last: Optional[Tuple[str, str]] = None
        self.block = 0

    def configure(self, settings: ChainSettings) -> None:
        self._s = settings

    def _new_block(self) -> None:
        self.block += 1
        self._key = tuple(self._s.first)
        order = pairs(self._s)
        self._rng.shuffle(order)
        if len(order) > 1 and order[0] == self._last:
            order.append(order.pop(0))
        self._queue = [ChainPlan(f, t, self.block) for f, t in order]

    def next(self) -> ChainPlan:
        if tuple(self._s.first) != self._key or not self._queue:
            self._new_block()
        plan = self._queue.pop(0)
        self._last = (plan.first, plan.second)
        return plan

    def remaining(self) -> int:
        return len(self._queue)


# ---------------------------------------------------------------- the felt track
def track_for(plan: ChainPlan, s: ChainSettings) -> maze_gen.Maze:
    """The trial's felt track, as a maze: leg 1 from the start to the corner, the rounded turn, leg 2 to the goal;
    in a T mode also the other arm, a dead end at the corner (the maze's T junction, with its room). Offsets
    (a, b) from the start [m]; node 1 is the goal."""
    u1, u2 = DIRECTIONS[plan.first], DIRECTIONS[plan.second]
    corner = (int(u1[0]), int(u1[1]))
    goal = (corner[0] + int(u2[0]), corner[1] + int(u2[1]))
    t = s.mode in T_MODES
    ms = maze_gen.MazeSettings(turns=1, forks=int(t), corner_radius_m=s.corner_radius_m, cell_m=s.leg_m,
                               branch_cells=1, seed=0, end_tol_m=s.end_tol_m, left_m=s.leg_m, right_m=s.leg_m,
                               depth_m=s.leg_m, junction_room=True)
    branches = [maze_gen.Branch(1, _LETTER[plan.other()], 1)] if t else []
    maze = maze_gen.Maze(ms, 0, [(0, 0), corner, goal], [1], branches)
    maze_gen._build(maze)
    return maze


def track_record(maze: maze_gen.Maze) -> dict:
    """For the trial's sidecar: the felt track's lengths and its goal."""
    return {"route_len_m": round(maze.route_len_m, 4), "branch_len_m": [round(v, 4) for v in maze.branch_len_m],
            "goal": [round(float(v), 4) for v in maze.node_xy[1]]}


def nearest_direction(d: Sequence[float], exclude: Optional[str] = None) -> str:
    """The named direction (right, up, left, down) a frontal-plane vector points nearest to, leaving out `exclude`:
    for a wrong leg, the cued direction, so a leg 20-45 deg off its cue is named by the side it went to."""
    a = angle_of(d)
    return min((n for n in DIRECTIONS if n != exclude),
               key=lambda n: abs((a - angle_of(unit(n)) + 180.0) % 360.0 - 180.0))


# ---------------------------------------------------------------- one trial
class ChainJudge:
    """One trial's progress from the go cue to its outcome. Feed it where the arm is -- felt(path, s) on a felt
    track (helpers/maze_gen.MazeTrack: path 0 = the route, 1 = the T's other arm; s = how far along it), or
    free(d), the frontal-plane offset from the start -- and it returns the events, in order:

        ("corner", second)       leg 1 done: light the second cue
        ("wrong_end", side)      felt T, can correct: the other arm's end, reached (once per visit)
        ("reach", second)        the goal: the trial's outcome, the reward
        ("reach_wrong", where)   felt T, one choice: the other arm's end; free: a leg outside its cone (`where`:
                                 the direction it went, nearest of the three other than its cue). The trial's
                                 outcome.

    In Free, leg 2 is measured from the ideal corner (chain.leg_m along the first direction), not from where leg 1
    ended: the goal is the same point whatever leg 1's error, so the box check (box_problem) covers every trial.

    Nothing more is returned once an outcome has been."""

    def __init__(self, plan: ChainPlan, s: ChainSettings, maze: Optional[maze_gen.Maze] = None) -> None:
        if s.felt() and maze is None:
            raise ValueError("a felt mode needs the trial's track (track_for)")
        self.plan, self._s, self._maze = plan, s, maze
        self.leg = 1                       # the leg he is on: 1, then 2 after the corner
        self.done = False
        self._path, self._entry, self._at_end = 0, 0.0, False
        self._result = {"corner": 0, "first_deg": None, "first_error_deg": None, "second_deg": None,
                        "second_error_deg": None, "wrong_ends": 0, "other_arm_entered": 0}

    def result(self) -> dict:
        return dict(self._result)

    def _reached_at(self, length: float, entry: float) -> float:
        """As actions/maze_monitor.py: end_tol_m short of a path's end, never within MIN_TRAVEL_M of where the arm
        came on to it."""
        return max(length - self._s.end_tol_m, min(entry + maze_gen.MIN_TRAVEL_M, length))

    def _corner(self) -> List[tuple]:
        self.leg = 2
        self._result["corner"] = 1
        return [("corner", self.plan.second)]

    def felt(self, path: int, s: float) -> List[tuple]:
        if self.done:
            return []
        out: List[tuple] = []
        if self.leg == 1 and (path != 0 or s >= self._s.cue2_at_m()):
            out += self._corner()
        if self.leg == 1:
            return out
        if path != self._path:                           # on to the other arm, or back on the route
            self._path, self._entry, self._at_end = path, s, False
            if path > 0:
                self._result["other_arm_entered"] += 1
        if path > 0:
            if not self._at_end and s >= self._reached_at(self._maze.branch_len_m[path - 1], self._entry):
                self._at_end = True                      # once per visit
                if self._s.mode == "felt_t":
                    self.done = True
                    return out + [("reach_wrong", self.plan.other())]
                self._result["wrong_ends"] += 1
                out.append(("wrong_end", self.plan.other()))
            return out
        if s >= self._reached_at(self._maze.route_len_m, 0.0):
            self.done = True
            out.append(("reach", self.plan.second))
        return out

    def free(self, d: Sequence[float]) -> List[tuple]:
        if self.done:
            return []
        d = np.asarray(d, dtype=float)
        if self.leg == 1:
            got = crossing(d, self._s.leg_m, self.plan.first, self._s.cone_deg)
            if got is None:
                return []
            ok, ang, err = got
            self._result.update(first_deg=ang, first_error_deg=err)
            if not ok:
                self.done = True
                return [("reach_wrong", nearest_direction(d, self.plan.first))]
            return self._corner()
        rel = d - self._s.leg_m * unit(self.plan.first)           # from the ideal corner
        got = crossing(rel, self._s.leg_m, self.plan.second, self._s.cone_deg)
        if got is None:
            return []
        ok, ang, err = got
        self._result.update(second_deg=ang, second_error_deg=err)
        self.done = True
        return [("reach", self.plan.second)] if ok else [("reach_wrong", nearest_direction(rel, self.plan.second))]


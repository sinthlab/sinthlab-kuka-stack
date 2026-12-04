#!/usr/bin/env python3
"""The generated maze: one route from the start to the goal per trial (design: robot tasks doc, section 2.1).

The arm is held to the maze's rails by the admittance (free_move.rail_axis maze, actions/admittance_move.py;
the layout and the rails: helpers/maze_gen.py). Felt only: the go cue starts the trial (the whole ring, as
in every task) and nothing shows the layout. ONE REWARD, at the goal:

    go cue -> he pushes the apple along the rails
    a branch    the arm enters dead end k                       -> `maze_branch` k; back on the route `maze_route` k
    dead end    the arm reaches its end (within maze.end_tol_m) -> `dead_end` k (a wall: he has to come back)
    the goal    the arm reaches the route's end                 -> `goal`: the reward, the trial's outcome
    time limit  response_timeout_sec                            -> `response_timeout` (no reward)

Each trial's sidecar has `maze` (the layout: settings, seed, route and dead ends, as drawn) and `maze_result`
(reached the goal, the time from the go, dead ends entered and reached, path length, the farthest point
along the route). It only watches and reports; the motion is the admittance's.

Parameters: the layout (maze.turns, forks, corner_radius_m, cell_m, branch_cells, seed) and end_tol_m are
live, from the next trial; the area (maze.left_m, right_m, depth_m) is per-run (checked at start-up).
"""
from __future__ import annotations

import time
from typing import Callable, Optional

import numpy as np
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers import maze_gen
from sinthlab_bringup.helpers.node_utils import get_required_param

RATE_HZ = 100.0


class MazeMonitor:
    def __init__(self, node: rclpyNode, admittance, mark: Callable[[str, object], None]) -> None:
        if admittance.maze() is None:
            raise ValueError("the maze needs free_move.rail_axis: maze (helpers/maze_gen.py)")
        self._node, self._adm, self._mark = node, admittance, mark
        self._on_goal: Optional[Callable[[], None]] = None
        self.reload()
        m = admittance.maze()
        node.get_logger().info(f"Maze: {admittance.maze_summary()}; goal at "
                               f"{np.round(m.node_xy[1] * 100, 1).tolist()} cm from the start (right, up).")
        node.create_timer(1.0 / RATE_HZ, self._tick)

    def reload(self) -> None:
        """The live settings (the layout is the admittance's: it regenerates at the same boundary)."""
        self._end_tol = float(get_required_param(self._node, "maze.end_tol_m"))

    def check_live(self, name: str, value, context: dict) -> Optional[str]:
        """ExperimentControl validator: a change to the layout, or to the tolerance, must still make a maze whose goal
        and dead ends count only once the arm has moved (helpers/maze_gen.settings_problem)."""
        if name not in maze_gen.LAYOUT and name != "maze.end_tol_m":
            return None
        over = {k: v for k, v in context.items() if k in maze_gen.LAYOUT or k == "maze.end_tol_m"}
        over[name] = value
        return self._adm.maze_problem(over)

    def layout(self) -> dict:
        """For the trial's sidecar (`maze`): the layout this trial runs on."""
        return self._adm.maze().record()

    # ------------------------------------------------------------------ the trial
    def start(self, on_goal: Callable[[], None]) -> None:
        """At the go cue: watch until the arm reaches the goal."""
        m = self._adm.maze()
        self._maze = m
        self._on_goal = on_goal
        self._t0 = time.monotonic()
        self._path = 0                     # 0 = the route, k = dead end k
        self._entry = 0.0                  # how far along the current path [m] the arm came on to it
        self._at_end = False               # at the end of the dead end it is on (marked once per visit)
        self._entered, self._reached = [], []
        self._prev: Optional[np.ndarray] = None
        self._travel = 0.0
        self._farthest = 0.0
        self._t_goal = None

    def stop(self) -> None:
        self._on_goal = None

    def watching(self) -> bool:
        """Between the go cue and the outcome."""
        return self._on_goal is not None

    def result(self) -> dict:
        return {"goal": self._t_goal is not None, "t_goal_s": self._t_goal, "branches_entered": list(self._entered),
                "dead_ends_reached": list(self._reached), "path_m": round(self._travel, 4),
                "route_len_m": round(self._maze.route_len_m, 4), "farthest_route_m": round(self._farthest, 4)}

    def _reached_at(self, length: float, entry: float) -> float:
        """How far along a path [m] its end counts as reached: end_tol_m short of it, never within MIN_TRAVEL_M of
        `entry`, where along it the arm came on (a dead end with a radius can be entered by its arc at 0 or by the
        T's bar part way along; the settings are checked for both, this guards a race past the check)."""
        return max(length - self._end_tol, min(entry + maze_gen.MIN_TRAVEL_M, length))

    def _tick(self) -> None:
        if self._on_goal is None:
            return
        pos = self._adm.maze_position()
        p = self._adm.rest_offset_from_anchor()
        if pos is None or p is None:
            return
        if self._prev is not None:
            self._travel += float(np.linalg.norm((p - self._prev)[1:3]))
        self._prev = p.copy()
        path, s = pos
        if path != self._path:
            left, self._path, self._at_end = self._path, path, False
            self._entry = s                             # where along the new path it came on
            if path > 0:
                self._entered.append(path)
                self._mark("maze_branch", path)
            else:
                self._mark("maze_route", left)          # back on the route, out of dead end `left`
        if path > 0:
            if not self._at_end and s >= self._reached_at(self._maze.branch_len_m[path - 1], self._entry):
                self._at_end = True                   # once per visit
                self._reached.append(path)
                self._mark("dead_end", path)
            return
        self._farthest = max(self._farthest, s)
        if s >= self._reached_at(self._maze.route_len_m, 0.0):
            self._t_goal = round(time.monotonic() - self._t0, 3)
            on_goal, self._on_goal = self._on_goal, None
            self._node.get_logger().info(f"Maze: goal reached in {self._t_goal:g} s "
                                         f"({len(self._entered)} dead end(s) entered).")
            on_goal()

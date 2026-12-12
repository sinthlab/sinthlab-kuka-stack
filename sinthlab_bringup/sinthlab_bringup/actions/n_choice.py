#!/usr/bin/env python3
"""N-choice with depleting rewards, on an asterisk of rails (the N-Choice task).

The arm is held to an asterisk of straight rails from the start, in the plane facing the monkey
(free_move.rail_axis rays; free_move.ray_layout rails, 2-8, evenly spaced; free_move.ray_length_m;
free_move.ray_rotated turns them by 180/n deg; helpers/rail_shapes.py). ONE CHOICE
PER TRIAL: at the go cue the whole ring lights (no cue: nothing says which direction is best), and the
trial ends when the arm reaches the end of a ray (within n_choice.end_tol_m). That direction pays with its
current probability; then it depletes and the others recover (helpers/bandit_schedule.py).

Events: `choice` (rewarded) or `choice_unrewarded`, each with the chosen direction.
The orchestrator confirms both outcomes with the same tone. Each trial's sidecar has `n_choice`: every direction's
probability before the choice. No choice within response_timeout_sec ends the trial too (no reward).

It only watches and reports: the motion is the admittance's.

Parameters (all live, from the next trial; the asterisk itself is per-run, except free_move.ray_rotated, which is
live: turning it gives new directions, so their probabilities start again as at the run's start, n_choice.start):
    n_choice.end_tol_m   float  this close to a ray's end counts as choosing it [m]
    n_choice.p_max       float  the highest probability a direction recovers to
    n_choice.p_min       float  the lowest it depletes to
    n_choice.deplete     float  0-1: how much of the way to p_min the chosen direction falls
    n_choice.recover     float  0-1: how much of the way to p_max every other direction rises
    n_choice.start       str    full (every direction at p_max) | random (between p_min and p_max);
                                read at the run's start
"""
from __future__ import annotations

from typing import Callable, Optional

from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers import rail_shapes
from sinthlab_bringup.helpers.bandit_schedule import DepletingBandit
from sinthlab_bringup.helpers.node_utils import get_required_param

RATE_HZ = 50.0


class NChoiceMonitor:
    def __init__(self, node: rclpyNode, admittance, *, param_prefix: str = "n_choice") -> None:
        self._node = node
        self._adm = admittance
        self._p = param_prefix + "."
        self._degs, self._length = admittance.rays()
        if not self._degs:
            raise ValueError("the N-choice task needs free_move.rail_axis: rays (an asterisk of rails)")
        self._on_choice: Optional[Callable[[str, bool], None]] = None
        self._start = str(get_required_param(node, self._p + "start")).strip().lower()   # read at the run's start
        self._new_bandit()
        self.reload()
        node.create_timer(1.0 / RATE_HZ, self._tick)

    def _new_bandit(self) -> None:
        """Every direction of the asterisk in force, at its starting probability (n_choice.start)."""
        n, p = self._node, self._p
        self.names = [rail_shapes.direction_name(a) for a in self._degs]
        self._bandit = DepletingBandit(self.names, float(get_required_param(n, p + "p_max")),
                                       float(get_required_param(n, p + "p_min")),
                                       float(get_required_param(n, p + "deplete")),
                                       float(get_required_param(n, p + "recover")), self._start)

    def reload(self) -> None:
        n, p = self._node, self._p
        degs, _ = self._adm.rays()          # the admittance reloads first: free_move.ray_rotated may have turned them
        if degs != self._degs:
            self._degs = degs
            self._new_bandit()
            n.get_logger().info("N-choice: the rails turned (free_move.ray_rotated); every direction's reward "
                                f"probability starts again ({self._start}).")
        self._end_tol = float(get_required_param(n, p + "end_tol_m"))
        self._bandit.configure(float(get_required_param(n, p + "p_max")), float(get_required_param(n, p + "p_min")),
                               float(get_required_param(n, p + "deplete")), float(get_required_param(n, p + "recover")))
        b = self._bandit
        n.get_logger().info(
            f"N-choice: {len(self.names)} directions ({', '.join(self.names)}), {self._length * 100:.0f} cm rails; "
            f"probabilities {b.p_min:g}-{b.p_max:g}, the chosen one depletes {b.deplete:g}, the others recover "
            f"{b.recover:g} per choice.")

    def check_live(self, name: str, value, context: dict) -> Optional[str]:
        """ExperimentControl validator: p_min may not exceed p_max. The other bound comes from `context`,
        else from the node's parameter (it holds a change accepted for the next trial), never from the
        bandit, which only takes changes at the next trial. live_params.check_value runs the same check
        first for the default prefix (n_choice.); this one covers any param_prefix."""
        lo_name, hi_name = self._p + "p_min", self._p + "p_max"
        if name not in (lo_name, hi_name):
            return None

        def get(n):
            if n == name:
                return value
            return context[n] if n in context else get_required_param(self._node, n)
        lo, hi = float(get(lo_name)), float(get(hi_name))
        return None if 0 <= lo <= hi <= 1 else f"{lo_name} ({lo:g}) must not exceed {hi_name} ({hi:g}), both 0-1"

    def state(self) -> dict:
        """For the trial's sidecar (`n_choice`): every direction's probability before the choice."""
        return {"p": self._bandit.probabilities(), "best": self._bandit.best(), "choices": self._bandit.choices}

    def start(self, on_choice: Callable[[str, bool], None]) -> None:
        """At the go cue: watch until the arm reaches a ray's end, then call on_choice(direction, rewarded)."""
        self._on_choice = on_choice

    def stop(self) -> None:
        self._on_choice = None

    def _tick(self) -> None:
        if self._on_choice is None:
            return
        pos = self._adm.ray_position()
        if pos is None:
            return
        i, t = pos
        if t < self._length - self._end_tol:
            return
        name = self.names[i]
        p = self._bandit.probabilities()[name]
        rewarded = self._bandit.choose(name)
        on_choice, self._on_choice = self._on_choice, None
        self._node.get_logger().info(f"N-choice: {name} (p = {p:.2f}) -- " + ("reward." if rewarded else "no reward."))
        on_choice(name, rewarded)

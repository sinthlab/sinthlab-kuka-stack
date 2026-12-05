#!/usr/bin/env python3
"""Chained Reaches: two cued reaches per trial, linked at a right angle (design and modes: helpers/chain_reach.py).

On the free-move node with free_move.rail_axis chain: the plane facing the monkey, in the box, and -- in the felt
modes -- on this trial's L or T track, which this action builds at the trial's pick and hands to the admittance
(AdmittanceMoveAction.set_track). The trial:

    pick        at the end of the quiet window: the pair (first, second) from the schedule; `target` first-second
    go cue      the first direction's quarter lights with it
    corner      leg 1 done (felt: CUE2_LEAD_M before the corner's junction; free: chain.leg_m from the start, inside
                chain.cone_deg of the first direction) -> on_corner(second): `corner`, the second quarter lights
    wrong_end   felt T, can correct: the other arm's end, reached -> on_wrong_end(side); the trial goes on
    outcome     the goal -> on_outcome(True, second): `reach`, the reward. Felt T, one choice: the other arm's end;
                free: a leg outside its cone -> on_outcome(False, where it went): `reach_wrong`. No outcome within
                response_timeout_sec is the orchestrator's `response_timeout`, as in every task.

Each trial's sidecar has `chain` (the pair, its block, the mode, the leg, the felt track's lengths) and
`chain_result` (the corner reached, each leg's direction and error in Free, wrong ends, times from the go). It
only watches and reports; the motion is the admittance's.

Parameters (chain.*, all live from the next trial; the box is per-run): config/chained_reach.yaml.
"""
from __future__ import annotations

import random
import time
from typing import Callable, List, Optional

from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers import chain_reach as cr
from sinthlab_bringup.helpers.free_reach import QUARTER, frontal
from sinthlab_bringup.helpers.node_utils import get_required_param

RATE_HZ = 100.0


class ChainReachMonitor:
    def __init__(self, node: rclpyNode, admittance, *, rng: Optional[random.Random] = None) -> None:
        if admittance.shape() != "chain" or admittance.box() is None:
            raise ValueError("Chained Reaches needs free_move.rail_axis: chain (the plane facing the monkey, in the box)")
        self._node, self._adm = node, admittance
        self._settings = self._read()
        problem = cr.settings_problem(self._settings) or cr.box_problem(self._settings, *admittance.box())
        if problem:
            raise ValueError(f"Chained Reaches: {problem}")
        self._schedule = cr.ChainSchedule(self._settings, rng)
        self.plan: Optional[cr.ChainPlan] = None
        self._maze = None
        self._judge: Optional[cr.ChainJudge] = None
        self._callbacks = None
        self._times = {}
        self.reload()
        node.create_timer(1.0 / RATE_HZ, self._tick)

    # ------------------------------------------------------------------ parameters
    def _read(self, override: Optional[dict] = None) -> cr.ChainSettings:
        over = override or {}
        return cr.settings_from(lambda n: over[n] if n in over else get_required_param(self._node, n))

    def reload(self) -> None:
        s = self._read()
        problem = cr.settings_problem(s) or cr.box_problem(s, *self._adm.box())
        if problem:          # a live change is checked before it is accepted (check_live); this guards a race
            self._node.get_logger().error(f"Chained Reaches: {problem}; keeping the previous settings.")
        else:
            self._settings = s
        self._schedule.configure(self._settings)
        s = self._settings
        self._node.get_logger().info(
            f"Chained Reaches: {s.mode}, legs of {s.leg_m * 100:g} cm, first {', '.join(s.first)}"
            + (f", corners of {s.corner_radius_m * 100:g} cm radius" if s.felt() else f", cone {s.cone_deg:g} deg")
            + ".")

    def check_live(self, name: str, value, context: dict) -> Optional[str]:
        """ExperimentControl validator: the settings must make sense together and fit the box."""
        if name not in cr.PARAMS:
            return None
        s = self._read({**{k: v for k, v in context.items() if k in cr.PARAMS}, name: value})
        return cr.settings_problem(s) or cr.box_problem(s, *self._adm.box())

    # ------------------------------------------------------------------ the trial
    def pick(self) -> cr.ChainPlan:
        """This trial's pair, drawn at the end of the quiet window; in a felt mode its track goes to the admittance
        now, before the arm may move."""
        self.plan = self._schedule.next()
        self._maze = cr.track_for(self.plan, self._settings) if self._settings.felt() else None
        self._adm.set_track(self._maze)
        return self.plan

    def record(self) -> dict:
        """For the trial's sidecar (`chain`)."""
        s = self._settings
        out = {**self.plan.record(), "mode": s.mode, "leg_m": s.leg_m}
        if self._maze is not None:
            out.update(corner_radius_m=s.corner_radius_m, end_tol_m=s.end_tol_m, **cr.track_record(self._maze))
        else:
            out["cone_deg"] = s.cone_deg
        return out

    def target(self) -> str:
        return self.plan.name()

    def first_quarters(self) -> List[int]:
        return [QUARTER[self.plan.first]]

    def second_quarters(self) -> List[int]:
        return [QUARTER[self.plan.second]]

    def past_corner(self) -> bool:
        """The second cue is lit (this trial's leg 1 is done)."""
        return self._judge is not None and self._judge.leg == 2

    def start(self, on_corner: Callable[[str], None], on_wrong_end: Callable[[str], None],
              on_outcome: Callable[[bool, str], None]) -> None:
        """At the go cue (armed): watch both legs."""
        self._judge = cr.ChainJudge(self.plan, self._settings, self._maze)
        self._callbacks = (on_corner, on_wrong_end, on_outcome)
        self._t0 = time.monotonic()
        self._times = {"t_corner_s": None, "t_end_s": None}

    def stop(self) -> None:
        self._callbacks = None

    def result(self) -> dict:
        return {**(self._judge.result() if self._judge else {}), **self._times}

    # ------------------------------------------------------------------ the loop
    def _tick(self) -> None:
        if self._callbacks is None or self._judge is None:
            return
        if self._maze is not None:
            pos = self._adm.maze_position()
            if pos is None:
                return
            events = self._judge.felt(*pos)
        else:
            p = self._adm.rest_offset_from_anchor()
            if p is None:
                return
            events = self._judge.free(frontal(p))
        for token, arg in events:
            if self._callbacks is None:
                return
            on_corner, on_wrong_end, on_outcome = self._callbacks
            t = round(time.monotonic() - self._t0, 3)
            if token == "corner":
                self._times["t_corner_s"] = t
                self._node.get_logger().info(f"Chained Reaches: at the corner; now {arg}.")
                on_corner(arg)
            elif token == "wrong_end":
                on_wrong_end(arg)
            else:
                self._times["t_end_s"] = t
                self._callbacks = None
                ok = token == "reach"
                self._node.get_logger().info(
                    f"Chained Reaches: {self.plan.name()} " + ("done -- reward." if ok else f"went {arg} -- no reward."))
                on_outcome(ok, arg)

#!/usr/bin/env python3
"""Foraging: search a felt arena for hidden reward zones (design: robot tasks doc, section 2.2).

ONE ENVIRONMENT PER SESSION. The arena (free_move.box, its shape free_move.box.shape) and today's zones
(helpers/forage.py: forage.n_zones of forage.zone_radius_m, placed from the seed) are fixed at start-up
and the same on every trial. Each trial starts at the start pose, near the arena's centre:

    go cue -> he searches: the admittance, free in the plane facing him (free_move.rail_axis frontal) or in
              3-D (none), inside the arena's felt walls
    a zone   his hand stays in a zone he has not emptied this trial for forage.dwell_sec -> `zone` (its
             index; the reward pulse, the reward tone, and the reward cue -- the whole ring white -- for
             REWARD_FLASH_SEC). Entering an emptied zone -> `zone_revisit`; entering any zone `zone_enter`.
             The tone and the white ring follow the reward itself: with reward_pulse.enabled false (or after
             Stop) the zone is still marked and counted, with no reward cue. The tone starts with the zone's
             pulse (ExperimentControl.set_reward_tone): when the previous zone's reward delays the pulse, the tone waits too.
             The white ring waits for the pulse too: it lights on the first tick at or after the moment the
             zone's pulse is sent (the reward's delay_ms), so it never comes before the juice.
    all found -> `forage_done`, once the last zone's pulse has gone (a queued reward is waited for); the
             reward cue stays until the hand lets go, as at any trial's end (only if the last zone paid:
             last_paid())
    time limit (forage.time_limit_sec) -> `response_timeout`, the zones found so far having paid
    probe trial -> no cue and no rewards; it ends after forage.probe_sec -> `probe_end`

THE WARM-ZONE CUE. While his hand is within the trial's warm radius of a zone he has not emptied, the ring
shows ring_cue.colours.warm, dimmed to the trial's brightness (helpers/forage.warm_state): events
`warm_on` / `warm_off`. A reward flash takes the ring for its second, then the cue resumes.

Each trial's sidecar has `forage` (seed, arena, zones, warm radius and brightness, probe, dwell) and
`forage_result` (zones in the order found, the time each paid from the go, revisits, path length, time with
the cue on). It watches, reports and drives the ring; the motion is the admittance's.

Parameters: the arena, the zones and the seed are per-run (the environment is the session's); the dwell,
warm.* and probe.* are live, from the next trial. See config/forage.yaml.
"""
from __future__ import annotations

import random
import time
from typing import Callable, List, Optional

import numpy as np
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers import forage as fg
from sinthlab_bringup.helpers.node_utils import get_launch_param, get_required_param
from sinthlab_bringup.helpers.standard_cues import REWARD_FLASH_SEC   # a zone's reward cue, then back to the warm cue
from sinthlab_bringup.helpers.task_settings import TaskSettings

RATE_HZ = 100.0
ALL = [0, 1, 2, 3]
LIVE = ("forage.time_limit_sec", "forage.dwell_sec", "forage.probe_sec", "warm.mode", "warm.start_factor", "warm.shrink_trials",
        "warm.fade_trials", "probe.probability", "probe.after_trial")


def _keep_environment(new: fg.ForageSettings, old: fg.ForageSettings) -> None:
    """The live settings change from the next trial; today's environment (the zones) stays for the run."""
    new.seed, new.n_zones, new.zone_radius_m = old.seed, old.n_zones, old.zone_radius_m


class ForageMonitor:
    def __init__(self, node: rclpyNode, admittance, ring, mark: Callable[[str, object], Optional[dict]]) -> None:
        """`mark` is TrialRecorder.mark: it returns the reward a `zone` scheduled, or None."""
        if admittance.shape() not in fg.SPACES or admittance.box() is None:
            raise ValueError("Foraging needs free_move.rail_axis frontal or none, inside the box (the arena)")
        self._node, self._adm, self._ring, self._mark = node, admittance, ring, mark
        self._live = TaskSettings("Foraging", LIVE, self._read, fg.settings_problem, lambda n: get_required_param(node, n),
                                  node.get_logger().error, carry=_keep_environment)
        subject = str(get_launch_param(node, "subject", "") or "")
        self.seed = self._s.seed or fg.day_seed(subject)
        self.zones = fg.zones_for(self._s, self.seed)        # raises with the reason if they do not fit
        self._rng = random.Random(self.seed + 1)               # the probe draws: the same every run of a day
        self.plan: Optional[fg.TrialPlan] = None
        self._on_zone = self._on_done = None
        node.get_logger().info(
            f"Foraging: today's environment, seed {self.seed}{' (from the date and the monkey)' if not self._s.seed else ''}: "
            f"a {self._s.shape} arena {'in the plane facing him' if self._s.space == 'frontal' else 'in 3-D'}, "
            f"{len(self.zones)} zone(s) of {self._s.zone_radius_m * 100:g} cm at "
            + "; ".join(str(np.round(z * 100, 1).tolist()) for z in self.zones) + " cm from the start.")
        node.create_timer(1.0 / RATE_HZ, self._tick)

    # ------------------------------------------------------------------ parameters
    @property
    def _s(self) -> fg.ForageSettings:
        return self._live.now

    def _read(self, get) -> fg.ForageSettings:
        s = fg.settings_from(lambda n: get(n) if not n.startswith("free_move.box.") or n == "free_move.box.shape"
                             else 0.0)
        lo, hi = self._adm.box()                               # the box as the admittance holds it (any preset)
        s.lo, s.hi = [float(v) for v in lo], [float(v) for v in hi]
        s.shape = self._adm.box_shape()
        return s

    def reload(self) -> None:
        """The live settings (dwell, warm cue, probes), from the next trial. The environment stays."""
        self._live.reload()

    def check_live(self, name: str, value, context: dict) -> Optional[str]:
        return self._live.check(name, value, context)

    def settings(self) -> fg.ForageSettings:
        return self._s

    # ------------------------------------------------------------------ the trial
    def pick(self, trial: int) -> fg.TrialPlan:
        self.plan = fg.plan_trial(self._s, trial, self.seed, self.zones, self._rng)
        return self.plan

    def start(self, on_zone: Callable[[int], None], on_done: Callable[[str], None]) -> None:
        """At the go cue (armed): watch the search."""
        if self.plan is None:
            self.pick(1)
        now = time.monotonic()
        self._on_zone, self._on_done = on_zone, on_done
        self._tracker = fg.ZoneTracker(self._s, self.plan)
        self._t0, self._prev, self._path = now, None, 0.0
        self._warm, self._warm_since, self._warm_total = False, None, 0.0
        self._flash_until = 0.0
        self._flashes: List[float] = []          # the paid zones' white rings still to show, each due when its pulse goes
        self._pulse_at = 0.0                     # when the latest paid zone's pulse goes (now, or later if queued)
        self._t_zone = {}
        self._paid = []

    def stop(self) -> None:
        self._on_zone = self._on_done = None
        self.plan = None

    def result(self) -> dict:
        t = self._tracker
        warm = self._warm_total + ((time.monotonic() - self._warm_since) if self._warm and self._warm_since else 0.0)
        return {"found": list(t.found), "n_found": len(t.found), "paid": list(self._paid), "n_zones": len(t.plan.zones),
                "t_zone_s": [self._t_zone.get(i) for i in t.found], "revisits": t.revisits,
                "path_m": round(self._path, 4), "warm_on_s": round(warm, 3)}

    def all_found(self) -> bool:
        """Whether every zone has been found this trial (while the last zone's queued pulse is still awaited)."""
        t = getattr(self, "_tracker", None)
        return bool(self._on_done is not None and t is not None and t.done())

    def last_paid(self) -> bool:
        """Whether the last zone found this trial sent the reward (the final zone's reward cue at the trial's end)."""
        t = getattr(self, "_tracker", None)
        return bool(t is not None and t.found and t.found[-1] in self._paid)

    # ------------------------------------------------------------------ the loop
    def _end_warm(self, now: float) -> None:
        """The warm cue gives way to the reward cue (its time so far counted; no warm_off mark)."""
        if self._warm and self._warm_since is not None:
            self._warm_total += now - self._warm_since
        self._warm, self._warm_since = False, None

    def _set_warm(self, on: bool, now: float) -> None:
        if on == self._warm:
            return
        self._warm = on
        if on:
            self._warm_since = now
            self._ring.show("warm", ALL, scale=self.plan.warm_brightness)
        else:
            if self._warm_since is not None:
                self._warm_total += now - self._warm_since
            self._warm_since = None
            self._ring.show("off")
        self._mark("warm_on" if on else "warm_off", None)

    def _tick(self) -> None:
        if self._on_done is None or self.plan is None:
            return
        p = self._adm.rest_offset_from_anchor()
        if p is None:
            return
        now = time.monotonic()
        dims = list(fg.dims_for(self._s.space))
        if self._prev is not None:
            self._path += float(np.linalg.norm((p - self._prev)[dims]))
        self._prev = p.copy()
        for ev, i in self._tracker.step(p, now):
            if ev == "zone":
                self._t_zone[i] = round(now - self._t0, 3)
                reward = self._mark("zone", i)                   # the reward pulse (a reward event), if it pays
                if reward is None:                               # no reward: no reward cue; the warm cue goes on
                    continue
                self._paid.append(i)
                # Its pulse, and the tone with it, go now, or later when the previous zone's reward holds the queue.
                self._pulse_at = now + float(reward.get("delay_ms") or 0.0) / 1000.0
                if self._on_zone is not None:
                    self._on_zone(i)
                if not self._tracker.done():
                    self._flashes.append(self._pulse_at)         # the white ring with the pulse, never before
            else:
                self._mark("zone_revisit" if ev == "revisit" else "zone_enter", i)
        due = [t for t in self._flashes if now >= t]
        if due:                                                  # each pulse lights the ring for 1 s from it
            self._flashes = [t for t in self._flashes if now < t]
            self._flash_until = max(due) + REWARD_FLASH_SEC
            self._end_warm(now)                                  # the reward cue takes the ring
            self._ring.reward()
        if self._tracker.done():
            if self.last_paid() and now < self._pulse_at:
                return                       # the last zone's pulse is still queued: the trial ends when it goes
            self._end_warm(now)
            on_done, self._on_done = self._on_done, None
            self._node.get_logger().info(f"Foraging: every zone found ({self._t_zone}).")
            on_done("forage_done")
            return
        if self.plan.probe and now - self._t0 >= self._s.probe_sec:
            on_done, self._on_done = self._on_done, None
            on_done("probe_end")
            return
        if now >= self._flash_until:
            if self._flash_until and self._ring.state() == "reward":
                self._ring.show("off")                           # the flash is over
                self._flash_until = 0.0
            self._set_warm(self._tracker.warm(p), now)

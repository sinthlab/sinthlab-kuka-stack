#!/usr/bin/env python3
"""Has the arm come to rest? From its measured joints alone (no ROS).

A park move ends when its COMMANDED joints reach the park; under Cartesian impedance the measured arm is still on its
way then. On the rig (2026-12-15) a run stopped right after a move ended 1.0 to 1.9 deg from the park, and 0.5 deg after
about 5 s there. The SmartPad's "Motion Paused, One or more robots are not on the planned path" followed only the runs
that ended 1.25 and 1.94 deg away, so a run that ends waits for the arm first (actions/still_wait.py).

Still: no measured joint has moved by more than STILL_DEG over the last WINDOW_SEC. How far from the park the arm
comes to rest does not matter: the impedance spring leaves a sag.
"""
from __future__ import annotations

from collections import deque
from typing import Optional, Sequence

import numpy as np

WINDOW_SEC = 0.5        # the arm must stay within STILL_DEG this long
STILL_DEG = 0.05        # the largest change of any joint over that time
LIMIT_SEC = 5.0         # end the wait anyway: the launch must still end if the arm never settles
NO_STATE_SEC = 1.0      # no robot state for this long: nothing to wait for (the driver is gone, or not up yet)


class StillWatch:
    """add() every measured joint position [rad], then verdict(): None while waiting, else "still", "limit" or
    "no_state". Times are seconds on one clock."""

    def __init__(self, t0: float) -> None:
        self._t0 = self._last = t0
        self._first: Optional[np.ndarray] = None
        self._q: deque = deque()        # (t, q [deg]), back to the newest sample at least WINDOW_SEC old

    def add(self, t: float, q_rad: Sequence[float]) -> None:
        q = np.degrees(np.asarray(q_rad, dtype=float))
        if not np.isfinite(q).all():
            return
        if self._first is None:
            self._first = q
        self._last = t
        self._q.append((t, q))
        while len(self._q) > 1 and t - self._q[1][0] >= WINDOW_SEC:
            self._q.popleft()

    def moved_deg(self) -> float:
        """How far the arm has moved since the first sample (the joint that moved most)."""
        return float(np.abs(self._q[-1][1] - self._first).max()) if self._q else 0.0

    def verdict(self, now: float) -> Optional[str]:
        if now - self._last >= NO_STATE_SEC:
            return "no_state"
        if self._q and self._q[-1][0] - self._q[0][0] >= WINDOW_SEC:
            q = np.array([s[1] for s in self._q])
            if float((q.max(axis=0) - q.min(axis=0)).max()) <= STILL_DEG:
                return "still"
        return "limit" if now - self._t0 >= LIMIT_SEC else None

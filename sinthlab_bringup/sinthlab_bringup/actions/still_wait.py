#!/usr/bin/env python3
"""Wait at the park until the measured arm is still, before a run ends (helpers/still_watch.py says why and when).

ExperimentControl starts it when no further trial follows (Stop, the end of a standalone calibration); between trials
and on Pause nothing waits. It listens to lbr_state only while it waits. A time limit, or no robot state, ends the wait
too, with a warning, so a launch can always end.
"""
from __future__ import annotations

import time
from typing import Callable, Optional

from lbr_fri_idl.msg import LBRState
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers.still_watch import LIMIT_SEC, StillWatch

_CHECK_SEC = 0.05


class StillWait:
    def __init__(self, node: rclpyNode) -> None:
        self._node = node
        self._watch: Optional[StillWatch] = None
        self._sub = self._timer = self._then = None

    def start(self, then: Callable[[], None]) -> None:
        """Call `then` once the arm is still, or after the time limit. Ignored while already waiting."""
        if self._watch is not None:
            return
        self._then = then
        self._t0 = time.monotonic()
        self._watch = StillWatch(self._t0)
        self._sub = self._node.create_subscription(LBRState, "lbr_state", self._on_state, 1)
        self._timer = self._node.create_timer(_CHECK_SEC, self._check)

    def _on_state(self, msg) -> None:
        if self._watch is not None:
            self._watch.add(time.monotonic(), msg.measured_joint_position)

    def _check(self) -> None:
        watch = self._watch
        if watch is None:
            return
        now = time.monotonic()
        verdict = watch.verdict(now)
        if verdict is None:
            return
        self._node.destroy_timer(self._timer)
        self._node.destroy_subscription(self._sub)
        then, self._watch, self._sub, self._timer, self._then = self._then, None, None, None, None
        log = self._node.get_logger()
        moved = f"it moved {watch.moved_deg():.2f} deg meanwhile"
        if verdict == "still":
            log.info(f"The arm is still at the park after {now - self._t0:.1f} s ({moved}).")
        elif verdict == "limit":
            log.warn(f"The arm is still moving at the park after {LIMIT_SEC:g} s ({moved}): ending the run anyway.")
        else:
            log.warn("No robot state while waiting for the arm to be still at the park: ending the run anyway.")
        then()

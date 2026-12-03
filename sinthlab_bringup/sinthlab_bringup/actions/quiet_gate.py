#!/usr/bin/env python3
"""The quiet window, guarded: the apple must be left alone until the go cue.

Every experiment waits `quiet_window_sec` at the start before its go cue. The resting references are
taken then -- the pull baseline, the resting pose and force, where a fixture anchors -- so a hand on
the apple during that window corrupts the trial that follows. This is that wait, plus a check: if the
apple is MOVED or PUSHED during it, the trial is broken off (on_broken). The orchestrator ends it
without reward, parks, and adds a penalty wait (quiet_gate.penalty_sec) before the next trial -- shaping
"wait for the go cue". The trial records event `early_touch` with what broke the window.

Both checks are against the first BASELINE_SEC of the window, so each pose's resting sag and resting
force do not count:
  * movement of the end effector  > quiet_gate.move_m
  * change in the hand force      > quiet_gate.force_n   (from the joint torques, helpers/hand_force.py)
Calibrated on untouched quiet windows (recordings 23 and 26 Oct): the arm still settles by up to
16 mm on Uniform 100 (7 mm on 400) and the force reading wanders by up to 3.2 N, while a hand pulling
early moved it 74 mm with 31 N. Hence 3 cm and 5 N; a very light touch can pass unnoticed.

THE GUARD NEEDS READINGS. Enabled, the window ends only after quiet_window_sec of continuous guarded readings:
fresh (received within STALE_SEC), new (another cabinet time stamp than the last one used, so a cached state
republished is not a reading) and valid (finite joints and torques; helpers/hand_force.HandForce.measure). A gap
longer than MAX_GAP_SEC restarts the window's clock against the same resting reference (a gap inside the first
BASELINE_SEC fixes the reference from the readings before it), so a window nobody could watch is never passed as
quiet. After STALL_SEC without a reading, or after MAX_RESTARTS restarts without a steady run of readings, the gate
reports it (on_state_wait(why); on_state_wait(None) once readings have been steady for min(STALL_SEC, the window))
and keeps waiting: Stop and Pause end it as any quiet window. Not reported once the window is over and only
waiting for the go (continue_until_go). record_state_wait(node) is the orchestrators' on_state_wait.

quiet_gate.enabled false = a plain timed wait, as before. All quiet_gate.* settings are live.
Same start() / stop() / active() / set_duration() shape as WaitAction, which it replaces.
"""
from __future__ import annotations

import time
from typing import Callable, Optional

import numpy as np
import optas
from lbr_fri_idl.msg import LBRState
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers.hand_force import HandForce, reading_stamp
from sinthlab_bringup.helpers.node_utils import get_launch_param, get_required_param

BASELINE_SEC = 0.2      # the window's first stretch, averaged as the resting reference
STALE_SEC = 0.1         # a robot state received longer ago than this is not a reading of now (state: every 10 ms)
MAX_GAP_SEC = 0.15      # guarded readings at most this far apart; a longer gap restarts the window's clock
STALL_SEC = 1.0         # this long without a guarded reading: on_state_wait
MAX_RESTARTS = 3        # ...or this many restarts of the window's clock without a steady run (sparse readings)
JACOBIAN_DAMPING = 0.1  # as Free Move: steady at every start pose


def record_state_wait(node) -> Callable[[Optional[str]], None]:
    """An orchestrator's on_state_wait: the trial records quiet_state_wait (why) when the window stalls for want of
    robot state and quiet_state_ok when readings are steady again; the dashboard shows them as phases. The gate
    logs it; this only records it (node.recorder, looked up when it happens)."""
    def mark(why: Optional[str]) -> None:
        if why is None:
            node.recorder.mark("quiet_state_ok")
        else:
            node.recorder.mark("quiet_state_wait", why)
    return mark


class QuietGate:
    def __init__(self, node: rclpyNode, *, on_complete: Callable[[], None],
                 on_broken: Callable[[str], None], name: str = "quiet_window",
                 on_state_wait: Optional[Callable[[Optional[str]], None]] = None) -> None:
        self._node = node
        self._on_complete, self._on_broken = on_complete, on_broken
        self._on_state_wait = on_state_wait
        self._name = name
        robot_description = str(get_launch_param(node, "robot_description", ""))
        self._fk = optas.RobotModel(urdf_string=robot_description).get_global_link_transform_function(
            "lbr_link_ee", numpy_output=True)
        self._hand = HandForce(robot_description, "lbr_link_ee", JACOBIAN_DAMPING)
        self._duration = float(get_required_param(node, "quiet_window_sec"))
        self.reload()
        self._msg: Optional[LBRState] = None
        self._msg_t = 0.0                  # when it arrived (time.monotonic())
        self._msg_seq = self._used_seq = 0  # messages received / the last one a step used
        self._used_stamp = None            # the cabinet time stamp of the last reading used (helpers/hand_force)
        self._active = False
        node.create_subscription(LBRState, "lbr_state", self._on_state, 1)
        self._timer = node.create_timer(0.02, self._step)

    def reload(self) -> None:
        """Re-read quiet_gate.* (live: from the next trial)."""
        n = self._node
        self._enabled = bool(get_required_param(n, "quiet_gate.enabled"))
        self._force_n = float(get_required_param(n, "quiet_gate.force_n"))
        self._move_m = float(get_required_param(n, "quiet_gate.move_m"))

    def duration_sec(self) -> float:
        return self._duration

    def set_duration(self, duration_sec: float) -> None:
        """Change the window for its NEXT start() (live: quiet_window_sec)."""
        self._duration = float(duration_sec)

    def start(self) -> None:
        self._t0 = time.monotonic()
        self._base_p, self._base_f = [], []
        self._p0 = self._f0 = None
        self._covered_since = self._last_valid = None   # the current run of guarded readings
        self._stalled = False
        self._restarts = 0                              # clock restarts since the last steady run
        self._used_seq = self._msg_seq                  # a reading from before the window does not count...
        if self._msg is not None:                       # ...nor the same one republished in it
            self._used_stamp = reading_stamp(self._msg)
        self._active = True
        self._waiting_for_go = False
        self._node.get_logger().info(
            f"Quiet window: {self._duration:.2f} s" + (
                f", broken off if the apple moves > {self._move_m * 100:.1f} cm or is pushed > {self._force_n:g} N"
                if self._enabled else " (not guarded)"))

    def continue_until_go(self) -> None:
        """Keep the same quiet-window baseline while the target is visible."""
        self._waiting_for_go = True
        self._active = True

    def active(self) -> bool:
        return self._active

    def stop(self) -> None:
        self._active = False

    def _on_state(self, msg: LBRState) -> None:
        self._msg = msg
        self._msg_t = time.monotonic()
        self._msg_seq += 1

    def _sample(self, now: float):
        """(position, hand force) from a fresh, new, valid robot state; else None. New: a message not used yet, with
        another cabinet time stamp than the last one used (lbr_state republishing a frozen sample is no reading)."""
        msg = self._msg
        if msg is None or self._msg_seq == self._used_seq or now - self._msg_t > STALE_SEC:
            return None
        self._used_seq = self._msg_seq
        stamp = reading_stamp(msg)
        if stamp is not None:
            if stamp == self._used_stamp:
                return None
            self._used_stamp = stamp
        q = np.array(msg.measured_joint_position, dtype=float)
        if not np.all(np.isfinite(q)):
            return None
        f = self._hand.measure(np.array(msg.external_torque, dtype=float), q)
        if f is None:
            return None
        p = np.asarray(self._fk(q), dtype=float)[:3, 3]
        return (p, f) if np.all(np.isfinite(p)) else None

    def _state_wait(self, why: Optional[str]) -> None:
        if self._on_state_wait is not None:
            try:
                self._on_state_wait(why)
            except Exception as exc:
                self._node.get_logger().error(f"QuietGate on_state_wait error: {exc}")

    def _step(self) -> None:
        if not self._active:
            return
        now = time.monotonic()
        elapsed = now - self._t0
        if not self._enabled:              # a plain timed wait
            if not self._waiting_for_go and elapsed >= self._duration:
                self._active = False
                self._on_complete()
            return
        s = self._sample(now)
        if s is not None:
            if self._last_valid is None or now - self._last_valid > MAX_GAP_SEC:
                if self._last_valid is not None:
                    self._restarts += 1
                    self._node.get_logger().warn(f"Quiet window: no reading for {now - self._last_valid:.2f} s; "
                                                 "its clock restarts.")
                    if self._p0 is None and self._base_p:     # the reference: the readings before the gap only
                        self._p0, self._f0 = np.mean(self._base_p, axis=0), np.mean(self._base_f, axis=0)
                # The window's own start counts when the first reading is there at once.
                self._covered_since = self._t0 if self._last_valid is None and elapsed <= MAX_GAP_SEC else now
            self._last_valid = now
        self._check_state(now)
        if s is None:
            return
        p, f = s
        if self._p0 is None and (now - self._covered_since < BASELINE_SEC or not self._base_p):
            self._base_p.append(p)
            self._base_f.append(f)
        else:
            if self._p0 is None:
                self._p0, self._f0 = np.mean(self._base_p, axis=0), np.mean(self._base_f, axis=0)
            moved = float(np.linalg.norm(p - self._p0))
            pushed = float(np.linalg.norm(f - self._f0))
            if moved > self._move_m or pushed > self._force_n:
                self._active = False
                why = (f"the apple moved {moved * 100:.1f} cm" if moved > self._move_m
                       else f"the apple was pushed {pushed:.1f} N")
                self._node.get_logger().warn(f"Quiet window broken at {elapsed:.2f} s: {why}.")
                self._on_broken(why)
                return
        if not self._waiting_for_go and now - self._covered_since >= self._duration:
            self._active = False
            self._on_complete()

    def _check_state(self, now: float) -> None:
        """Report a window that cannot be guarded (no reading for STALL_SEC, or readings too sparse to cover it:
        MAX_RESTARTS restarts without a steady run), and its end once readings have been steady for
        min(STALL_SEC, the window). Never while only waiting for the go: the window is over."""
        run = now - self._covered_since if self._last_valid == now else 0.0
        if run >= min(STALL_SEC, self._duration):
            self._restarts = 0
            if self._stalled:
                self._stalled = False
                self._node.get_logger().info("Quiet window: robot state steady again; the window runs.")
                self._state_wait(None)
            return
        if self._stalled or self._waiting_for_go:
            return
        last = self._t0 if self._last_valid is None else self._last_valid
        if now - last >= STALL_SEC:
            why = (f"no valid robot state for {now - last:.1f} s (lbr_state missing, stale, repeated, or with "
                   "invalid joint torques)")
        elif self._restarts >= MAX_RESTARTS:
            why = (f"robot state too sparse: readings more than {MAX_GAP_SEC:g} s apart restarted the window "
                   f"{self._restarts} times")
        else:
            return
        self._stalled = True
        self._node.get_logger().warn(f"Quiet window waiting: {why}. It restarts once readings are steady; check FRI "
                                     "and the robot state. Stop or Pause ends the trial as usual.")
        self._state_wait(why)

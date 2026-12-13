"""Is the arm following ROS's commands? The logic of actions/command_watch.py, without ROS.

ROS streams one of two commands: a joint setpoint (the start and park moves, lbr's joint controller) or the
spring's equilibrium (the admittance, through the CLIK, which turns it into joints). Every robot state
(lbr_state) reports, as commanded_joint_position, what the cabinet actually received. Normally the two agree
within the controllers' lag. They part when ROS's commands stop reaching the arm:

  * lbr_fri_ros2's command guard replacing every command with the measured position: upstream's velocity check
    latches after one fast sample, and under the cabinet's Cartesian impedance the arm then has no spring at all
    and goes limp (2026-12-11, a monkey's early grab). This repo patches it (patches/lbr_fri_ros2/);
  * an FRI session that is not commanding, or a controller that is not active.

Then ROS cannot move the arm: a park move, Stop, Pause and Park now all do nothing. The only way out is to end
the run, so that FRI closes and the SmartPad app takes the arm, holds it and asks Move to park.

THE TEST, on every robot state while ROS's latest command is fresh (published within FRESH_SEC; none while
nothing is commanded, e.g. holding at park or during a controller switch):

    a joint setpoint:  the largest joint's |setpoint - cabinet commanded|      > JOINT_GAP_DEG
    an equilibrium:    |equilibrium - FK(cabinet commanded)| (end effector)  > EE_GAP_M

without a break for LOST_SEC: the arm is lost (Watch.check returns why, once). The margins over normal running:
lbr's command filter (joint_position_tau 0.04 s) trails a joint move by at most 90 deg/s x 0.04 s = 3.6 deg, plus a
sample or two of transport (about 1 deg each at that speed); the CLIK closes over 99 % of its gap every 10 ms
cycle at up to 1 m/s while the equilibrium moves at most free_move.max_speed_mps (0.35 m/s), so it trails by about
1.5 cm through the same filter, and a jump of the equilibrium (the trail, a displacement) is crossed in tens of ms.
What it cannot see: a lost arm while ROS's equilibrium sits within EE_GAP_M of where the arm is, e.g. pulled only
along a rail with the admittance following; the park move that follows the trial then shows it within LOST_SEC.
"""
from __future__ import annotations

from typing import Callable, Optional

import numpy as np

JOINT_GAP_DEG = 10.0    # a joint setpoint this far from what the cabinet received is not getting through [deg]
EE_GAP_M = 0.05         # an equilibrium this far from what the cabinet received is not getting through [m]
LOST_SEC = 0.5          # ...for this long without a break: the arm is lost [s]
FRESH_SEC = 0.1         # a command published longer ago than this is not being streamed: nothing to compare [s]


class Watch:
    """Feed it ROS's commands (expect_joints, expect_ee) and every robot state (check)."""

    def __init__(self, *, joint_gap_deg: float = JOINT_GAP_DEG, ee_gap_m: float = EE_GAP_M,
                 lost_sec: float = LOST_SEC, fresh_sec: float = FRESH_SEC) -> None:
        self._joint_gap = float(np.radians(joint_gap_deg))
        self._ee_gap = float(ee_gap_m)
        self._lost_sec = float(lost_sec)
        self._fresh_sec = float(fresh_sec)
        self.reset()

    def reset(self) -> None:
        """Forget every command and any gap seen so far, and watch again (a new run, or after a report)."""
        self._kind: Optional[str] = None         # "joints" | "ee": the latest command's kind
        self._value: Optional[np.ndarray] = None
        self._t_cmd = -np.inf
        self._since: Optional[float] = None      # when the current unbroken gap began
        self._reported = False

    def expect_joints(self, q, t: float) -> None:
        """ROS commanded these joints [rad] at t [s] (the joint controller's command topic)."""
        self._set("joints", q, 7, t)

    def expect_ee(self, xyz, t: float) -> None:
        """ROS commanded this equilibrium [m, base frame] at t [s] (the CLIK's target topic)."""
        self._set("ee", xyz, 3, t)

    def _set(self, kind: str, value, n: int, t: float) -> None:
        v = np.asarray(value, dtype=float).reshape(-1)
        if v.shape != (n,) or not np.all(np.isfinite(v)):
            return
        if kind != self._kind:
            self._since = None                   # a new kind of command: its gap starts afresh
        self._kind, self._value, self._t_cmd = kind, v, float(t)

    def gap(self, q_commanded, fk_xyz: Callable[[np.ndarray], np.ndarray]) -> Optional[float]:
        """How far the latest command is from what the cabinet received, as a fraction of its limit (> 1: over), or
        None with no command or no valid reading. fk_xyz(q) -> the end effector [m]; only called for an
        equilibrium."""
        if self._kind is None:
            return None
        q = np.asarray(q_commanded, dtype=float).reshape(-1)
        if q.shape != (7,) or not np.all(np.isfinite(q)):
            return None
        if self._kind == "joints":
            return float(np.max(np.abs(self._value - q))) / self._joint_gap
        ee = np.asarray(fk_xyz(q), dtype=float).reshape(-1)[:3]
        if not np.all(np.isfinite(ee)):
            return None
        return float(np.linalg.norm(self._value - ee)) / self._ee_gap

    def check(self, t: float, q_commanded, fk_xyz: Callable[[np.ndarray], np.ndarray]) -> Optional[str]:
        """One robot state at t [s], with the cabinet's commanded joints [rad]. Returns why the arm is lost, once,
        when the gap has lasted LOST_SEC; else None."""
        if self._reported:
            return None
        if t - self._t_cmd > self._fresh_sec:     # nothing streamed now: nothing to compare
            self._since = None
            return None
        g = self.gap(q_commanded, fk_xyz)
        if g is None or g <= 1.0:
            self._since = None
            return None
        if self._since is None:
            self._since = float(t)
            return None
        if t - self._since < self._lost_sec:
            return None
        self._reported = True
        if self._kind == "joints":
            q = np.asarray(q_commanded, dtype=float).reshape(-1)
            worst = int(np.argmax(np.abs(self._value - q)))
            what = (f"the cabinet received A{worst + 1} {np.degrees(abs(self._value[worst] - q[worst])):.0f} deg away "
                    f"from ROS's joint command")
        else:
            what = f"the cabinet received a pose {g * self._ee_gap * 100:.0f} cm from ROS's equilibrium"
        return (f"the arm is not following ROS's commands: for {t - self._since:.1f} s {what} (lbr's command guard "
                "replacing them, FRI not commanding, or a controller not active)")

#!/usr/bin/env python3
"""Move to the PARK pose (`move_to_park`): out of the monkey's reach, between trials.

Every experiment runs   park -> (hold_sec) -> start -> trial -> park -> (hold_sec) -> start -> ...
The run's first move goes to park from wherever the arm is -- normally this task's own park, where the
SmartPad app hands over (the dashboard tells it which) -- at `first_move_speed_scale`; every later move uses
`speed_scale` as usual. Before it, the MEASURED elbow (A4 from lbr_state) is checked against the task's park
(helpers/smartpad_link.py first_move_check): if it bends the other way (an older app, which always hands
over at the elbow-negative park, or an app started for a task of the other family), the first move would
cross a straight elbow under impedance, so it is refused (ExperimentControl.refuse_first_move) and the arm
stays where the app left it, at a park, out of reach. A Stop or Pause before the first move holds there too.

Start and park must bend the elbow (A4) the same way. Between poses whose A4 have opposite signs,
every joint-space move passes A4 = 0 -- a straight, singular elbow, where the cabinet's Cartesian
impedance cannot follow. A park pose on the other side from the start is refused at start-up.

The joint-space move between them must also keep the end effector above the floor all the way
(helpers/floor.py) -- checked at start-up and on every live edit of either pose (check_live).

AFTER AN EARLY TOUCH (penalize), or a snatch (retreat), the park move runs at
move_to_park.early_touch_speed_scale instead of speed_scale (live, 1.25 by default): the arm leaves the
hand at once rather than lingering. Only that one move; the next park move is back at speed_scale.
"""
from __future__ import annotations

from typing import Callable, Optional

import numpy as np
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.actions.move_to_position_joint_space import MoveToPositionJointSpace
from sinthlab_bringup.actions.wait_action import WaitAction
from sinthlab_bringup.helpers.floor import Floor
from sinthlab_bringup.helpers.live_params import check_same_elbow
from sinthlab_bringup.helpers.node_utils import get_required_param
from sinthlab_bringup.helpers.smartpad_link import SmartPadLink, describe_report, first_move_check
from sinthlab_bringup.helpers.stiffness_profiles import park_of


_START, _PARK = "move_to_start.target_joint_position", "move_to_park.target_joint_position"


class ParkMove(MoveToPositionJointSpace):
    def __init__(self, node: rclpyNode, *, on_complete: Callable[[], None]) -> None:
        super().__init__(node, param_prefix="move_to_park", on_complete=self._done)
        self._after = on_complete
        self._first_scale = float(get_required_param(node, "move_to_park.first_move_speed_scale"))
        self._on_first: Optional[Callable[[], None]] = None
        self._normal_scale = self._speed_scale
        # The wait at park before the next trial's move to the start (live: move_to_park.hold_sec).
        self._then: Optional[Callable[[], None]] = None
        self._penalty = 0.0             # extra wait at park before the next trial (early touch)
        self._retreat = False           # the next park move is an early touch's: early_touch_speed_scale
        self._scale_after: Optional[float] = None   # speed_scale to restore once that move is done
        self._hold_sec = float(get_required_param(node, "move_to_park.hold_sec"))   # live: from the next trial
        self._hold = WaitAction(node, duration_sec=self._hold_sec, on_complete=self._held_done, name="park_hold")
        start = get_required_param(node, "move_to_start.target_joint_position")
        park = get_required_param(node, "move_to_park.target_joint_position")
        problem = check_same_elbow(start, park)
        if problem:
            raise ValueError(f"move_to_park: {problem}")
        self.floor = Floor.from_node(node)
        problem = self.floor_problem(start, park)
        if problem:
            raise ValueError(f"move_to_park: {problem}")

    def floor_problem(self, start_deg, park_deg=None, name: str = "the move between park and start"):
        """None if the joint-space move park <-> start_deg keeps the end effector above the floor."""
        park = np.radians(np.asarray(park_deg if park_deg is not None else
                                     get_required_param(self._node, "move_to_park.target_joint_position"),
                                     dtype=float))
        return self.floor.check_joint_path(self._fk_func, park, np.radians(np.asarray(start_deg, dtype=float)), name)

    def check_live(self, name: str, value, context: dict):
        """ExperimentControl validator: refuse a live start / park pose whose move goes below the floor."""
        if name not in (_START, _PARK):
            return None
        start = value if name == _START else context.get(_START)
        park = value if name == _PARK else context.get(_PARK)
        if start is None or park is None:
            return None
        return self.floor_problem(start, park)

    def reload(self) -> None:
        super().reload()
        self._hold_sec = float(get_required_param(self._node, "move_to_park.hold_sec"))
        self._hold.set_duration(self._hold_sec)

    def penalize(self, sec: float) -> None:
        """An early touch: add a time-out of `sec` to the NEXT wait at park, and make the next park move a
        quick retreat (move_to_park.early_touch_speed_scale)."""
        self._penalty = max(0.0, float(sec))
        self._retreat = True

    def retreat(self) -> None:
        """Make the next park move a quick retreat (move_to_park.early_touch_speed_scale), with no time-out:
        the snatch after a trial's outcome (every task with a trial outcome, after
        force_release.snatch_after_sec), taking the apple from the hand."""
        self._retreat = True

    def start(self) -> None:
        if self._scale_after is not None and not self._retreat:   # an earlier retreat was cut short (Stop)
            self._speed_scale, self._scale_after = self._scale_after, None
        if self._retreat and self._on_first is None:
            self._retreat = False
            fast = float(get_required_param(self._node, "move_to_park.early_touch_speed_scale"))
            if self._scale_after is None:
                self._scale_after = self._speed_scale
            self._speed_scale = fast
            self._node.get_logger().info(f"Quick retreat: parking at speed scale {fast:g}.")
        super().start()

    def wait_then(self, fn: Callable[[], None]) -> None:
        """Wait hold_sec at park -- plus any time-out from penalize() -- then call fn (the next trial)."""
        self._then = fn
        self._hold.set_duration(self._hold_sec + self._penalty)
        if self._penalty > 0.0:
            self._node.get_logger().info(f"Time-out: {self._penalty:g} s at park before the next trial.")
        self._penalty = 0.0
        self._hold.start()

    def cancel_hold(self) -> bool:
        """Drop a pending wait at park (Stop); True if there was one."""
        if not self._hold.active():
            return False
        self._hold.stop()
        self._then = None
        return True

    def _held_done(self) -> None:
        fn, self._then = self._then, None
        if fn is not None:
            fn()

    def start_first(self, on_parked: Callable[[], None], control) -> None:
        """The run's first move: to park from wherever the SmartPad app left the arm, at
        first_move_speed_scale, once the MEASURED elbow is on this task's side (first_move_check). `control`
        is the run's ExperimentControl: on_event("parking") as the move starts, refuse_first_move(why) if the
        elbow bends the other way (no move), and halted() (Stop or Pause before the move: no move, hold)."""
        self._first_args = (on_parked, control)
        self._first_timer = None
        self._first_waited = 0
        self._check_first()

    def _measured_a4_deg(self) -> Optional[float]:
        """The arm's A4 [deg] from lbr_state, or None before the first state has arrived."""
        if not self._init:
            return None
        return float(np.degrees(self._q_meas_completion[3]))

    def _check_first(self) -> None:
        on_parked, control = self._first_args
        log = self._node.get_logger()
        try:
            expected = park_of(get_required_param(self._node, "move_to_park.target_joint_position"))
            link = SmartPadLink.get(log)
            report = describe_report(link.snapshot(), link.report_age())
            verdict, why = first_move_check(self._measured_a4_deg(), expected, report)
        except ValueError as exc:            # a park pose with A4 = 0: neither side
            verdict, why = "refuse", str(exc)
        if verdict == "wait" and not control.stopped():    # Pause: wait on; the side must be known before a hold
            if self._first_timer is None:
                self._first_timer = self._node.create_timer(0.2, self._check_first)
            self._first_waited += 1
            if self._first_waited == 25:      # 5 s
                log.warn("First move: still waiting for the arm's joint state (lbr_state).")
            return
        self._end_first_wait()
        if verdict == "refuse":
            log.error(f"First move refused: {why}.")
            control.refuse_first_move(why)
            return
        if control.halted():                  # Stop or Pause came first: hold where the app left the arm
            log.warn(f"First move not made: the run was stopped or paused first; holding where the SmartPad app "
                     f"left the arm ({why or 'joint state not seen yet'}).")
            on_parked()                       # begin_trial: holds (stopped, or paused until Resume)
            return
        log.info(f"First move: {why}.")
        control.on_event("parking")
        self._on_first = on_parked
        self._normal_scale = self._speed_scale
        self._speed_scale = self._first_scale
        log.info(f"First move: to the park pose at speed scale {self._first_scale:g}, from wherever the arm is.")
        self.start()

    def _end_first_wait(self) -> None:
        if self._first_timer is not None:
            self._node.destroy_timer(self._first_timer)
            self._first_timer = None

    def active(self) -> bool:
        """Also True while the run's first move waits for the joint state (start_first): a Stop or Pause then
        does not start a park move of its own, at full speed, from a park that may be on the other side of
        the straight elbow; _check_first sees the run halted and holds instead."""
        return getattr(self, "_first_timer", None) is not None or super().active()

    def set_speed_scale(self, scale: float) -> None:
        if self._scale_after is not None:   # during an early touch's retreat: applies from the next move
            self._scale_after = float(scale)
        elif self._on_first is None:
            super().set_speed_scale(scale)
        else:                        # the slow first move keeps its speed; the change applies after it
            self._normal_scale = float(scale)

    def _done(self) -> None:
        if self._scale_after is not None:   # the retreat is over: back to speed_scale
            self._speed_scale, self._scale_after = self._scale_after, None
        if self._on_first is not None:
            on_parked, self._on_first = self._on_first, None
            self._speed_scale = self._normal_scale
            on_parked()
        else:
            self._after()

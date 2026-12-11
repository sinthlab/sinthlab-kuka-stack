#!/usr/bin/env python3
"""Watch that the arm follows ROS's commands, for the whole run; on_lost(why) once if it does not.

The test and its thresholds are in helpers/command_watch.py. The actions report each command as they publish it --
the joint setpoints of the start and park moves (MoveActionBase.report_setpoints_to) and the admittance's
equilibrium (AdmittanceMoveAction.report_commands_to) -- and this compares the latest with each robot state's
commanded_joint_position, what the cabinet received. Reported, not subscribed to: a subscription of this node's
own to the joint command topic would count as the controller the moves wait for (MoveActionBase._step).

When it reports, ROS cannot move the arm (Stop, Pause, Park now and every park move do nothing), so the
orchestrator ends the run (on_arm_lost): the dashboard ends the launch, FRI closes, and the SmartPad app takes the
arm, holds it and asks Move to park.
"""
from __future__ import annotations

import time
from typing import Callable

import numpy as np
import optas
from lbr_fri_idl.msg import LBRState
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.helpers.command_watch import Watch
from sinthlab_bringup.helpers.node_utils import get_launch_param


class CommandWatch:
    def __init__(self, node: rclpyNode, *, on_lost: Callable[[str], None]) -> None:
        self._node = node
        self._on_lost = on_lost
        self._watch = Watch()
        robot_description = str(get_launch_param(node, "robot_description", ""))
        self._fk = optas.RobotModel(urdf_string=robot_description).get_link_transform_function(
            link="lbr_link_ee", base_link="lbr_link_0", numpy_output=True)
        node.create_subscription(LBRState, "lbr_state", self._on_state, 1)

    def expect_joints(self, q) -> None:
        """A joint setpoint [rad] was just published to lbr's joint controller."""
        self._watch.expect_joints(q, time.monotonic())

    def expect_ee(self, xyz) -> None:
        """An equilibrium [m, base frame] was just published to the CLIK."""
        self._watch.expect_ee(xyz, time.monotonic())

    def _fk_xyz(self, q: np.ndarray) -> np.ndarray:
        return np.asarray(self._fk(q), dtype=float)[0:3, 3]

    def _on_state(self, msg) -> None:
        q = getattr(msg, "commanded_joint_position", None)
        if q is None:
            return
        why = self._watch.check(time.monotonic(), list(q), self._fk_xyz)
        if why is not None:
            self._node.get_logger().error(f"ARM LOST: {why}.")
            self._on_lost(why)

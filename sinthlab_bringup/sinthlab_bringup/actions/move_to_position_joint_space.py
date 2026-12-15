#!/usr/bin/env python3
"""Joint-space PTP move.

From the arm's current configuration, drive to an absolute target joint configuration
(``target_joint_position``), streaming ``LBRJointPositionCommand`` to the
``LBRJointPositionCommandController``. The joint positions go straight to the FRI position
command (exact, no IK); the cabinet (LbrImpedanceControlServer) provides the compliance.
Completion is judged in joint space, and only once the whole trajectory has been streamed (STREAMED_RAD).
Used for every start move, and via a subclass the park move (ParkMove).
"""
from __future__ import annotations

import numpy as np
from rclpy.node import Node as rclpyNode

from lbr_fri_idl.msg import LBRJointPositionCommand
from sinthlab_bringup.actions._move_action_base import MoveActionBase
from sinthlab_bringup.helpers.node_utils import get_required_param

# The trajectory counts as streamed once the last setpoint published is this close to the target, on every joint
# [rad]. Ruckig ends exactly on the target (within 1e-15 rad), so this only absorbs rounding.
STREAMED_RAD = 1e-4


class MoveToPositionJointSpace(MoveActionBase):
    def _configure_target(self, node: rclpyNode) -> None:
        self._joint_pos_target = self._read_joint_target_param(node)
        self._read_arrival_params(node)

    def _reload_target(self) -> None:
        self._joint_pos_target = self._read_joint_target_param(self._node)

    def _read_arrival_params(self, node: rclpyNode) -> None:
        """Whether to wait for the PHYSICAL arm to arrive, not just the commanded anchor.

          wait_for_physical_arrival     bool  also require the measured arm to have arrived
          cartesian_move_tolerance      [m]   judged by END-EFFECTOR position within this
          physical_arrival_timeout_sec  [s]   stop waiting after this long, with a warning; 0 = wait
                                              as long as it takes
        The last two only act when wait_for_physical_arrival is true.
        """
        p = self._param_prefix
        self._wait_for_physical_arrival = bool(get_required_param(node, p + "wait_for_physical_arrival"))
        self._cartesian_tol = float(get_required_param(node, p + "cartesian_move_tolerance"))
        timeout = float(get_required_param(node, p + "physical_arrival_timeout_sec"))
        self._arrival_timeout = timeout if timeout > 0.0 else None
        self._arrival_wait = 0.0
        self._next_stall_log = 2.0

    def start(self) -> None:
        self._arrival_wait = 0.0
        self._next_stall_log = 2.0
        super().start()

    def _ee_pos(self, q: np.ndarray) -> np.ndarray:
        return np.asarray(self._fk_func(q), dtype=float)[0:3, 3]

    def _configure_command(self, node: rclpyNode, ns: str) -> None:
        self._cmd_topic = f"{ns}/command/lbr_joint_position_command"
        self._pub = node.create_publisher(LBRJointPositionCommand, self._cmd_topic, 1)

    def _publish_setpoint(self, joint_positions: np.ndarray) -> None:
        cmd = LBRJointPositionCommand()
        cmd.joint_position = [float(q) for q in joint_positions]
        self._pub.publish(cmd)

    def _completion_reached(self) -> bool:
        # The COMMANDED trajectory is always judged in joint space (the controller commands exactly these
        # joints), so a move can't "finish" before Ruckig has ramped the equilibrium there. When
        # wait_for_physical_arrival is set (e.g. park), the measured arm must also have arrived.
        # (Checking measured alone let recover complete early when the arm sprang back near the target
        # before the ramp finished -- leaving the equilibrium parked at the perturbed pose.)
        #
        # With cartesian_move_tolerance, physical arrival is judged by END-EFFECTOR position. Joint angles
        # are the wrong test for a 7-DOF arm under Cartesian impedance: the elbow can swing (null space)
        # with the end effector exactly at the target, and the cabinet holds that swing only weakly. At
        # the apple-pluck start a 1.6 cm elbow swing moves A1 by 0.15 rad without moving the apple at all,
        # so after a pull a joint could rest outside tolerance and recover waited forever.
        #
        # The commanded side also needs the whole trajectory streamed: the move stops publishing when it completes,
        # and the joint controller then holds the LAST SETPOINT. joint_move_tolerance alone (0.15 rad at park)
        # passed while Ruckig was still decelerating, so every park after a run stopped 5-7 deg short on A4
        # (rig, 2026-12-14: cmd err 0.08-0.12 rad, end effector 47-49 mm from the park), and the SmartPad app then
        # found the arm commanded off its park and needed a settling move.
        cmd_err = float(np.max(np.abs(self._joint_pos_target - self._q_cmd_completion)))
        meas_errs = np.abs(self._joint_pos_target - self._q_meas_completion)
        meas_err = float(np.max(meas_errs))
        cmd_ok = self._streamed() and cmd_err <= self._joint_pos_tol
        ee_err = None
        if not self._wait_for_physical_arrival:
            reached = cmd_ok
        else:
            ee_err = float(np.linalg.norm(
                self._ee_pos(self._q_meas_completion) - self._ee_pos(self._joint_pos_target)))
            phys_ok = ee_err <= self._cartesian_tol
            reached = cmd_ok and phys_ok
            if cmd_ok and not phys_ok:
                self._arrival_wait += self._dt
                where = self._arrival_text(ee_err, meas_errs)
                if self._arrival_timeout is not None and self._arrival_wait >= self._arrival_timeout:
                    self._node.get_logger().warn(
                        f"{type(self).__name__}: the arm did not physically arrive within "
                        f"{self._arrival_timeout:.1f} s ({where}); continuing anyway."
                    )
                    return True
                if self._arrival_wait >= self._next_stall_log:
                    self._next_stall_log += 2.0
                    self._node.get_logger().warn(
                        f"{type(self).__name__}: commanded pose reached; waiting for the arm to physically "
                        f"arrive ({where})."
                    )
        if reached:
            ee = f", EE err {ee_err * 1000:.0f} mm" if ee_err is not None else ""
            self._node.get_logger().info(
                f"{type(self).__name__} reached target joints "
                f"(cmd err {cmd_err:.4f}, meas err {meas_err:.4f} rad{ee}); holding."
            )
            return True
        if self._debug_log_enabled and self._dbg.tick(self._dt):
            self._node.get_logger().info(
                f"{type(self).__name__}: cmd err {cmd_err:.4f}, meas err {meas_err:.4f} "
                f"(tol {self._joint_pos_tol:.4f} rad)" + (f", EE err {ee_err * 1000:.0f} mm" if ee_err is not None else "")
            )
        return False

    def _streamed(self) -> bool:
        """True once the last setpoint published (Ruckig's current position, fed forward each tick) is the target."""
        last = np.asarray(self._trajectory_gen_in.current_position, dtype=float)
        return bool(np.max(np.abs(self._joint_pos_target - last)) <= STREAMED_RAD)

    def _arrival_text(self, ee_err, meas_errs) -> str:
        worst = int(np.argmax(meas_errs))
        joint = f"largest joint error A{worst + 1} {np.degrees(meas_errs[worst]):.1f} deg"
        return f"end effector {ee_err * 1000:.0f} mm from target, tolerance {self._cartesian_tol * 1000:.0f} mm; {joint}"

    def _describe_target(self) -> str:
        return f"joint target(rad)={np.round(self._joint_pos_target, 4).tolist()}"

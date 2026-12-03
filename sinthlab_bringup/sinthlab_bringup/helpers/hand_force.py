#!/usr/bin/env python3
"""The force a hand applies to the end effector, from the arm's joint torque sensors -- no force sensor.

    F = pinv(J)^T tau_ext        (force part of the wrench, base frame)

tau_ext is the cabinet's external-torque estimate (LBRState.external_torque: measured torque minus
the gravity / tool-load model), J the base-frame geometric Jacobian of the end effector. The
pseudo-inverse is damped (jacobian_damping) so the estimate stays bounded near singular postures.
What remains at rest is the tool-load model's error (a few N); callers subtract a tare for that.

force() reads an invalid torque as zero force (the motion loops: nothing moves); measure() returns None
instead, for the guards that must tell a missing reading from a hand at rest.
reading_stamp() is a robot state's cabinet time stamp, which tells a new reading from the same one again.

Used by Free Move (AdmittanceMoveAction), the quiet window (QuietGate) and the grasp detector of the
perturb_bump paradigm.
"""
from __future__ import annotations

from typing import Optional

import numpy as np
import optas


class HandForce:
    def __init__(self, robot_description: str, ee_link: str, jacobian_damping: float) -> None:
        model = optas.RobotModel(urdf_string=robot_description)
        # Base-frame geometric Jacobian of the EE: rows [linear; angular] (checked against FK).
        self._jac = model.get_global_link_geometric_jacobian_function(link=ee_link, numpy_output=True)
        self._lam2 = max(0.0, float(jacobian_damping)) ** 2

    def measure(self, tau_ext, q) -> Optional[np.ndarray]:
        """Hand force [N], base frame, or None when there is no valid reading: a joint torque or position
        that is not finite (the cabinet's estimate missing), or a result that is not finite. For the guards
        that must not mistake a missing reading for a hand at rest (the tare calibration, the quiet window)."""
        tau = np.asarray(tau_ext, dtype=float)
        q = np.asarray(q, dtype=float)
        if not (np.all(np.isfinite(tau)) and np.all(np.isfinite(q))):
            return None
        U, sv, Vt = np.linalg.svd(np.array(self._jac(q), dtype=float), full_matrices=False)
        J_pinv = Vt.T @ np.diag(sv / (sv * sv + self._lam2)) @ U.T     # damped pseudo-inverse, 7x6
        f = (J_pinv.T @ tau)[0:3]
        return f if np.all(np.isfinite(f)) else None

    def force(self, tau_ext, q) -> np.ndarray:
        """Hand force [N], base frame; zeros if there is no valid reading (measure() is None). For the
        motion loops, where a missing reading must move nothing."""
        f = self.measure(tau_ext, q)
        return np.zeros(3) if f is None else f


def reading_stamp(msg) -> Optional[float]:
    """A robot state's (LBRState) cabinet time stamp [s], or None without one (missing or zero): the same stamp
    twice is the same reading twice, whatever the time it arrived."""
    sec, nsec = getattr(msg, "time_stamp_sec", None), getattr(msg, "time_stamp_nano_sec", None)
    if sec is None or nsec is None or (sec == 0 and nsec == 0):
        return None
    return float(sec) + float(nsec) * 1e-9

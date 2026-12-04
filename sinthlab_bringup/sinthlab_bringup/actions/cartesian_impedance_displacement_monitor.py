#!/usr/bin/env python3
from __future__ import annotations

from typing import Callable, Optional

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node as rclpyNode
from rclpy.time import Time
import tf2_ros
from geometry_msgs.msg import TransformStamped

from sinthlab_bringup.helpers.node_utils import DebugTicker, get_required_param


class CartesianImpedanceDisplacementMonitor:
    """
    Cartesian Impedance displacement monitor for a robot already in controller-side Cartesian impedance.
    - Captures baseline EE pose in base frame.
    - Once displacement threshold is exceeded, triggers 'snap' and initiates shutdown.
    - Relies on the Cartesian controller's natural spring physics to recoil the arm.
    """

    def __init__(self, node: rclpyNode, *, param_prefix: str = "", on_complete: Callable[[], None], on_snap: Optional[Callable[[], None]] = None, on_armed: Optional[Callable[[], None]] = None, dwell: bool = True) -> None:
        self._node = node
        # dwell: hold force_release_shutdown_delay_sec (required) after the snap before on_complete. False
        # (apple pluck): no dwell and no such parameter -- on_complete runs at the snap.
        self._dwell = dwell
        self._on_complete = on_complete
        self._on_snap = on_snap
        # Fired once when the baseline is locked (settle done) — i.e. "monitoring is live, pull now".
        self._on_armed = on_armed
        self._param_prefix = param_prefix + "." if param_prefix and not param_prefix.endswith(".") else param_prefix
        
        # Tracks when the action is active
        self._ready = False

        # Parameters sourced from the hosting node (YAML/overrides)
        self._update_rate = int(get_required_param(node, self._param_prefix + "update_rate"))
        self._dt = 1.0 / float(self._update_rate)
        self._base_frame = str(get_required_param(node, self._param_prefix + "base_frame"))
        self._ee_frame = str(get_required_param(node, self._param_prefix + "ee_frame"))
        self._disp_axis = str(get_required_param(node, self._param_prefix + "cartesian_axis")).lower()
        self._disp_threshold_m = float(get_required_param(node, self._param_prefix + "cartesian_displacement_threshold_m"))
        self._release_shutdown_delay = self._read_dwell()
        # Settle time to wait after start() before locking the baseline, so the "initial position"
        # is the SETTLED pose. 0 unless the orchestrator sets it (set_baseline_settle): apple pluck's
        # perturb paradigm does, so the baseline is the post-perturbation rest pose (the physical arm
        # lags the commanded anchor under impedance); otherwise the quiet window has already settled it.
        self._baseline_settle_sec = 0.0

        self._debug_log_enabled = bool(get_required_param(node, self._param_prefix + "debug_log_enabled"))
        self._dbg = DebugTicker(float(get_required_param(node, self._param_prefix + "debug_log_rate_hz")))

        # Runtime state
        # Latest displacement, refreshed every tick. The recorder reads this so `disp_m` lands in
        # the trial CSV -- it is the dependent variable of the experiment. Recording it per sample is
        # also what lets the threshold crossing be
        # interpolated to sub-millisecond, which the 10 ms cabinet stamp cannot give on its own.
        self._last_disp: float = float("nan")
        self._baseline: Optional[TransformStamped] = None
        self._fixed_baseline = None
        self._settle_elapsed = 0.0
        self._stopping = False
        self._shutdown_requested = False

        self._shutting_down = False
        self._shutdown_elapsed = 0.0

        # TF buffer for displacement calculation
        self._tf_buffer = tf2_ros.Buffer(cache_time=Duration(seconds=5.0))
        self._tf_listener = tf2_ros.TransformListener(self._tf_buffer, node)

        self._timer = node.create_timer(self._dt, self._step)

        self._node.get_logger().info(
            f"Displacement monitor started: rate={self._update_rate}Hz, "
            f"base='{self._base_frame}', ee='{self._ee_frame}', axis='{self._disp_axis}', "
            f"disp_thr={self._disp_threshold_m:.4f} m"
        )

    def _lookup(self) -> Optional[TransformStamped]:
        try:
            return self._tf_buffer.lookup_transform(
                self._base_frame,
                self._ee_frame,
                Time(),
                timeout=Duration(seconds=0.05),
            )
        except Exception:
            return None

    @staticmethod
    def _axis_disp_m(ts_now: TransformStamped, ts_base: TransformStamped, axis: str) -> float:
        dx = ts_now.transform.translation.x - ts_base.transform.translation.x
        dy = ts_now.transform.translation.y - ts_base.transform.translation.y
        dz = ts_now.transform.translation.z - ts_base.transform.translation.z
        if axis == "x":
            return abs(dx)
        if axis == "y":
            return abs(dy)
        if axis == "z":
            return abs(dz)
        return (dx * dx + dy * dy + dz * dz) ** 0.5
    
    def start(self, baseline_xyz=None) -> None:
        """Start monitoring. The baseline is the measured EE pose once settled (set_baseline_settle) --
        or, with `baseline_xyz` (base frame [m]), that point, locked at once: apple pluck's
        perturb_bump paradigm measures the pull from where the perturbation moved the spring to, since
        a held apple never settles there."""
        if self._ready:
            self._node.get_logger().warn("DisplacementMonitor is already running.")
            return

        self._baseline = None
        self._last_disp = float("nan")   # not measuring until the baseline locks
        self._settle_elapsed = 0.0
        self._fixed_baseline = baseline_xyz
        self._stopping = False
        self._shutdown_requested = False

        self._shutting_down = False
        self._shutdown_elapsed = 0.0

        self._ready = True
        self._node.get_logger().info("Displacement monitor activated for new trial.")

    def current_disp(self) -> float:
        """Displacement from the locked baseline as of the last tick, in metres.

        Read by TrialRecorder once per sample. NaN whenever the monitor is not measuring this trial --
        before the baseline locks (`armed`) and after the monitor completes -- so no trial ever opens
        with the previous trial's displacement. During the post-snap hold it keeps the snap-time value
        (the arm is frozen there). Without a dwell (apple pluck) it keeps it until stop(), so the snatch's
        hold reads the snap-time value too, and recovery does not read as displacement."""
        return self._last_disp

    def baseline_xyz(self) -> Optional[tuple]:
        """The pose `current_disp()` is measured from, for the trial sidecar. None until armed."""
        if self._baseline is None:
            return None
        t = self._baseline.transform.translation
        return (float(t.x), float(t.y), float(t.z))

    def threshold_m(self) -> float:
        return self._disp_threshold_m

    def reload(self) -> None:
        """Re-read the live pull parameters -- threshold and dwell (helpers/live_params.py).
        Called by the orchestrator at a trial boundary, while the monitor is idle."""
        node, pre = self._node, self._param_prefix
        self._disp_threshold_m = float(get_required_param(node, pre + "cartesian_displacement_threshold_m"))
        self._release_shutdown_delay = self._read_dwell()
        self._node.get_logger().info(
            f"Displacement monitor: disp_thr={self._disp_threshold_m:.4f} m, "
            f"dwell={self._release_shutdown_delay:.2f} s, settle={self._baseline_settle_sec:.2f} s")

    def _read_dwell(self) -> float:
        """force_release_shutdown_delay_sec: the hold after the snap before on_complete. Required with a dwell
        (restricted plane); apple pluck passes dwell=False (its snatch parks the arm itself)."""
        if not self._dwell:
            return 0.0
        return max(0.0, float(get_required_param(self._node, self._param_prefix + "force_release_shutdown_delay_sec")))

    def set_baseline_settle(self, sec: float) -> None:
        """Set the settle wait before the baseline locks (e.g. only after a perturbation move)."""
        self._baseline_settle_sec = max(0.0, float(sec))

    def stop(self) -> None:
        """Disarm the monitor (e.g. on an external safety abort) without firing its callbacks."""
        self._ready = False
        self._shutting_down = False
        self._last_disp = float("nan")

    def _step(self) -> None:
        if not self._ready:
            return

        if self._shutting_down:
            self._shutdown_elapsed += self._dt
            if self._shutdown_elapsed >= self._release_shutdown_delay:
                self._shutdown()
            return
        
        if self._baseline is None:
            # Wait for the arm to settle before locking the baseline, so the "initial position"
            # is the settled (post-perturbation) rest pose rather than a still-moving one.
            if self._fixed_baseline is None and self._settle_elapsed < self._baseline_settle_sec:
                self._settle_elapsed += self._dt
                return
            ts = self._lookup()
            if ts is not None and self._fixed_baseline is not None:
                t = ts.transform.translation
                t.x, t.y, t.z = (float(v) for v in self._fixed_baseline)
            if ts is not None:
                self._baseline = ts
                self._last_disp = 0.0
                self._node.get_logger().info(
                    "Baseline set to the perturbed spring position" if self._fixed_baseline is not None
                    else f"Captured baseline EE pose for displacement thresholding "
                         f"(after {self._settle_elapsed:.2f}s settle)")
                if self._on_armed is not None:
                    self._on_armed()  # baseline locked -> signal "pull now"
            return

        ts_now = self._lookup()
        if ts_now is None:
            if self._dbg.tick(self._dt):
                self._node.get_logger().warn("TF lookup failed; waiting for transform")
            return

        disp = self._axis_disp_m(ts_now, self._baseline, self._disp_axis)
        self._last_disp = disp
        if self._debug_log_enabled and not self._stopping and self._dbg.tick(self._dt):
            self._node.get_logger().info(
                f"EE disp={disp:.4f} m (axis={self._disp_axis}, thr={self._disp_threshold_m:.4f} m)"
            )

        if not self._stopping and disp >= self._disp_threshold_m:
            self._stopping = True
            
            self._node.get_logger().info(
                f"APPLE PLUCK! Threshold reached: value={disp:.4f} m >= {self._disp_threshold_m:.4f} m. "
                f"Snapping tension and entering recovery."
            )
            
            # Fire audio cue or external callback
            if self._on_snap is not None:
                self._on_snap()

            if self._release_shutdown_delay > 0.0:
                self._shutting_down = True
                self._shutdown_elapsed = 0.0
            else:
                self._shutdown()

    def _shutdown(self) -> None:
        if self._shutdown_requested:
            return
        self._shutdown_requested = True
        self._ready = False
        self._shutting_down = False
        if self._dwell:
            self._last_disp = float("nan")   # done measuring: recovery must not read as displacement
        # (no dwell: the snap-time value stays until stop(), at the snatch, as through a dwell's hold)
        self._node.get_logger().info("Displacement monitor sequence complete. Yielding control.")
        
        try:
            self._on_complete()
        except Exception as exc:
            self._node.get_logger().error(f"Exception during displacement monitor complete callback: {exc}")

#!/usr/bin/env python3
"""Admittance free move -- the arm goes wherever it is pushed and stays wherever it is let go.

HOW IT WORKS ON THIS STACK. The cabinet runs Cartesian impedance (LbrImpedanceControlServer) and ROS
streams the spring's EQUILIBRIUM to kuka_clik_controller, which does the IK. This action OWNS that
equilibrium and moves it at a velocity proportional to the hand's force:

    v = (F_ext - tare) / damping        (threshold, filtered, speed-capped)
    x_eq += v * dt                      (leashed to the arm)

The cabinet spring then pulls the arm after the equilibrium. Push harder -> it moves faster; let go
-> it stops where it is and holds (the spring still holds it there). There is no goal and no wall:
`damping_ns_per_m` is the only resistance, and lower is lighter.

WHY NOT FOLLOW THE MEASURED POSE. Setting the equilibrium to where the arm IS gives zero spring
force, so nothing holds the arm against the gravity-compensation residual and it sinks -- that is
the collapse a threshold "give-in" causes. Here the equilibrium is
integrated from FORCE, never copied from the arm, so an untouched arm stays put. Upstream
lbr_ros2_control/AdmittanceController integrates from the measured joints and assumes a stiff
position-controlled arm, which is why it is not used here.

WHAT KEEPS IT SAFE (none of these is a boundary on where the arm may go)
  * leash_m        the equilibrium never runs more than this ahead of the arm, so the spring force is
                   bounded by K * leash_m whatever the force estimate says. At the arm's reach or a
                   joint limit (where the CLIK stops) the arm simply stops there.
  * max_speed_mps  cap on how fast the equilibrium moves.
  * accel_limit_mps2  the equilibrium's speed may only change this fast. The force estimate is noisy
                   and crosses the threshold on and off, and v = F / damping passes all of that
                   straight through as jolts; limiting the acceleration turns them into smooth
                   speed changes. 0 = off.
  * tare           the force at rest (the gravity-model residual, ~5 N here) is measured during
                   tare_sec at the start of each trial and subtracted, so a resting arm does not creep.
                   Checked against the run's usual tare (tare_tol_n, helpers/tare_check.py): a hand
                   resting on the apple during the quiet window would otherwise become the zero, and the
                   arm would creep off by itself once he lets go. With the PRE-TASK CALIBRATION
                   (start(calibrate=True), then finish_calibration(): the run's first hold at the start
                   pose, before the monkey is there) its tare is used for the whole run instead.
  * deadband_n     a THRESHOLD to START: a (tared) force below it moves a resting arm nothing, so
                   force-reading noise cannot creep it. Above it the WHOLE force counts -- it is not
                   subtracted from every push -- with a short ramp (one dead band wide) so the start is
                   not a jolt. Once MOVING, a force between HOLD_FRACTION of it and it still counts, for
                   up to HOLD_SEC at a time: a hand moving the arm at a comfortable speed pushes only
                   ~4-5 N (damping 30), and its own wobble of +-2 N kept dipping under the threshold for
                   a moment and stopping the arm -- stop-go in ~0.3 s bursts (recording 26 Oct, 15:56;
                   most dips under 0.15 s). The time limit keeps a hand left resting on the apple, or
                   reading noise after a let-go, from creeping the arm.

LETTING GO: THE ARM GLIDES TO A STOP AND HOLDS. A hand usually lets go while the arm is still moving
fast. The equilibrium, which runs 1-2 cm ahead of the arm, then brakes at accel_limit_mps2 and stops a
few cm on; the arm coasts past it and the cabinet spring pulls it back -- slowly, against the joints'
friction, so it creeps back over up to a second: the "spring pulling back" instead of a stable hold
(free-move recording: 5-11 mm past the equilibrium after let-gos at 0.2-0.3 m/s). So on release (the
force under the threshold for RELEASE_SEC) the equilibrium's speed is zeroed and, for up to SETTLE_SEC,
it glides onto where the arm IS plus its resting offset (equilibrium - arm at rest, measured at the
tare: the sag under the gravity residual) with time constant GLIDE_TAU_SEC. The spring then neither
pulls back nor drags forward, the arm glides to a stop, and the equilibrium freezes where it stopped
(arm still and the equilibrium on it, or SETTLE_SEC up).
  Not a snap, and not on a flicker: while pushed the equilibrium leads the arm by 1-2 cm, and setting it
onto the arm in one tick moved the spring's pull by that much at once -- a jerk, every time a lifting
force dipped under the threshold for a moment (free-move recording 26 Oct: 5 of 12 pushes under
0.15 s, equilibrium jumps of 7-13 mm). A dip shorter than RELEASE_SEC only slows the equilibrium, under
the acceleration limit, as before.
Orientation is held at the start orientation (rotational stiffness on the SmartPad).

THE ELASTIC (free_move.spring.*, off by default; helpers/admittance_step.Spring): a virtual spring toward the trial's
start, so the apple is harder to move the farther it is from where the go cue found it: Apple Pluck's spring pull
(archive/legacy_tasks/), rebuilt on the admittance: v = (F - k x) / damping. x is measured along the shape: along the
rail, in the plane or the box, out along the ray, and on the maze or a felt track along its path from the start
(through a dead end's junction), the force acting along the path. Holding the apple x out takes k x.
  What it may do on its own: only move the apple back toward the start, and only once he has let go (while he holds
it the spring never moves it back faster than his hand does), at most return_speed_mps (default 0: never, so a
let-go apple stays where he left it, as without the spring), never past the start, never across a maze junction
(with no push the maze never crosses one) and never while gliding to a stop after a let-go. It never moves the apple
away from the start. The cap bounds speed, not force: the hand holding the apple out feels the whole k x.
  Where it acts: from the go cue (enable_motion), centred on the equilibrium there (the trial's anchor); after a jump
(displace) centred where the jump put the apple, so the jump is not pulled back. Not before the go (the arm holds),
not during a jump (the equilibrium is driven), and not from stop() on: the outcome's hold, the snatch and the park
move keep the equilibrium where the outcome left it, as without the spring. Its settings and centre go into each
trial's sidecar (spring_record) so analysis can rebuild the force: k x, x from eq_dx..dz or, on a track, maze_path and
maze_s.

THE PER-TICK MATHS (the force to the equilibrium, the shapes, the box; HOLD_SEC, RELEASE_SEC and the other constants
named here) are in helpers/admittance_step.py, without ROS. This node feeds them each robot state.

DISPLACING THE APPLE: displace() (the free reach's jump and bump, actions/free_reach.py). For its duration
the equilibrium is DRIVEN -- from where it is, by a set offset, along a minimum-jerk profile -- and the
hand's force does not move it; the stiff cabinet spring carries the arm (and a hand holding it) along.
Then the admittance carries on from the displaced equilibrium, so the apple stays where it was put until
the hand moves it. The offset stays inside the rail / box and above the floor. (The free reach's jump.)

PUSHING THE APPLE: push() (the free reach's bump). A force pulse: for its duration a virtual force F is
added to the hand's, as if a second hand pushed the apple -- the equilibrium gains F / damping_ns_per_m of
velocity, linearly and on top of whatever the hand does (not through the threshold or the light-force
damping, so the pulse is the same whatever the hand's own force). The hand stays in control throughout:
pushing back opposes it at once. Uncorrected, it moves the apple F x duration / damping (5 N for 0.15 s at
50 N s/m: 1.5 cm). The rail / plane keeps only the part along it; the box and the floor bound it as usual.

A HAND FASTER THAN THE EQUILIBRIUM: TRAIL. A strong push moves the arm faster than the equilibrium
may move (max_speed_mps, accel_limit_mps2): the hand then drags the arm AHEAD of it, against the
cabinet spring, and on letting go the spring pulls the arm back -- the jerk at the end of a fast
movement and the "spring action" after it. Free-move recording 2 Nov (forceful pushes, up to ~90 N,
arm up to ~0.9 m/s): the equilibrium trailed the arm by up to 41 mm (a 41 N spring at 1000 N/m), and
one let-go sprang back 19 mm; strokes that sprang back > 5 mm trailed a median 14 mm, the others
under 1 mm. A hand pushing into such a rebound also meets the returning arm, which reads as a much
larger push. So while pushed, the equilibrium is never more than trail_m behind where the arm would
rest (arm + resting offset) along the push: the spring resists a fast drag by at most
K * trail_m and has next to nothing to spring back with. Only while the arm moves faster than
TRAIL_MPS along the push: that is when it outruns the equilibrium, and a resting hand's bob (under
0.08 m/s) must not be trailed, or the hand's weight would carry the arm past the extra damping below.

A RESTING HAND: MORE DAMPING FOR LIGHT FORCES. A hand resting on the apple is a few N of weight on a
soft spring (its own arm), in a loop with this admittance and its ~0.17 s delay. That loop turns
unstable when hand stiffness * delay / damping exceeds ~pi/2; a resting hand measured ~430 N/m (2 Nov:
+-3 N for +-7 mm), 1.46 at damping 50 -- a sustained ~1.6 Hz, +-7 mm bob in Z. So below low_force_n
the damping rises linearly to low_force_damping_ns_per_m at the threshold (100: margin x2), and
deliberate pushes above low_force_n feel exactly as before.

ON A RAIL (rail_axis x | y | z, Move Vertical / Move Horizontal; or switch, Cued Reaches Rails: the rail
rails.axis names, horizontal or vertical, changed between trials, helpers/switch_rails.py): the same, along one base axis through
the start. Only the hand's force ALONG the rail counts, the equilibrium only moves along it, between
rail_min_m and rail_max_m from the start, and across it stays on the rail -- so the cabinet spring
holds the arm on the rail. rail_axis none = free in every direction (Free Move); frontal = free in the
plane facing the monkey (the colour rule's No rail); rays = an asterisk of rails from the start in that
plane (the N-choice task); chain = the plane facing the monkey, in the box, and on this trial's felt track if
it has one (Chained Reaches: set_track(), helpers/chain_reach.py) -- helpers/rail_shapes.py. set_open_span() narrows
the rail for one trial (the centre-out reach's one-direction trials, actions/centre_out.py): the
equilibrium is then clamped to that part, so the closed side feels like a rail end.

THE BOX (Free Move, rail_axis none): the equilibrium never leaves a box whose ORIGIN IS THE START -- a
named preset, or custom x/y/z min and max offsets from the start (box.*, helpers/free_move_box.py) -- a
soft wall like the floor: pushing past a face only
stretches the cabinet spring. It keeps the arm where its posture is safe: in the 23 Nov test a hand
took the arm 0.4 m sideways and 10 cm up, the elbow (A4) straightened past 0 deg -- the jerk -- and
the arm ran on in the other elbow posture until the stack died. On a rail the rail's ends bound it
instead and the box is not used.

THE FORCE. Computed here from the arm's external joint torques (LBRState.external_torque) through the
base-frame Jacobian of lbr_link_ee:  F = pinv(J)^T tau_ext, with a damped pseudo-inverse
(jacobian_damping) and this action's own ROUND threshold (deadband_n) -- the same in every direction, so
a diagonal push moves along a straight line.

Why not lbr's EstimatedWrenchInterface (`force_torque_broadcaster/wrench`)? It applies its dead band per
axis (2 N on each of X, Y and Z), so a diagonal push, split across axes that switch on and off
independently, snaps between them: bumpy on diagonals. That topic is unchanged for everything else
(e.g. the maze's release check).

The two settings trade accuracy for stability. The external torques also carry the arm's own model
errors (gravity, dynamics, the tool's load data -- determine it whenever the tool changes), and the
elbow amplifies them most: 1 Nm of error on A4 reads as 4.3 N at damping 0.02, 3.4 N at 0.1, 2.0 N at
0.2. At 0.02 that drove a sustained ~1 Hz oscillation about A4, in Z. Damping 0.1 with a 2.5 N round
threshold is smooth and stable on this arm; it reads a push at 78-96 % of its strength, its direction
bent by at most 6 deg -- a constant small bend for a pose, never a snap between axes.
"""
from __future__ import annotations

import time
from typing import Optional, Tuple

import numpy as np
from geometry_msgs.msg import PoseStamped
from lbr_fri_idl.msg import LBRState
from rclpy.node import Node as rclpyNode

import optas

from sinthlab_bringup.helpers.node_utils import DebugTicker, get_required_param, get_launch_param
from sinthlab_bringup.helpers.floor import Floor
from sinthlab_bringup.helpers import rail_shapes, recording_schema, switch_rails
from sinthlab_bringup.helpers.free_move_box import box_bounds
from sinthlab_bringup.helpers.hand_force import HandForce, reading_stamp
from sinthlab_bringup.helpers.free_reach import min_jerk
from sinthlab_bringup.helpers import admittance_step as maths, maze_gen, tare_check
from sinthlab_bringup.helpers.start_grid import StartGrid


class AdmittanceMoveAction:
    # The generated maze (free_move.rail_axis maze), set in __init__; None for every other shape.
    _maze: Optional[maze_gen.Maze] = None
    _track: Optional[maze_gen.MazeTrack] = None

    def __init__(self, node: rclpyNode, *, param_prefix: str = "free_move") -> None:
        self._node = node
        self._p = param_prefix + "." if param_prefix and not param_prefix.endswith(".") else param_prefix
        log = node.get_logger()

        self.base_link = str(get_required_param(node, "base_link"))
        self.ee_link = str(get_required_param(node, "end_effector_link"))
        state_topic = str(get_required_param(node, "state_topic"))
        robot_name = node.get_namespace().strip("/")
        cmd_topic = (f"/{robot_name}/kuka_clik_controller/target_frame" if robot_name
                     else "/kuka_clik_controller/target_frame")

        robot_description = str(get_launch_param(node, "robot_description", ""))
        model = optas.RobotModel(urdf_string=robot_description)
        self._fk = model.get_link_transform_function(
            link=self.ee_link, base_link=self.base_link, numpy_output=True)
        self._jac_damping = float(get_required_param(node, self._p + "jacobian_damping"))
        self._hand = HandForce(robot_description, self.ee_link, self._jac_damping)

        self._leash = float(get_required_param(node, self._p + "leash_m"))
        axis = str(get_required_param(node, self._p + "rail_axis")).strip().lower()
        if axis not in rail_shapes.SHAPES:
            raise ValueError(f"{self._p}rail_axis must be one of {rail_shapes.SHAPES}, got {axis!r}")
        self._shape = axis
        # The hard bound: the posture over the whole shape (its rail or rails, box, asterisk or maze area) from this
        # start, the same check the dashboard runs (helpers/rail_shapes.shape_problem), so a shape that is not safe
        # never runs -- however the experiment was started (a terminal launch included).
        start_pose = get_required_param(node, "move_to_start.target_joint_position")
        problem = rail_shapes.shape_problem(lambda name: get_required_param(node, name), StartGrid(model, self.ee_link),
                                            start_pose, self._p)
        if problem:
            raise ValueError(f"{problem} The experiment does not run (README, 6.8, \"Guards\").")
        self._rail = None if axis not in ("x", "y", "z") else (
            np.eye(3)["xyz".index(axis)],
            float(get_required_param(node, self._p + "rail_min_m")),
            float(get_required_param(node, self._p + "rail_max_m")))
        if axis == switch_rails.SWITCH:
            # Cued Reaches, Rails (switchable): BOTH rails checked above, once; rails.axis then picks one per
            # trial (reload), with no restart (helpers/switch_rails.py).
            node.get_logger().info("Both rails, horizontal and vertical, checked safe at the start pose; "
                                   "rails.axis switches between them from the next trial.")
            self._rail = self._switch_rail()
        # The frontal plane (colour rule, "No rail") and the asterisk (N-choice) both lock the arm to the
        # plane facing the monkey (helpers/rail_shapes.py).
        self._plane_n = rail_shapes.FRONTAL_NORMAL if axis in ("frontal", "rays", "maze", "chain") else None
        self._ray_degs, self._rays, self._ray_len, self._ray_zone = [], None, 0.0, 0.0
        if axis == "rays":
            self._ray_degs = rail_shapes.layout_degs(get_required_param(node, self._p + "ray_layout"),
                                                     get_required_param(node, self._p + "ray_rotated"))
            self._rays = rail_shapes.ray_dirs(self._ray_degs)
            self._ray_len = float(get_required_param(node, self._p + "ray_length_m"))
            self._ray_zone = max(0.0, float(get_required_param(node, self._p + "ray_junction_m")))   # per run
        # The generated maze (helpers/maze_gen.py): its AREA is checked once, like Free Move's box -- the posture over
        # the whole area (above), and the floor below its lowest row (here) -- so any maze drawn inside it (the
        # layout is live: reload) is safe without solving it again.
        if axis == "maze":
            self._subject = str(get_launch_param(node, "subject", "") or "")
            s = self._maze_settings()
            start = get_required_param(node, "move_to_start.target_joint_position")
            T0 = self._fk(np.radians(np.asarray(start, dtype=float)))
            low = T0[0:3, 3] + np.array([0.0, 0.0, -s.depth_m])
            if np.linalg.norm(Floor.from_node(node).clamp_xyz(low, T0[0:3, 0:3]) - low) > 1e-6:
                raise ValueError(f"The maze's lowest row ({s.depth_m:g} m below the start) is below the floor, so the "
                                 "experiment does not run: make maze.depth_m smaller.")
            self._set_maze(maze_gen.generate(s, s.seed or maze_gen.day_seed(self._subject)))
            log.info(f"Maze area {s.left_m:g} m left, {s.right_m:g} m right, {s.depth_m:g} m down from the start: "
                     "checked safe at the start pose.")
        self._box = None                        # Free Move: (min, max) offsets from the start [x, y, z]
        # The box's shape: rectangle, or the ellipse / ellipsoid inscribed in it (Foraging's arena;
        # helpers/forage.py). Only tasks with free_move.box.shape have the choice.
        self._box_shape = (str(get_required_param(node, self._p + "box.shape")).strip().lower()
                           if node.has_parameter(self._p + "box.shape") else "rectangle")
        if self._rail is not None and axis != switch_rails.SWITCH:   # (both switchable rails: logged above)
            node.get_logger().info(f"The {axis} rail {self._rail[1]:+.3f} to {self._rail[2]:+.3f} m from the start: "
                                   "checked safe at the start pose.")
        elif axis in ("none", "frontal", "chain"):
            self._box = box_bounds(lambda name: get_required_param(node, name), self._p + "box.")
            node.get_logger().info(f"Free Move box {self._box[0].tolist()} to {self._box[1].tolist()} m from the "
                                   "start: checked safe at the start pose.")
        self._open: Optional[tuple] = None      # this trial's open part of the rail (lo, hi), None = all of it
        self._floor = Floor.from_node(node)     # the equilibrium never goes below it (a soft wall)
        self._tare_max = float(get_required_param(node, self._p + "tare_max_n"))
        self._dbg = DebugTicker(float(get_required_param(node, self._p + "debug_log_rate_hz")))
        self.reload()

        self._active = False
        self._moving = False
        self._anchor: Optional[np.ndarray] = None       # start pose (4x4), captured ONCE per trial
        self._eq: Optional[np.ndarray] = None           # commanded equilibrium position (3,)
        self._p_meas: Optional[np.ndarray] = None
        self._tare = np.zeros(3)
        self._tare_samples = []
        self._tare_history = []                         # the run's recent tares (helpers/tare_check.py)
        self._tare_rec = {}                             # this trial's tare, for its sidecar
        self._moved_cb = None                           # notify_moved(): (distance [m], callback), one-shot
        self._cal_tare: Optional[np.ndarray] = None     # the pre-task calibration's tare, once done
        self._calibrating = False                       # start(calibrate=True): collecting its samples
        self._cal_samples = []                          # [(seconds since start(), force [N])], valid readings only
        self._cal_stamps = []                           # ...and each one's cabinet time stamp [s] (None: none)
        self._cal_invalid = 0                           # ...and how many were dropped as not valid
        self._last_stamp = None                         # the last reading's cabinet time stamp
        self._rest_offset = np.zeros(3)                 # equilibrium - arm at rest (gravity sag), from the tare
        self._t_prev: Optional[float] = None
        self._p_go: Optional[np.ndarray] = None         # the arm at the go cue (enable_motion)
        self._max_exc = 0.0                             # farthest the arm has been moved from there [m]
        self._f_hand = np.zeros(3)                      # tared hand force, every direction, filtered (the grip)
        self._disp = None                               # displace(): (eq0, offset, t0, duration, on_done)
        self._push = None                               # push(): (force, t_end, on_done)
        self._centre: Optional[np.ndarray] = None       # the elastic's centre: the equilibrium at the go (or a jump's end)
        self._command_log = None                        # report_commands_to(): each equilibrium published

        node.create_subscription(LBRState, state_topic, self._on_state, 1)
        self._pub = node.create_publisher(PoseStamped, cmd_topic, 1)
        box = f"the box {self._box[0].tolist()} to {self._box[1].tolist()} m from the start" if self._box is not None else ""
        where = (f"in {box}" if axis == "none" else f"free in the frontal plane, in {box}" if axis == "frontal" else
                 f"on an asterisk of {len(self._ray_degs)} rails ({', '.join(f'{a:g}' for a in self._ray_degs)} deg), "
                 f"{self._ray_len:.2f} m long, the junction open {self._ray_zone * 100:g} cm out along each"
                 if axis == "rays" else
                 f"on a maze ({self.maze_summary()})" if axis == "maze" else
                 f"in the frontal plane, in {box}, on each trial's chained-reach track" if axis == "chain" else
                 f"on a {axis} rail, {self._rail[1]:+.2f} to {self._rail[2]:+.2f} m")
        log.info(f"Admittance free move: {where}, leash {self._leash} m, force from the joint torques "
                 f"(Jacobian damping {self._jac_damping:g})")

    # ------------------------------------------------------------------ parameters
    def _switch_rail(self):
        """The rail rails.axis puts in force (switchable rails): (unit, min, max)."""
        axis, lo, hi = switch_rails.current(lambda name: get_required_param(self._node, name))
        return np.eye(3)["xyz".index(axis)], lo, hi

    def _maze_settings(self, override: Optional[dict] = None) -> maze_gen.MazeSettings:
        over = override or {}
        return maze_gen.settings_from(lambda name: over[name] if name in over else get_required_param(self._node, name))

    def _set_maze(self, maze: maze_gen.Maze) -> None:
        self._maze, self._track = maze, maze_gen.MazeTrack(maze)

    def maze_summary(self, maze: Optional[maze_gen.Maze] = None) -> str:
        m = maze or self._maze
        if m is None:
            return ""
        s = m.settings
        return (f"seed {m.seed}{' (today' + chr(39) + 's)' if not s.seed else ''}, {s.turns} turn(s), {len(m.branches)} "
                f"fork(s), corners of {s.corner_radius_m * 100:g} cm radius, route {m.route_len_m * 100:.0f} cm")

    def maze_problem(self, override: dict) -> Optional[str]:
        """None if these maze settings (merged over the current ones) make a maze, else the reason -- the live
        check (actions/maze_monitor.py). The area is per-run, so the posture needs no new check."""
        try:
            s = self._maze_settings(override)
            maze_gen.generate(s, s.seed or maze_gen.day_seed(getattr(self, "_subject", "")))
        except ValueError as exc:
            return f"maze: {exc}"
        return None

    def set_track(self, maze: Optional[maze_gen.Maze]) -> None:
        """Chained Reaches (rail_axis chain): hold the arm to this trial's felt track (a helpers/maze_gen.Maze, from
        helpers/chain_reach.track_for), or None: free in the plane, in the box. Call after start() (which clears
        it) and before enable_motion(). The track lies inside the box (checked by helpers/chain_reach.box_problem)."""
        if self._shape != "chain":
            raise ValueError("set_track() is for free_move.rail_axis chain only")
        if maze is None:
            self._maze, self._track = None, None
        else:
            self._set_maze(maze)
        if getattr(self, "_step", None) is not None:
            self._step.hint = None

    def maze(self) -> Optional[maze_gen.Maze]:
        """The maze in force (free_move.rail_axis maze), else None."""
        return self._maze

    def maze_position(self) -> Optional[Tuple[int, float]]:
        """(path, s): the dead end the equilibrium is on (0 = the route) and how far along it the arm would rest
        [m] -- on that same edge, so the path is always the one the arm is held to. None before the trial's
        anchor or off the maze."""
        p = self.rest_offset_from_anchor()
        if p is None or self._track is None:
            return None
        return self._track.path(), self._track.along(p[1:3])

    def reload(self) -> None:
        """Re-read the live feel parameters. Called at a trial boundary."""
        n, p = self._node, self._p
        if getattr(self, "_shape", None) == "maze" and self._maze is not None:
            s = self._maze_settings()
            seed = s.seed or maze_gen.day_seed(self._subject)
            if s != self._maze.settings or seed != self._maze.seed:
                try:
                    self._set_maze(maze_gen.generate(s, seed))
                    n.get_logger().info(f"Maze: a new layout from this trial ({self.maze_summary()}).")
                except ValueError as exc:
                    n.get_logger().error(f"Maze: {exc}; keeping the previous layout.")
        if getattr(self, "_shape", None) == switch_rails.SWITCH:
            before = self.rail_axis()
            self._rail = self._switch_rail()
            self._open = None
            if self.rail_axis() != before:
                n.get_logger().info(f"Rails: the {'horizontal' if self.rail_axis() == 'y' else 'vertical'} rail "
                                    f"from this trial, {self._rail[1]:+.3f} to {self._rail[2]:+.3f} m.")
        f = self._feel = maths.feel_from(lambda name: get_required_param(n, name), p)
        if getattr(self, "_step", None) is None:
            self._step = maths.Step(f)                  # what carries from tick to tick
        self._step.feel = f
        # The elastic (class doc): every task's YAML has it, off; a hand-written one without it runs without.
        self._spring = (maths.spring_from(lambda name: get_required_param(n, name), p)
                        if n.has_parameter(p + "spring.enabled") else maths.Spring())
        self._step.spring = self._spring
        if self._spring.on:
            sp = self._spring
            n.get_logger().info(
                f"Elastic: {sp.stiffness:g} N/m toward the start "
                f"({'along the path' if getattr(self, '_shape', '') in ('maze', 'chain') else 'along the shape'}), "
                + (f"back toward it at most {sp.return_speed:g} m/s with no hand on it." if sp.return_speed > 0
                   else "never moving the apple back by itself."))
        self._tare_sec = max(0.0, float(get_required_param(n, p + "tare_sec")))
        self._tare_tol = (max(0.0, float(get_required_param(n, p + "tare_tol_n")))
                          if n.has_parameter(p + "tare_tol_n") else 0.0)
        self._debug = bool(get_required_param(n, p + "debug_log_enabled"))
        n.get_logger().info(
            f"Free move feel: damping {f.damping:g} N s/m, threshold {f.deadband:g} N, "
            f"max speed {f.max_speed:g} m/s, accel limit "
            f"{f'{f.accel:g} m/s^2' if f.accel > 0 else 'off'}, trail {f.trail * 1000:g} mm, "
            f"light forces damped up to {f.low_damping:g} N s/m (below {f.low_force:g} N), "
            f"debug log {'ON' if self._debug else 'off'}")

    # ------------------------------------------------------------------ lifecycle
    def start(self, calibrate: bool = False) -> None:
        """Hold the start pose and measure the resting force (tare). Motion starts at enable_motion().
        calibrate: the pre-task calibration's hold instead -- no trial; finish_calibration() ends it."""
        self._calibrating, self._cal_samples, self._cal_stamps, self._cal_invalid = bool(calibrate), [], [], 0
        self._last_stamp = None
        self._active, self._moving = True, False
        self._anchor = self._eq = None
        self._tare_samples = []
        self._step.reset()
        self._t_prev = None
        self._open = None                       # every trial starts with the whole rail open
        if self._shape == "chain":              # Chained Reaches: free in the plane until the trial's track is set
            self._maze, self._track = None, None
        if self._track is not None:             # the maze: every trial starts at its start, on the route
            self._track.reset()
        self._disp = None
        self._push = None
        self._centre = None
        self._step.spring = self._spring        # this trial's hard end (set_spring_ends) is cleared
        self._f_hand[:] = 0.0
        self._moved_cb = None
        self._t_start = time.monotonic()

    def enable_motion(self) -> None:
        """Finish the tare and let the arm move. Call at the go cue."""
        raw = np.mean(self._tare_samples, axis=0) if self._tare_samples else None
        if self._cal_tare is not None:      # calibrated before the task: that tare, whatever the hand does now
            self._tare = self._cal_tare
            self._tare_rec = tare_check.against_calibration(raw, self._cal_tare, self._tare_tol)
        else:
            self._tare, self._tare_rec = tare_check.choose(raw, self._tare_history, self._tare_tol,
                                                           self._tare_max, self._tare)
        if self._cal_tare is not None:
            if self._tare_rec.get("hand_likely"):
                self._node.get_logger().info(
                    f"Free move: quiet-window reading {self._tare_rec['off_n']:g} N from the calibration (a hand "
                    "on the apple?): the calibration's tare is used, as always.")
        elif self._tare_rec.get("over_max"):   # someone was pushing during the tare: do not learn the push
            self._node.get_logger().warn(
                f"Free move: resting force {np.round(raw, 1)} N exceeds tare_max_n ({self._tare_max:g} N) -- was "
                f"the arm being touched? Using {np.round(self._tare, 1)} N.")
        elif self._tare_rec["kept"] == "usual":
            self._node.get_logger().warn(
                f"Free move: resting force {np.round(raw, 1)} N is {self._tare_rec['off_n']:g} N from this run's "
                f"usual {np.round(self._tare, 1)} N (tare_tol_n {self._tare_tol:g}) -- a hand on the apple? "
                "Using the usual one.")
        # The resting sag under the gravity residual: the calibration's (measured untouched), else this trial's.
        if self._cal_tare is None and self._eq is not None and self._p_meas is not None:
            off = self._eq - self._p_meas
            n = float(np.linalg.norm(off))
            self._rest_offset = off if n <= self._leash else off * (self._leash / n)
        self._node.get_logger().info(f"Free move: tare {np.round(self._tare, 2)} N (base frame), resting offset "
                                     f"{np.round(self._rest_offset * 1000, 1)} mm; moving.")
        self._step.go()
        self._centre = None if self._eq is None else self._eq.copy()   # the elastic pulls back toward here
        self._f_hand[:] = 0.0
        self._p_go = None if self._p_meas is None else self._p_meas.copy()
        self._max_exc = 0.0
        self._moving = True

    def finish_calibration(self, settle_sec: float, steady_n: float) -> dict:
        """End the pre-task calibration's hold: if its reading was steady, its mean is the tare for every
        trial from now on. Returns the record (helpers/tare_check.calibrate). The arm keeps holding until
        stop()."""
        # Timed by the cabinet's stamps where there are some: a stall in this node's callbacks is no gap.
        times = tare_check.sample_times([t for t, _ in self._cal_samples], self._cal_stamps)
        samples = [(t, f) for t, (_, f) in zip(times, self._cal_samples)]
        rec = tare_check.calibrate(samples, settle_sec, self._tare_max, steady_n,
                                   end_sec=time.monotonic() - self._t_start, invalid=self._cal_invalid)
        self._calibrating = False
        if rec["ok"]:
            self._cal_tare = np.array(rec["tare_n"], dtype=float)
            self._tare = self._cal_tare.copy()
            if self._eq is not None and self._p_meas is not None:   # the resting sag, measured untouched
                off = self._eq - self._p_meas
                n = float(np.linalg.norm(off))
                self._rest_offset = off if n <= self._leash else off * (self._leash / n)
        rec["rest_offset_mm"] = [round(float(v) * 1000, 1) for v in self._rest_offset]
        return rec

    def use_calibration(self, tare_n, rest_offset_mm) -> None:
        """A saved standalone calibration (helpers/tare_store.py) instead of one measured in this run: its tare
        and resting sag for every trial, exactly as finish_calibration would have set them."""
        tare = np.asarray(tare_n, dtype=float)
        off = np.asarray(rest_offset_mm, dtype=float) / 1000.0
        if tare.shape != (3,) or off.shape != (3,) or not (np.all(np.isfinite(tare)) and np.all(np.isfinite(off))):
            raise ValueError(f"a saved calibration needs a finite 3-vector tare and sag, got {tare_n!r}, {rest_offset_mm!r}")
        n = float(np.linalg.norm(off))
        self._cal_tare = tare
        self._tare = tare.copy()
        self._rest_offset = off if n <= self._leash else off * (self._leash / n)

    def calibrated(self) -> bool:
        return self._cal_tare is not None

    def tare_record(self) -> dict:
        """This trial's tare for its sidecar: measured, used, the run's usual one and which was kept."""
        return dict(self._tare_rec)

    def notify_moved(self, distance_m: float, callback) -> None:
        """Call callback() once, as soon as the arm has moved distance_m from where it was at the go cue
        (enable_motion). Dropped by start() and stop(). Call after enable_motion()."""
        self._moved_cb = (float(distance_m), callback)

    def stop(self) -> None:
        """Stop moving. The CLIK keeps the last equilibrium, so the arm holds where it is."""
        self._active = self._moving = False
        self._moved_cb = None
        self._disp = None
        self._push = None
        self._centre = None                     # the elastic is off until the next go

    def displace(self, offset_xyz, duration_sec: float, on_done=None) -> bool:
        """Move the equilibrium by offset_xyz [m, base frame] over duration_sec, minimum jerk, whatever the
        hand does (class doc, "displacing the apple"); then call on_done(). Only while moving (after
        enable_motion) and not already displacing; returns whether it started."""
        if not self._moving or self._eq is None or self._disp is not None:
            return False
        self._disp = (self._eq.copy(), np.asarray(offset_xyz, dtype=float), time.monotonic(),
                      max(float(duration_sec), 1e-3), on_done)
        return True

    def displacing(self) -> bool:
        return self._disp is not None

    def push(self, force_xyz, duration_sec: float, on_done=None) -> bool:
        """A force pulse of force_xyz [N, base frame] for duration_sec, added to the hand's (class doc,
        "pushing the apple"); then on_done(). Only while moving and not displacing or pushing already;
        returns whether it started."""
        if not self._moving or self._eq is None or self._disp is not None or self._push is not None:
            return False
        f = self._geom().push_force(np.asarray(force_xyz, dtype=float))
        self._push = (f, time.monotonic() + max(float(duration_sec), 1e-3), on_done)
        return True

    def pushing(self) -> bool:
        return self._push is not None

    def easy_stiffness(self) -> float:
        """The elastic's own stiffness [N/m] (free_move.spring.*), 0 when it is off: the easy end's side when the
        other end is hard (set_spring_ends)."""
        return self._spring.stiffness if self._spring.on else 0.0

    def set_spring_ends(self, ends: Optional[Tuple[float, float]]) -> None:
        """This trial's stiffness on each side of the rail, (rail_min_m side, rail_max_m side) [N/m] (Cued Reaches'
        hard end, helpers/hard_end.py), with the elastic's return speed; None: the elastic as set. Call after start()
        (which clears it) and before enable_motion(). Off a rail it does nothing. Clamped to the elastic's range; the
        return speed is the elastic's when it is on, else none (it only resists)."""
        if ends is None or self._rail is None:
            self._step.spring = self._spring
            return
        lo, hi = (min(maths.SPRING_MAX_N_PER_M, max(0.0, float(k))) for k in ends)
        own = self._spring.on
        self._step.spring = maths.Spring(True, self.easy_stiffness(), self._spring.return_speed if own else 0.0,
                                         (lo, hi))
        self._node.get_logger().info(f"Elastic this trial: {lo:g} N/m on the rail_min_m side, {hi:g} N/m on the "
                                     "rail_max_m side.")

    def spring_record(self) -> Optional[dict]:
        """This trial's elastic for its sidecar, or None when it is off (or before the go): the stiffness, the
        return speed, how the distance is measured (straight: from the centre, the eq_dx..dz columns minus centre_m;
        path: along the track, path_start_m[maze_path] + maze_s), and the centre from the start [m]."""
        sp = self._step.spring
        if not sp.on or self._centre is None or self._anchor is None:
            return None
        rec = sp.record()
        rec["along"] = self._geom().along
        rec["centre_m"] = [round(float(v), 5) for v in self._centre - self._anchor[0:3, 3]]
        if self._track is not None:
            rec["path_start_m"] = {str(k): round(v, 4) for k, v in sorted(self._track.path_start_m.items())}
        return rec

    def perturbing(self) -> bool:
        """A jump (displace) or a bump (push) under way."""
        return self._disp is not None or self._push is not None

    def _push_velocity(self, now: float) -> np.ndarray:
        """The push's velocity this step (F / damping), zeros without one; ends the push when it is over."""
        if self._push is None:
            return np.zeros(3)
        f, t_end, on_done = self._push
        if now < t_end:
            return f / self._feel.damping
        self._push = None
        if on_done is not None:
            on_done()
        return np.zeros(3)

    def arm_velocity(self) -> np.ndarray:
        """The arm's velocity [m/s, base frame], smoothed over ARM_V_TAU_SEC; zeros before the go cue."""
        return self._step.v_arm.copy()

    def hand_force_n(self) -> float:
        """The hand's force on the apple [N]: tared, filtered, in EVERY direction (not only along the rail or
        plane), so a pull toward the monkey counts too. 0 before the go cue."""
        return float(np.linalg.norm(self._f_hand))

    def box(self) -> Optional[Tuple[np.ndarray, np.ndarray]]:
        """The box's (min, max) offsets from the start [m, base frame], or None (a rail, the asterisk)."""
        return self._box

    def box_shape(self) -> str:
        """rectangle, or ellipse (the ellipse / ellipsoid inscribed in the box)."""
        return getattr(self, "_box_shape", "rectangle")

    def set_open_span(self, span: Optional[tuple]) -> None:
        """Open only part of the rail, (lo, hi) [m from the start, within rail_min_m..rail_max_m], for this
        trial; None opens all of it. Call after start() (which reopens the whole rail) and before
        enable_motion(). Off a rail it does nothing."""
        if self._rail is None:
            return
        if span is None:
            self._open = None
            return
        lo, hi = float(span[0]), float(span[1])
        lo, hi = max(lo, self._rail[1]), min(hi, self._rail[2])
        if lo > hi:
            raise ValueError(f"open span {span!r} is outside the rail {self._rail[1]:+.3f}..{self._rail[2]:+.3f} m")
        self._open = (lo, hi)
        self._node.get_logger().info(f"Free move: rail open from {lo:+.3f} to {hi:+.3f} m this trial.")

    def report_commands_to(self, fn) -> None:
        """Report every equilibrium as it is published, [m, base frame] (actions/command_watch.py)."""
        self._command_log = fn

    # ------------------------------------------------------------------ outputs
    def max_excursion_m(self) -> float:
        """Farthest the arm has been moved from where it was at the go cue [m] (the response time-out)."""
        return self._max_exc

    def rail_ends(self) -> Optional[tuple]:
        """(rail_min_m, rail_max_m) from the start, or None off a rail (Free Move). The whole rail, even when
        set_open_span() has closed part of it."""
        return None if self._rail is None else (self._rail[1], self._rail[2])

    def shape(self) -> str:
        """free_move.rail_axis: none | x | y | z | frontal | rays | switch | maze | chain (helpers/rail_shapes.py)."""
        return self._shape

    def rays(self) -> Tuple[list, float]:
        """The asterisk's ray angles [deg] and length [m] (rail_axis rays), else ([], 0)."""
        return list(self._ray_degs), self._ray_len

    def ray_position(self) -> Optional[Tuple[int, float]]:
        """Which ray the arm is on and how far along it [m], where it would rest; None off the asterisk."""
        p = self.rest_offset_from_anchor()
        if p is None or self._rays is None:
            return None
        _, i, t = rail_shapes.on_rays(rail_shapes.on_plane(p, self._plane_n), self._rays, self._ray_len, self._ray_zone)
        return i, t

    def rest_offset_from_anchor(self) -> Optional[np.ndarray]:
        """Where the arm would rest (measured + the resting sag found at the tare), from the start [m]."""
        if not self._active or self._anchor is None or self._p_meas is None:
            return None
        return self._p_meas + self._rest_offset - self._anchor[0:3, 3]

    def rail_axis(self) -> Optional[str]:
        """The rail's base axis ("x" | "y" | "z"), or None off a rail (Free Move)."""
        return None if self._rail is None else "xyz"[int(np.argmax(self._rail[0]))]

    def rail_position(self) -> Optional[float]:
        """Where the arm is along the rail, from the start [m] (+ toward rail_max_m), or None before it has
        anchored / off a rail. The arm is taken where it would REST (measured + the resting sag found at the
        tare), the same reference the rail ends clamp the equilibrium to -- so the centre reads ~0 at rest."""
        if self._rail is None or not self._active or self._anchor is None or self._p_meas is None:
            return None
        return float((self._p_meas + self._rest_offset - self._anchor[0:3, 3]) @ self._rail[0])

    def offset_from_anchor(self) -> Optional[np.ndarray]:
        if not self._active or self._anchor is None or self._p_meas is None:
            return None
        return self._p_meas - self._anchor[0:3, 3]

    def record_extra_header(self):
        """The trial file's columns this writes (helpers/recording_schema.admittance_columns)."""
        return recording_schema.admittance_columns(getattr(self, "_shape", None))

    def record_extra(self, measured_T):
        """The equilibrium from the start, the force that moved it; the maze: the path the equilibrium is on (0 =
        the route, k = dead end k) and how far along it [m]; Chained Reaches the same on its track (blank when free)."""
        n_maze = len(recording_schema.TRACK) if getattr(self, "_shape", None) in rail_shapes.TRACKED_SHAPES else 0
        if self._anchor is None or self._eq is None:
            return [float("nan")] * (len(recording_schema.ADMITTANCE) + n_maze)
        d = self._eq - self._anchor[0:3, 3]
        out = [round(float(v), 5) for v in d] + [round(float(v), 3) for v in self._step.f_used]
        if n_maze:
            out += [self._track.path(), round(self._track.s(), 4)] if self._track is not None else [float("nan")] * 2
        return out

    # ------------------------------------------------------------------ loop
    def _hand_force(self, msg: LBRState, q: np.ndarray, T: np.ndarray) -> Optional[np.ndarray]:
        """The force the hand applies to the tool, base frame [N], or None without a valid torque reading
        (helpers/hand_force.py)."""
        self._tau_ext = np.array(msg.external_torque, dtype=float)     # for the debug line
        return self._hand.measure(self._tau_ext, q)

    def _new_reading(self, msg: LBRState) -> bool:
        """False for a state whose cabinet time stamp is the previous one's: the same reading again."""
        stamp = reading_stamp(msg)
        if stamp is None:                            # no stamp to tell them apart
            return True
        if stamp == self._last_stamp:
            return False
        self._last_stamp = stamp
        return True

    def _on_state(self, msg: LBRState) -> None:
        q = np.array(msg.measured_joint_position, dtype=float)
        if not np.all(np.isfinite(q)):
            return
        T = self._fk(q)
        self._q_last = q
        self._p_meas = T[0:3, 3].copy()
        if not self._active:
            return
        if self._anchor is None:
            # Anchor on the COMMANDED pose where there is one: the arm rests a few mm below it under
            # the gravity residual, and anchoring on the measured pose would lower the hold by that much.
            q_cmd = np.array(msg.commanded_joint_position, dtype=float)
            use_cmd = np.all(np.isfinite(q_cmd)) and np.any(q_cmd != 0.0)
            self._anchor = self._fk(q_cmd) if use_cmd else T.copy()
            self._eq = self._anchor[0:3, 3].copy()
            self._node.get_logger().info(f"Free move anchored at EE {np.round(self._eq, 3)}")

        now = time.monotonic()
        dt = 0.0 if self._t_prev is None else min(max(now - self._t_prev, 0.0), 0.05)
        self._t_prev = now
        f_meas = self._hand_force(msg, q, T)
        f_base = np.zeros(3) if f_meas is None else f_meas   # moving: no valid reading, no force (as before)

        if not self._moving:
            # The tare and the calibration take valid, distinct readings only: a missing torque estimate is not
            # a hand at rest (tare_check.calibrate then refuses a hold its valid readings do not cover).
            if f_meas is None:
                self._cal_invalid += self._calibrating
            elif self._new_reading(msg):
                if self._calibrating:
                    self._cal_samples.append((now - self._t_start, f_meas))
                    self._cal_stamps.append(reading_stamp(msg))
                if now - self._t_start <= max(self._tare_sec, 0.1) or not self._tare_samples:
                    self._tare_samples.append(f_meas)
            self._publish(self._eq)
            return

        if self._p_go is not None:
            self._max_exc = max(self._max_exc, float(np.linalg.norm(self._p_meas - self._p_go)))
            if self._moved_cb is not None and self._max_exc >= self._moved_cb[0]:
                callback, self._moved_cb = self._moved_cb[1], None
                callback()
        k = 1.0 if self._feel.tau <= 0.0 or dt <= 0.0 else dt / (self._feel.tau + dt)
        self._f_hand += k * ((f_base - self._tare) - self._f_hand)
        if self._disp is not None:                        # a jump: the equilibrium is driven
            self._step.follow_arm(self._p_meas, dt)       # the arm's speed stays measured tick by tick
            self._displace_tick(now)
            return
        geom, box = self._geom(), self._box_now()

        def bound(xyz, hint=None, commit=True):
            return maths.bound(xyz, geom, box, self._floor, self._anchor, hint, commit)
        self._eq = self._step.tick(self._eq, self._p_meas, f_base - self._tare, dt, now, lambda: self._push_velocity(now),
                                   shape=geom, bound=bound, rest_offset=self._rest_offset, leash=self._leash,
                                   centre=self._centre)
        self._publish(self._eq)

        if self._debug and self._step.pushing and self._dbg.tick(max(dt, 1e-3)):
            self._node.get_logger().info(
                f"free move: F={np.round(self._step.f_used, 1)} N  v={np.round(self._step.v_cmd, 3)} m/s  "
                + (f"spring={np.round(self._step.f_spring, 1)} N  " if self._step.spring.on else "")
                + f"tau_ext={np.round(getattr(self, '_tau_ext', np.zeros(7)), 2)} Nm  "
                + f"q4={np.degrees(self._q_last[3]):.1f} deg  "
                f"eq-start={np.round(self._eq - self._anchor[0:3, 3], 3)} m")

    def _displace_tick(self, now: float) -> None:
        """One step of displace(): the equilibrium on its minimum-jerk path; at the end, hand back to the
        admittance from rest (no speed carried over) and call on_done."""
        eq0, off, t0, dur, on_done = self._disp
        s = (now - t0) / dur
        self._eq = self._bound(eq0 + off * min_jerk(s))
        self._publish(self._eq)
        if s < 1.0:
            return
        self._disp = None
        self._step.after_displacement()
        if self._centre is not None:            # the elastic: centred where the jump put the apple, which is on the
            self._centre = self._eq.copy()      # shape, in the box or the open span and above the floor (every jump
                                                # tick is _bound), so a return can always reach it
        if on_done is not None:
            on_done()

    def _geom(self) -> maths.Free:
        """The shape in force (helpers/admittance_step.py): the rail (this trial's open part of it), the plane, the
        asterisk, the maze or this trial's felt track, or free."""
        if self._rail is not None:
            return maths.Rail(*self._rail, self._open)
        if self._plane_n is None:
            return maths.Free()
        if self._track is not None:
            return maths.Track(self._plane_n, self._track)
        if self._rays is not None:
            return maths.Rays(self._plane_n, self._rays, self._ray_len, self._ray_zone)
        return maths.Plane(self._plane_n)

    def _box_now(self) -> Optional[maths.Box]:
        if self._box is None:
            return None
        return maths.Box(self._box[0], self._box[1], getattr(self, "_box_shape", "rectangle"), self._plane_n is not None)

    def _hint(self):
        step = getattr(self, "_step", None)
        return None if step is None else step.hint

    def _bound(self, xyz: np.ndarray, commit: bool = True) -> np.ndarray:
        """xyz kept where the equilibrium may be: on the rail (or in the box), then above the floor. commit False:
        only look (the maze's edge the equilibrium is on stays)."""
        return maths.bound(xyz, self._geom(), self._box_now(), self._floor, self._anchor, self._hint(), commit)

    def _on_rail(self, xyz: np.ndarray, commit: bool = True) -> np.ndarray:
        """xyz moved onto the rail -- the nearest point of the line through the start, within its ends (or
        within this trial's open span). The maze: onto the edge the arm is on, or across a junction into the
        branch the push points into (helpers/maze_gen.MazeTrack)."""
        return self._geom().onto(xyz, self._anchor[0:3, 3], self._hint(), commit)

    def _publish(self, xyz: np.ndarray) -> None:
        from scipy.spatial.transform import Rotation as R
        cmd = PoseStamped()
        cmd.header.frame_id = self.base_link
        cmd.header.stamp = self._node.get_clock().now().to_msg()
        cmd.pose.position.x, cmd.pose.position.y, cmd.pose.position.z = (float(v) for v in xyz)
        qx, qy, qz, qw = R.from_matrix(self._anchor[0:3, 0:3]).as_quat()
        cmd.pose.orientation.x, cmd.pose.orientation.y = float(qx), float(qy)
        cmd.pose.orientation.z, cmd.pose.orientation.w = float(qz), float(qw)
        self._pub.publish(cmd)
        if self._command_log is not None:
            self._command_log(xyz)

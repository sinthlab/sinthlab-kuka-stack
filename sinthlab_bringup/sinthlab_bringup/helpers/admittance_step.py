"""The admittance's per-tick maths, without ROS: how the hand's force moves the equilibrium (actions/admittance_move.py
has the why of each part, in its module doc).

    Feel                  the feel settings (free_move.*: damping, threshold, speed and acceleration limits, ...)
    Spring                the elastic (free_move.spring.*): harder to move the farther from the start, off by default
    Free, Rail, Plane, Rays, Track
                          one small object per rail shape (helpers/rail_shapes.py): which part of a force counts
                          (force, push_force) and where on the shape a point is held (onto)
    Box                   Free Move's box (helpers/free_move_box.py), a rectangle or the ellipse inside it
    bound()               a point held on the shape, in the box and above the floor
    Step                  the state that carries from tick to tick, and tick(): one robot state's step

THE ELASTIC (Spring). A virtual spring toward the trial's start: v = (F - k x) / damping, with x how far the
equilibrium is from the start along the shape (along the rail, in the plane or the box, along the maze's path back to
its start) and k the stiffness. Holding the apple still x from the start takes k x; pushing it on takes more. It only
ever resists: while a hand holds the apple the spring never moves it back toward the start faster than the hand
itself does (it only slows the hand), and after a let-go it takes the apple back at most return_speed (0: never, so a
let-go apple stays where it is); it never moves it past the start. The cap bounds the spring's speed, not its
force, so a hand holding the apple out feels the whole k x however low the cap is. It acts on the equilibrium the node
integrates, not on the measured arm, so it adds no delay to the loop through the hand.

The node (AdmittanceMoveAction) owns the rest: the robot state and the hand-force estimate, the tare, the jump
(displace) and the bump's timing (push), and publishing the equilibrium.

Positions are absolute [m, base frame]; `a` is the start (the trial's anchor), the origin of the rails, rays, tracks
and box.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional, Tuple

import numpy as np

from sinthlab_bringup.helpers import forage, rail_shapes

HOLD_FRACTION = 0.5     # once moving, the force counts down to this fraction of deadband_n (resting noise ~1.25 N p90)
HOLD_SEC = 0.3          # ...for at most this long at a time below deadband_n
RELEASE_SEC = 0.1       # the force must stay under that this long to count as letting go
GLIDE_TAU_SEC = 0.08    # the equilibrium glides onto the arm with this time constant, never in one step
SETTLE_SEC = 0.3        # after letting go: the longest the equilibrium follows the arm while it glides to a stop
SETTLED_MPS = 0.01      # ...or until the arm is slower than this, with the equilibrium on it
TRAIL_MPS = 0.10        # the trail acts while the arm moves faster than this along the push (a resting hand's bob peaked at 0.08)
ARM_V_TAU_SEC = 0.03    # smoothing of the arm's velocity for that test (the 10 ms differences are noisy)


# ---------------------------------------------------------------- the feel
@dataclass
class Feel:
    damping: float = 50.0          # N s/m: v = F / damping
    deadband: float = 2.5          # N: the threshold to start
    max_speed: float = 0.0         # m/s, 0 = no cap
    accel: float = 0.0             # m/s^2, 0 = off
    tau: float = 0.0               # s: the force filter's time constant
    trail: float = 0.0             # m: how far the equilibrium may trail where the arm would rest, along a push
    low_force: float = 0.0         # N: below this the damping rises ...
    low_damping: float = 50.0      # N s/m: ... to this at the threshold

    def damping_for(self, mag: float) -> float:
        """damping from low_force up; below, rising linearly to low_damping at the threshold."""
        span = self.low_force - self.deadband
        if span <= 0.0 or mag >= self.low_force:
            return self.damping
        return self.damping + (self.low_damping - self.damping) * min(1.0, (self.low_force - mag) / span)


def feel_from(get: Callable[[str], object], prefix: str = "free_move.") -> Feel:
    """The feel from parameter values (get(full name) -> value), as the node reads them at every trial boundary."""
    damping = max(1.0, float(get(prefix + "damping_ns_per_m")))
    return Feel(damping=damping, deadband=max(0.0, float(get(prefix + "deadband_n"))),
                max_speed=max(0.0, float(get(prefix + "max_speed_mps"))),
                accel=max(0.0, float(get(prefix + "accel_limit_mps2"))),
                tau=max(0.0, float(get(prefix + "force_filter_tau_sec"))),
                trail=max(0.0, float(get(prefix + "trail_m"))),
                low_force=max(0.0, float(get(prefix + "low_force_n"))),
                low_damping=max(damping, float(get(prefix + "low_force_damping_ns_per_m"))))


@dataclass
class Spring:
    enabled: bool = False
    stiffness: float = 0.0         # N/m: the force back toward the start per metre from it
    return_speed: float = 0.0      # m/s: the fastest the spring alone moves the apple back toward the start (0: never)
    # On a rail only: the stiffness on the rail_min_m side and on the rail_max_m side, in place of `stiffness` (the
    # Cued Reaches hard end, helpers/hard_end.py). None: the same both ways.
    ends: Optional[Tuple[float, float]] = None

    @property
    def on(self) -> bool:
        return self.enabled and (self.stiffness > 0.0 or (self.ends is not None and max(self.ends) > 0.0))

    def stiffness_at(self, shape: "Free", xyz: np.ndarray, centre: np.ndarray) -> float:
        """The stiffness where xyz is: on a rail with `ends`, that side's; else `stiffness`."""
        if self.ends is None or not isinstance(shape, Rail):
            return self.stiffness
        return self.ends[1] if float((np.asarray(xyz, dtype=float) - centre) @ shape.u) > 0.0 else self.ends[0]

    def record(self) -> dict:
        out = {"stiffness_n_per_m": self.stiffness, "return_speed_mps": self.return_speed}
        if self.ends is not None:
            out["ends_n_per_m"] = [float(k) for k in self.ends]
        return out


def _true(v) -> bool:
    return v if isinstance(v, bool) else str(v).strip().lower() in ("true", "1", "yes", "on")


# The elastic's ranges, the dashboard's (live_params.LIMITS uses these) and the node's: a hand-edited YAML or a
# `ros2 param set` is clamped to them too.
SPRING_MAX_N_PER_M = 400.0       # Apple Pluck's base: 40 N to hold the apple 10 cm out
SPRING_MAX_RETURN_MPS = 0.1


def spring_from(get: Callable[[str], object], prefix: str = "free_move.") -> Spring:
    """The elastic from parameter values (get(full name) -> value), read with the feel, clamped to its ranges."""
    p = prefix + "spring."
    return Spring(enabled=_true(get(p + "enabled")),
                  stiffness=min(SPRING_MAX_N_PER_M, max(0.0, float(get(p + "stiffness_n_per_m")))),
                  return_speed=min(SPRING_MAX_RETURN_MPS, max(0.0, float(get(p + "return_speed_mps")))))


# ---------------------------------------------------------------- the shapes
class Free:
    """rail_axis none: every direction."""
    plane_n: Optional[np.ndarray] = None
    along = "straight"            # how the spring measures the distance from the start (back)

    def force(self, f: np.ndarray) -> np.ndarray:
        """The part of the hand's force that moves the equilibrium."""
        return f

    def push_force(self, f: np.ndarray) -> np.ndarray:
        """The part of a bump's force (push) that counts."""
        return f

    def onto(self, xyz: np.ndarray, a: np.ndarray, hint=None, commit: bool = True) -> np.ndarray:
        """xyz held on the shape. hint: the maze's in-plane push at a junction; commit False: only look."""
        return xyz

    def back(self, xyz: np.ndarray, centre: np.ndarray) -> Tuple[float, np.ndarray]:
        """For the spring: how far xyz (on the shape) is from the centre [m], and the unit direction back toward it
        along the shape. Off a track both lie on the shape (a rail, the plane, one ray), so the straight line is the
        way back."""
        d = np.asarray(centre, dtype=float) - np.asarray(xyz, dtype=float)
        dist = float(np.linalg.norm(d))
        return (dist, d / dist) if dist > 1e-9 else (0.0, np.zeros(3))

    def home(self, xyz: np.ndarray, centre: np.ndarray) -> Tuple[float, np.ndarray, float, Optional[np.ndarray]]:
        """For a let-go apple: back()'s distance, the unit direction it goes, how far until it stops, and the push
        (hint) that takes it across a junction on the way, if any."""
        dist, u = self.back(xyz, centre)
        return dist, u, dist, None


class Rail(Free):
    """rail_axis x | y | z | switch: one base axis through the start, between lo and hi [m]; `open`, when set, the part
    of it open this trial (set_open_span)."""

    def __init__(self, u: np.ndarray, lo: float, hi: float, open_span: Optional[tuple] = None) -> None:
        self.u, self.lo, self.hi, self.open = u, lo, hi, open_span

    def force(self, f: np.ndarray) -> np.ndarray:
        return self.u * float(f @ self.u)

    push_force = force

    def onto(self, xyz, a, hint=None, commit=True):
        lo, hi = (self.lo, self.hi) if self.open is None else self.open
        return a + self.u * float(np.clip((np.asarray(xyz, dtype=float) - a) @ self.u, lo, hi))


class Plane(Free):
    """rail_axis frontal, or chain without a track: the plane facing the monkey."""

    def __init__(self, normal: np.ndarray = rail_shapes.FRONTAL_NORMAL) -> None:
        self.plane_n = normal

    def force(self, f):
        return rail_shapes.on_plane(f, self.plane_n)

    def push_force(self, f):
        return rail_shapes.on_plane(f, self.plane_n)

    def onto(self, xyz, a, hint=None, commit=True):
        return a + rail_shapes.on_plane(np.asarray(xyz, dtype=float) - a, self.plane_n)


class Rays(Plane):
    """rail_axis rays: an asterisk of rails from the start, in the plane (N-choice)."""

    def __init__(self, normal: np.ndarray, rays: np.ndarray, length: float, zone: float = 0.0) -> None:
        super().__init__(normal)
        self.rays, self.length, self.zone = rays, length, zone    # zone: the open junction's reach [m]

    def onto(self, xyz, a, hint=None, commit=True):
        d = rail_shapes.on_plane(np.asarray(xyz, dtype=float) - a, self.plane_n)
        return a + rail_shapes.on_rays(d, self.rays, self.length, self.zone)[0]


class Track(Plane):
    """rail_axis maze, or chain with this trial's felt track: the rails of a helpers/maze_gen.MazeTrack. Off a junction
    only the force along the rail counts."""

    along = "path"

    def __init__(self, normal: np.ndarray, track) -> None:
        super().__init__(normal)
        self.track = track

    def back(self, xyz, centre):
        """Along the maze's path: how far along it from its start the arm is (a dead end's distance counts from the
        start, through its junction), and the path's direction back toward the start where the arm is (on the bar at the
        head of a T, toward its middle). The centre is always the track's start."""
        return self.track.from_start(self._ab(xyz, centre)), np.r_[0.0, self.track.back()]

    def home(self, xyz, centre):
        """Back along the path, and at a fork on to the middle of the T's bar, where it stops (maze_gen, THE ELASTIC AT A
        T); never across any other junction."""
        ab = self._ab(xyz, centre)
        u, left = self.track.home(ab)
        return self.track.from_start(ab), np.r_[0.0, u], left, u if self.track.turns_onto_bar() else None

    def _ab(self, xyz, centre):
        return (np.asarray(xyz, dtype=float) - np.asarray(centre, dtype=float))[1:3]

    def force(self, f):
        f = rail_shapes.on_plane(f, self.plane_n)
        if not self.track.in_zone():
            u = np.r_[0.0, self.track.tangent()]
            f = u * float(f @ u)
        return f

    def onto(self, xyz, a, hint=None, commit=True):
        d = rail_shapes.on_plane(np.asarray(xyz, dtype=float) - a, self.plane_n)
        ab = self.track.project(d[1:3], hint, commit=commit)
        return a + np.array([0.0, ab[0], ab[1]])


class Box:
    """(lo, hi) offsets from the start [m, x y z]; shape ellipse: the ellipse (in the plane) or ellipsoid inscribed."""

    def __init__(self, lo, hi, shape: str = "rectangle", plane: bool = False) -> None:
        self.lo, self.hi, self.shape, self.plane = lo, hi, shape, plane

    def clamp(self, xyz: np.ndarray, a: np.ndarray) -> np.ndarray:
        d = np.clip(np.asarray(xyz, dtype=float) - a, self.lo, self.hi)
        if self.shape == "ellipse":
            d = forage.clamp_ellipse(d, self.lo, self.hi, forage.PLANE_DIMS if self.plane else forage.SPACE_DIMS)
        return a + d


def bound(xyz: np.ndarray, shape: Free, box: Optional[Box], floor, anchor: np.ndarray, hint=None,
          commit: bool = True) -> np.ndarray:
    """xyz kept where the equilibrium may be: on the shape (or in the box), then above the floor (helpers/floor.Floor).
    anchor: the start pose (4x4)."""
    xyz = shape.onto(xyz, anchor[0:3, 3], hint, commit)
    if box is not None:
        xyz = box.clamp(xyz, anchor[0:3, 3])
    return floor.clamp_xyz(xyz, anchor[0:3, 0:3])


# ---------------------------------------------------------------- one tick
class Step:
    """What carries from one tick to the next while the arm may move, and tick(). reset() at every trial's start."""

    def __init__(self, feel: Feel, spring: Optional[Spring] = None) -> None:
        self.feel = feel
        self.spring = spring or Spring()   # the elastic (off by default)
        self.f_used = np.zeros(3)          # the force that moved the equilibrium last tick (recorded)
        self.f_spring = np.zeros(3)        # the spring's force last tick, k x toward the start (the debug line)
        self.reset()

    def reset(self) -> None:
        self.f_filt = np.zeros(3)          # the hand's force along the shape, filtered
        self.v = np.zeros(3)               # the equilibrium's velocity (acceleration-limited)
        self.v_cmd = np.zeros(3)           # the velocity this tick asked for (the debug line)
        self.p_prev: Optional[np.ndarray] = None
        self.v_arm = np.zeros(3)           # the arm's velocity, smoothed (the trail)
        self.pushing = False
        self.quiet = 0.0                   # how long the force has been under the threshold
        self.low_t = 0.0                   # how long a moving hand has pushed under deadband
        self.settle_until = 0.0            # gliding to a stop after a let-go until this time
        self.hint: Optional[np.ndarray] = None   # the maze: the in-plane force that picks a branch at a junction
        self.vp_last = np.zeros(3)         # the push's velocity in the last step [m/s]

    def go(self) -> None:
        """At the go cue (enable_motion)."""
        self.pushing = False

    def after_displacement(self) -> None:
        """A jump is over: the admittance carries on from rest, no speed carried over."""
        self.v[:] = 0.0
        self.f_filt[:] = 0.0
        self.settle_until = 0.0
        self.quiet = self.low_t = 0.0

    def follow_arm(self, p_meas: np.ndarray, dt: float) -> float:
        """The arm's speed since the last tick [m/s]; updates its smoothed velocity (v_arm). Every tick the arm may
        move, a jump's (displace) included: a jump's ticks left out, the first tick after it took the whole jump
        for one tick's movement (about 10x the arm's speed, for the next ~50 ms of v_arm)."""
        speed = (float(np.linalg.norm(p_meas - self.p_prev)) / dt
                 if self.p_prev is not None and dt > 0.0 else 0.0)
        if self.p_prev is not None and dt > 0.0:
            self.v_arm += min(1.0, dt / ARM_V_TAU_SEC) * ((p_meas - self.p_prev) / dt - self.v_arm)
        self.p_prev = p_meas.copy()
        return speed

    def threshold(self, f: np.ndarray) -> np.ndarray:
        """At rest: zero below the dead band, the FULL force from twice the dead band, a linear ramp between. Moving:
        the full force, and down to HOLD_FRACTION of the dead band for up to HOLD_SEC at a time."""
        mag = float(np.linalg.norm(f))
        deadband = self.feel.deadband
        if deadband <= 0.0:
            return f
        if self.pushing and (mag >= deadband or (mag >= HOLD_FRACTION * deadband and self.low_t < HOLD_SEC)):
            return f
        if mag <= deadband:
            return np.zeros(3)
        return f * min(1.0, (mag - deadband) / deadband)

    def _spring_pull(self, eq: np.ndarray, centre: Optional[np.ndarray], shape: Free, damping: float,
                     dt: float, way: Optional[tuple] = None) -> Tuple[float, np.ndarray]:
        """The spring's speed back toward the start, uncapped (k x / damping, never past the start in one tick), and
        that direction; (0, zeros) with the spring off. way: (distance, direction, how far it may go), in place of
        back()'s (a let-go apple's, home()). Sets f_spring."""
        self.f_spring = np.zeros(3)
        if centre is None or not self.spring.on:
            return 0.0, np.zeros(3)
        dist, u = shape.back(eq, centre) if way is None else way[:2]
        if dist <= 0.0 or not np.any(u):
            return 0.0, np.zeros(3)
        k = self.spring.stiffness_at(shape, eq, centre)
        self.f_spring = k * dist * u
        pull = k * dist / damping
        if dt > 0.0:
            pull = min(pull, (dist if way is None else way[2]) / dt)
        return pull, u

    def _with_spring(self, v_hand: np.ndarray, eq: np.ndarray, centre, shape: Free, damping: float,
                     dt: float) -> np.ndarray:
        """The hand's velocity with the spring's added: v = (F - k x) / damping. Back toward the start it is capped at
        the hand's own speed that way (0 for a hand pushing out or holding still): a hand holding the apple against
        the spring holds it still even if it gives a little less than k x, and a hand bringing it back is neither
        slowed nor sped up. The spring resists in full but never pulls the apple back out of a holding hand: that
        made a hand holding still against it bounce (rig, 2026-12-14). return_speed applies only with no hand on the
        apple (_relax). Only while the hand's force counts (f_used): with none, the spring waits for the let-go's
        glide to end (_relax)."""
        pull, u = self._spring_pull(eq, centre, shape, damping, dt)
        if pull <= 0.0:
            return v_hand
        if not np.any(self.f_used):
            # The hand's force counts for nothing: a let-go not yet confirmed (RELEASE_SEC) or a moving hand's dip.
            # The spring does not move the apple back then: a let-go coasts and glides to a stop first, as without it,
            # and the return (_relax) starts only after that.
            return v_hand
        v = v_hand + pull * u
        over = float(v @ u) - max(0.0, float(v_hand @ u))
        return v - over * u if over > 0.0 else v

    def _relax(self, eq: np.ndarray, p_meas: np.ndarray, centre, shape: Free, bound: Callable[..., np.ndarray],
               dt: float, leash: float) -> np.ndarray:
        """No hand on the apple (the force under the threshold, not gliding to a stop): the spring alone takes it back
        toward the start, at most return_speed, under the acceleration limit; with return_speed 0 it stays. In a maze
        it stops at the first fork behind it, in the middle of the T's bar (Track.home)."""
        way = shape.home(eq, centre) if centre is not None and self.spring.on else None
        pull, u = self._spring_pull(eq, centre, shape, self.feel.damping_for(0.0), dt, way)
        if pull <= 0.0 or self.spring.return_speed <= 0.0 or dt <= 0.0:
            if centre is not None and self.spring.on:
                self.v[:] = 0.0           # at the start, or a spring that never moves it back: it holds
            return eq
        v = min(pull, self.spring.return_speed) * u
        if self.feel.accel > 0.0:
            dv = v - self.v
            step = float(np.linalg.norm(dv))
            if step > self.feel.accel * dt:
                v = self.v + dv * (self.feel.accel * dt / step)
        if not np.any(v):
            self.v[:] = 0.0
            return eq
        new = eq + v * dt
        lead = new - p_meas
        dist = float(np.linalg.norm(lead))
        if dist > leash:
            new = p_meas + lead * (leash / dist)
        new = bound(new, hint=self.hint if way[3] is None else way[3])
        self.v = (new - eq) / dt
        return new

    def tick(self, eq: np.ndarray, p_meas: np.ndarray, f: np.ndarray, dt: float, now: float,
             push: Callable[[], np.ndarray], *, shape: Free, bound: Callable[..., np.ndarray], rest_offset: np.ndarray,
             leash: float, centre: Optional[np.ndarray] = None) -> np.ndarray:
        """The next equilibrium. eq: this one; p_meas: the arm; f: the hand's force, tared [N]; push(): a bump's
        velocity this step, zeros without one (it may end the bump); bound(xyz, hint=..., commit=...): bound() for
        this trial; rest_offset: equilibrium - arm at rest (the gravity sag); leash: leash_m; centre: where the
        spring pulls toward (the trial's start), None: no spring."""
        feel = self.feel
        # Force -> velocity.
        f = shape.force(f)
        k = 1.0 if feel.tau <= 0.0 or dt <= 0.0 else dt / (feel.tau + dt)
        self.f_filt += k * (f - self.f_filt)
        low = self.pushing and float(np.linalg.norm(self.f_filt)) < feel.deadband
        self.low_t = self.low_t + dt if low else 0.0      # how long a moving hand has been under it
        self.f_used = self.threshold(self.f_filt)
        if isinstance(shape, Track):                      # a junction's branch: the one the push points into
            # Only a push that moves the arm (over the threshold): a resting hand never turns it into a branch.
            self.hint = self.f_filt[1:3].copy() if np.any(self.f_used) else None

        # Let go: glide to a stop, then hold.
        arm_speed = self.follow_arm(p_meas, dt)
        # Released = the force under the threshold for RELEASE_SEC. (Half the threshold was tried: after a
        # let-go the reading hovers at 1-2.5 N, so it fired late on half the let-gos, after the run-on.)
        self.quiet = self.quiet + dt if self.pushing and not np.any(self.f_used) else 0.0
        if self.pushing and self.quiet >= RELEASE_SEC:
            self.pushing = False
            self.v[:] = 0.0
            self.vp_last[:] = 0.0           # the speed is reset whole: no push part left in it either
            self.settle_until = now + SETTLE_SEC
        vp = push()
        push_on = bool(np.any(vp))
        vp_prev, self.vp_last = self.vp_last, vp          # every step, the holding one included
        if not self.pushing:
            if not np.any(self.f_used) and not push_on:
                if now < self.settle_until:
                    target = bound(p_meas + rest_offset, hint=self.hint, commit=False)
                    eq = eq + min(1.0, dt / GLIDE_TAU_SEC) * (target - eq)
                    if isinstance(shape, Track):          # a blend of two maze points is off a curve: back onto it
                        eq = bound(eq, hint=self.hint)
                    if arm_speed < SETTLED_MPS and float(np.linalg.norm(target - eq)) < 1e-3:
                        self.settle_until = 0.0
                    return eq
                return self._relax(eq, p_meas, centre, shape, bound, dt, leash)
            self.pushing = True
            self.settle_until = 0.0

        damping = feel.damping_for(float(np.linalg.norm(self.f_used)))
        v = self._with_spring(self.f_used / damping, eq, centre, shape, damping, dt)
        speed = float(np.linalg.norm(v))
        if speed > feel.max_speed > 0.0:
            v *= feel.max_speed / speed
        if feel.accel > 0.0 and dt > 0.0:                 # smooth: the speed changes at most accel * dt
            base = self.v - vp_prev                       # the hand's own part of the last step's speed
            dv = v - base
            step = float(np.linalg.norm(dv))
            if step > feel.accel * dt:
                v = base + dv * (feel.accel * dt / step)
        if push_on:                                       # the push: linear, on top of the hand's part
            v = v + vp
            speed = float(np.linalg.norm(v))
            if speed > feel.max_speed > 0.0:
                v *= feel.max_speed / speed
        self.v_cmd = v

        new = eq + v * dt
        lead = new - p_meas                               # leash: never far ahead of the arm
        dist = float(np.linalg.norm(lead))
        if dist > leash:
            new = p_meas + lead * (leash / dist)
        # Trail: never more than trail behind where the arm would rest, along the push, while the hand moves the arm
        # faster than TRAIL_MPS along it. Not slower: a resting hand's bob stays under it, and trailing that would let
        # the hand's weight carry the arm.
        f_mag = float(np.linalg.norm(self.f_used))
        u = self.f_used / f_mag if f_mag > 0.0 else None
        if u is not None and float(self.v_arm @ u) > TRAIL_MPS:
            # Measured from where the arm would rest ON the rail and ABOVE the floor: a push down at the floor sinks
            # the arm itself below it, and trailing that point pulled the equilibrium down along the push -- the
            # floor then took back only the drop, and the push's forward part was left as a jump ahead (2.6 cm in
            # 60 ms in the 10 Nov Free Move run).
            rest = bound(p_meas + rest_offset, hint=self.hint, commit=False)
            behind = float((rest - new) @ u) - feel.trail
            if behind > 0.0:
                new = new + u * behind
        # The rail or the box, then the floor: clamp the integrated equilibrium itself, so a push past a rail end, a
        # box face or down at the floor winds nothing up and the arm comes away from it at once.
        new = bound(new, hint=self.hint)
        # Remember the speed actually applied (after the leash and the trail), so a held-back equilibrium does not
        # build up speed it would release as a lurch -- capped at max_speed, so the speed of a hand dragging it is
        # not carried on, ahead of the arm, once the hand eases off.
        if dt > 0.0:
            self.v = (new - eq) / dt
            applied = float(np.linalg.norm(self.v))
            if applied > feel.max_speed > 0.0:
                self.v *= feel.max_speed / applied
        else:
            self.v = v
        return new

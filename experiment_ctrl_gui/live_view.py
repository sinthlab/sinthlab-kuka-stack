"""The live view: the running experiment's bounds, drawn from its own parameters, and the arm in them.

Read-only and dashboard-side: it listens (the measured joints on lbr_state, the CLIK's target_frame) and
reads the run's parameters; nothing in the experiments changes for it.

    geometry   the bounds, in the base frame [m], built from the parameters the run uses (the dashboard's
               copy, with the live values the orchestrator reports): see SHAPES below
    anchor     where the experiment's start-relative bounds sit: the start pose's end effector until the
               trial is armed, then where the arm was at that moment -- the experiments anchor on the arm
               around then (at the tare), so the drawing can sit a few mm off theirs
    live       the end effector (forward kinematics of the measured joints), the pull point (the CLIK
               target, where there is one), the phase

SHAPES (each a dict, positions in the base frame [m]):
    box      min, max: [x, y, z], a None side is open (Free Move's box, a forage arena)
    seg      a, b: a line (a rail, a zero-width maze rail)
    poly     pts: a polyline (a rounded maze corner)
    sphere   c, r: a sphere (a threshold, the safety distance) -- a circle in both views
    vcyl     c: [x, y], r: a vertical cylinder -- a circle in the top view
    zline    z: a height (the floor and its trip line) -- the front view only
    marker   p, r: a point with a radius (start, goal, rail end)
Each also has role (how it is drawn), label and, where the view lights it, id; a shape of one route of several
(Chained Reaches' legs and goals) has route, and the page draws only this trial's route in full.

Which shapes a task has: its drawing (DRAWINGS below), named in its file in sinthlab_bringup/helpers/tasks/
(TaskSpec.live_view); the floor, the start and the safety distance are every task's.
"""
from __future__ import annotations

import math
import time
from typing import Dict, List, Optional

import numpy as np

import experiments as ex  # also puts sinthlab_bringup on sys.path
import kinematics
from sinthlab_bringup.helpers.floor import reference_drop
from sinthlab_bringup.helpers.free_move_box import box_bounds
from sinthlab_bringup.helpers import free_reach
from sinthlab_bringup.helpers import chain_reach
from sinthlab_bringup.helpers import forage
from sinthlab_bringup.helpers import maze_gen
from sinthlab_bringup.helpers import switch_rails
from sinthlab_bringup.helpers.rail_shapes import (direction_name, frontal_dir as rail_dir, junction_outline,  # noqa: E402
                                                  layout_degs)

# Without a robot model (demo without ROS): the pre-training start, tool along +X.
NOMINAL_START = np.array([0.38, 0.006, 1.029])
NOMINAL_R = np.array([[0.096, -0.032, 0.995], [0.02, 0.999, 0.03], [-0.995, 0.017, 0.097]])
AXES = {"x": 0, "y": 1, "z": 2}
END_NAMES = {"z": ("down", "up"), "y": ("left", "right")}               # as actions/centre_out.py
STALE_SEC = 1.0


def _safety_distance(p: dict) -> float:
    for k, v in p.items():
        if k.endswith("_safety.max_displacement_m"):
            return float(v)
    return 0.0


class LiveView:
    def __init__(self, bridge) -> None:
        self._bridge = bridge
        self._key: Optional[str] = None
        self._params: Dict[str, object] = {}
        self._anchor: Optional[np.ndarray] = None
        self._trial = None
        self._armed_trial = None
        self._version = 0
        self._geometry: Optional[dict] = None
        # This trial so far, from the phases as they come (the page may open mid-trial):
        self._target = None                     # centre-out: the goal end ("either" or a name)
        self._reached = None                    # centre-out: the end reached

    # ------------------------------------------------------------------ the start and the anchor

    def _start(self):
        """(position, rotation) of the start pose's end effector, and whether it is the real model's."""
        q = self._params.get(ex.START_POSE)
        T = kinematics.ee_pose(np.radians(np.asarray(q, dtype=float))) if q is not None else None
        if T is None:
            return NOMINAL_START.copy(), NOMINAL_R, False
        return T[:3, 3].copy(), T[:3, :3], True

    def _ee(self) -> Optional[np.ndarray]:
        """The end effector now [m], base frame, or None (no fresh state)."""
        live = self._bridge.live() if hasattr(self._bridge, "live") else None
        if not live:
            return None
        if "offset" in live:                          # demo: an offset from the anchor
            return self.anchor() + np.asarray(live["offset"], dtype=float)
        if live.get("q") is None or time.time() - live.get("q_t", 0.0) > STALE_SEC:
            return None
        T = kinematics.ee_pose(live["q"])
        return None if T is None else T[:3, 3].copy()

    def anchor(self) -> np.ndarray:
        return self._anchor if self._anchor is not None else self._start()[0]

    def update(self, key: Optional[str], params: Dict[str, object], status: Optional[dict]) -> None:
        """Call on every status: follows the running experiment and re-anchors once per trial, at armed."""
        merged = dict(params)
        if status and isinstance(status.get("live"), dict):
            merged.update(status["live"])
        info = status.get("info") if status else None
        hard = info.get("hard_end") if isinstance(info, dict) else None
        if isinstance(hard, dict) and hard.get("end"):
            merged["_hard_end"] = hard["end"]              # Cued Reaches' hard end this trial (its block)
        changed = key != self._key or merged != self._params
        if key != self._key:
            self._anchor, self._trial, self._armed_trial = None, None, None
        self._key, self._params = key, merged
        trial = status.get("trial") if status else None
        phase = status.get("phase") if status else None
        if trial != self._trial:
            self._trial = trial
            self._target, self._reached = None, None
            if self._anchor is not None:
                self._anchor, changed = None, True
        arg = status.get("phase_arg") if status else None
        if phase == "target":
            self._target = arg
        elif phase in ("reach", "reach_wrong"):
            self._reached = arg
        if phase == "armed" and self._armed_trial != trial:
            ee = self._ee()
            if ee is not None:
                self._anchor, self._armed_trial, changed = ee, trial, True
        if changed or self._geometry is None:
            self._geometry = self._build() if key else None
            self._version += 1

    # ------------------------------------------------------------------ the bounds

    def _build(self) -> dict:
        p = self._params
        start, R, real = self._start()
        a = self.anchor()
        shapes: List[dict] = []
        add = shapes.append

        # Every experiment: the floor (for the flange, at the start's orientation), its trip line, the start.
        if "floor.height_m" in p:
            ref = str(p.get("floor.reference", "apple_bottom"))
            z = float(p["floor.height_m"]) - reference_drop(R, ref)
            add({"kind": "zline", "z": z, "role": "floor",
                 "label": f"floor ({ref.replace('_', ' ')} at {float(p['floor.height_m']):.3f} m)"})
            add({"kind": "zline", "z": z - float(p.get("floor.trip_margin_m", 0.03)), "role": "trip",
                 "label": "safety trip below the floor"})
        add({"kind": "marker", "p": start.tolist(), "r": 0.006, "role": "start", "label": "start"})
        d = _safety_distance(p)
        if d > 0:
            add({"kind": "sphere", "c": a.tolist(), "r": d, "role": "trip", "label": f"safety distance {d:.2f} m"})

        spec = ex.tasks.BY_KEY.get(self._key)
        if spec is not None:
            draw(spec.live_view, p, a, add)
        return {"experiment": self._key, "shapes": shapes, "anchor": a.tolist(), "start": start.tolist(),
                "model": real, "version": self._version + 1}

    # ------------------------------------------------------------------ out

    def geometry(self) -> Optional[dict]:
        return self._geometry

    def live(self, status: Optional[dict]) -> dict:
        ee = self._ee() if self._key else None
        pull = None
        lv = self._bridge.live() if hasattr(self._bridge, "live") else None
        if lv:
            if lv.get("pull_offset") is not None:
                pull = (self.anchor() + np.asarray(lv["pull_offset"], dtype=float)).tolist()
            elif lv.get("pull") is not None and time.time() - lv.get("pull_t", 0.0) < STALE_SEC:
                pull = lv["pull"]
        return {"experiment": self._key, "version": self._version, "t": time.time(),
                "ee": None if ee is None else ee.tolist(), "pull": pull,
                "trial": status.get("trial") if status else None,
                "phase": status.get("phase") if status else None,
                "phase_arg": status.get("phase_arg") if status else None,
                "target": self._target, "reached": self._reached,
                # N-Choice: each end's reward probability now (the node's status), for the end labels
                "reward_p": status.get("reward_p") if status else None}


# ---------------------------------------------------------------------- each task's drawing (TaskSpec.live_view)
# p: the run's parameters (the dashboard's copy, with the live values); a: the anchor; add: takes one shape.

def _box(p, a, add, label="box") -> bool:
    try:
        lo, hi = box_bounds(p.__getitem__, "free_move.box.")
    except (KeyError, ValueError):
        return False
    add({"kind": "box", "min": (a + lo).tolist(), "max": (a + hi).tolist(), "role": "wall", "label": label})
    return True


def _rail(p, a, add) -> None:
    """A fixed rail, or the switchable one in force (rails.axis), with its ends where the centre-out reach scores."""
    got = switch_rails.effective(p)
    if got is None:
        return
    axis, lo, hi = got
    u = np.eye(3)[AXES[axis]]
    add({"kind": "seg", "a": (a + u * lo).tolist(), "b": (a + u * hi).tolist(), "role": "rail", "label": f"{axis} rail"})
    if p.get("centre_out.enabled"):
        tol = float(p.get("centre_out.end_tol_m", 0.02))
        names = END_NAMES.get(axis, ("min", "max"))
        hard = p.get("_hard_end")                          # the hard end this trial (hard_end.*), for the operator
        for name, x in zip(names, (lo, hi)):
            how = "" if hard not in names else ": hard" if name == hard else ": easy"
            add({"kind": "marker", "p": (a + u * x).tolist(), "r": tol, "role": "end", "id": f"end:{name}",
                 "label": f"{name} end{how}"})


def _free(p, a, add) -> None:
    """Free Move and the Reach Map: the box (free in 3-D or in the plane facing him), or a rail if one is set."""
    if str(p.get("free_move.rail_axis", "none")) in ("none", "frontal"):
        _box(p, a, add)
    else:
        _rail(p, a, add)


def _rule(p, a, add) -> None:
    """The colour rule: its rail, or with No rail the plane's box and where a choice is made (free_reach_m left or
    right)."""
    if str(p.get("free_move.rail_axis", "")) != "frontal":
        _rail(p, a, add)
        return
    _box(p, a, add)
    d = float(p.get("centre_out.free_reach_m", 0.12))
    for name, x in (("left", -d), ("right", d)):
        add({"kind": "marker", "p": (a + np.array([0.0, x, 0.0])).tolist(), "r": 0.01, "role": "end",
             "id": f"end:{name}", "label": f"{name}: a choice past here"})


def _rays(p, a, add) -> None:
    """N-choice: the asterisk of rails, each end marked by its direction."""
    degs = layout_degs(p.get("free_move.ray_layout", "2"), p.get("free_move.ray_rotated", False))
    length = float(p.get("free_move.ray_length_m", 0.07))
    for deg in degs:
        end = a + rail_dir(deg) * length
        add({"kind": "seg", "a": a.tolist(), "b": end.tolist(), "role": "rail", "label": f"{direction_name(deg)} rail"})
        add({"kind": "marker", "p": end.tolist(), "r": float(p.get("n_choice.end_tol_m", 0.015)), "role": "end",
             "id": f"end:{direction_name(deg)}", "label": f"{direction_name(deg)} end"})
    zone = float(p.get("free_move.ray_junction_m", 0.0))
    edge = junction_outline(np.array([rail_dir(deg) for deg in degs]), zone)
    if len(edge):               # the open junction: free in the plane, so a change of mind starts here
        add({"kind": "poly", "pts": (a + edge).tolist(), "role": "option", "label": "open junction"})


def _maze(p, a, add) -> None:
    """The generated maze: its rails, the goal and the dead ends (the run's seed)."""
    try:
        maze = maze_gen.maze_for(p, str(p.get("_subject", "")))
    except (KeyError, TypeError, ValueError):
        return
    on = lambda ab: (a + np.array([0.0, ab[0], ab[1]])).tolist()   # noqa: E731
    for e in maze.edges:
        add({"kind": "poly", "pts": [on(q) for q in e.pts], "role": "rail",
             "label": "route" if e.path == 0 else f"dead end {e.path}"})
    for kind, q in zip(maze.node_kind, maze.node_xy):
        if kind == "goal":
            add({"kind": "marker", "p": on(q), "r": float(p.get("maze.end_tol_m", 0.01)), "role": "goal",
                 "id": "goal", "label": "goal"})
        elif kind == "dead_end":
            add({"kind": "marker", "p": on(q), "r": 0.004, "role": "option", "label": "dead end"})


def _arena(p, a, add) -> None:
    """Foraging: the arena and today's zones (the same seed as the run's)."""
    try:
        lo, hi = box_bounds(p.__getitem__, "free_move.box.")
    except (KeyError, ValueError):
        return
    if str(p.get("free_move.box.shape", "rectangle")) == "ellipse":
        c, r = (lo + hi) / 2, (hi - lo) / 2
        ring = [(a + c + np.array([0.0, r[1] * math.cos(t), r[2] * math.sin(t)])).tolist()
                for t in np.linspace(0.0, 2 * math.pi, 61)]
        add({"kind": "poly", "pts": ring, "role": "wall", "label": "arena (ellipse)"})
    else:
        add({"kind": "box", "min": (a + lo).tolist(), "max": (a + hi).tolist(), "role": "wall", "label": "arena"})
    try:
        s = forage.settings_from(p.__getitem__)
        seed = s.seed or forage.day_seed(str(p.get("_subject", "")))
        for i, z in enumerate(forage.zones_for(s, seed)):
            add({"kind": "marker", "p": (a + z).tolist(), "r": s.zone_radius_m, "role": "end",
                 "id": f"zone:{i}", "label": f"zone {i + 1}"})
    except (KeyError, TypeError, ValueError):
        pass


def _chain(p, a, add) -> None:
    """Chained Reaches: the box, and every corner and goal a trial can use. Each leg and goal carries its route
    (`first`, or `first-turn` as the trial's target names it), so the page draws this trial's route in full and the
    others faint and unlabelled (rig results 2026-12-07, follow-up 9)."""
    if not _box(p, a, add):
        return
    try:
        s = chain_reach.settings_from(p.__getitem__)
    except (KeyError, TypeError, ValueError):
        return
    for first in s.first:
        if first not in chain_reach.DIRECTIONS:
            continue
        corner = a + free_reach.to_base(s.leg_m * free_reach.unit(first))
        add({"kind": "seg", "a": a.tolist(), "b": corner.tolist(), "role": "guide", "label": f"leg 1 {first}",
             "route": first})
        for turn in chain_reach.TURNS[first]:
            end = corner + free_reach.to_base(s.leg_m * free_reach.unit(turn))
            add({"kind": "seg", "a": corner.tolist(), "b": end.tolist(), "role": "guide",
                 "label": f"{first} then {turn}", "route": f"{first}-{turn}"})
            add({"kind": "marker", "p": end.tolist(), "r": 0.006, "role": "end",
                 "id": f"end:{first}-{turn}", "label": f"{first}-{turn}", "route": f"{first}-{turn}"})


def _free_reach(p, a, add) -> None:
    """Cued Reaches, free (3-D or frontal): the box, and where a reach ends."""
    _box(p, a, add)
    try:
        d = float(p["free_reach.distance_m"])
    except (KeyError, TypeError, ValueError):
        return
    ring = [(a + np.array([0.0, d * math.cos(t), d * math.sin(t)])).tolist() for t in np.linspace(0.0, 2 * math.pi, 49)]
    add({"kind": "poly", "pts": ring, "role": "rail", "label": f"a reach ends at {d * 100:.0f} cm"})
    for name in p.get("free_reach.directions") or []:
        if name in free_reach.DIRECTIONS:
            end = a + free_reach.to_base(d * free_reach.unit(name))
            add({"kind": "marker", "p": end.tolist(), "r": 0.01, "role": "end", "id": f"end:{name}",
                 "label": f"{name} target"})


# The drawings a task can name (helpers/tasks/base.LIVE_VIEWS).
DRAWINGS = {"free": _free, "rail": _rail, "rule": _rule, "rays": _rays, "maze": _maze, "arena": _arena,
            "chain": _chain, "free_reach": _free_reach}


def draw(name: str, p: Dict[str, object], a: np.ndarray, add) -> None:
    """The bounds of a task's drawing `name` (TaskSpec.live_view), from the run's parameters `p`, anchored at `a`."""
    DRAWINGS[name](p, a, add)

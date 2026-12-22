#!/usr/bin/env python3
"""Ring STATE cue for the free-move experiments -- e.g. the cued direction's arc green for the cue, the whole
ring white for the reward, dark between trials.

THE REWARD CUE is the same in every task: the whole ring in ring_cue.colours.reward (white), shown with
every reward that is actually given (reward()). Nothing else uses white, so it never looks like a cue.

Unlike VisualCue (a timed flash the board runs on a trigger), this sets what the ring SHOWS and it
stays that way until the next state. It is expressed as the board's `/arcs` request, each arc a first
pixel, a length and a colour:

    /arcs?arcs=45,15,0,255,0,0.15,15,0,255,0,0     the left and right arcs green
    /off                                            all dark

WHICH PIXELS FACE WHICH DIRECTION is the ring map every task shares (helpers/ring_map.py: ring_cue.led0_deg,
ring_cue.clockwise, ring_cue.arc_deg, per-run). The tasks name arcs, not pixels: a direction (up, right, down,
left), `all`, or an angle, so turning A7 at the start pose changes ring_cue.led0_deg and nothing else.

It goes out on whichever path `visual_cue.trigger` selects: over Wi-Fi as the request above, over the
serial link as the equivalent `ARC` / `OFF` command (visual_cue_serial.py). `visual_cue.enabled: false`
turns it off, like every other visual cue.

Parameters:
    ring_cue.lit             str[]  live: the arcs the go cue lights when the task does not say: all, or
                                    directions (the rails' and the cued tasks' own cues name theirs)
    ring_cue.colours.<state> int[]  live: [r, g, b] or [r, g, b, w] 0-255 for that state; a state with no
                                    colour, or "off", darkens the ring
    ring_cue.led0_deg, ring_cue.clockwise, ring_cue.arc_deg    per-run: the ring map (helpers/ring_map.py)
"""
from __future__ import annotations

from typing import Optional, Sequence, Tuple

from rclpy.node import Node as rclpyNode

from sinthlab_bringup.actions.visual_cue import VisualCue, colour_param
from sinthlab_bringup.helpers import ring_map
from sinthlab_bringup.helpers.node_utils import get_required_param

ALL = [ring_map.ALL]


class RingStateCue:
    def __init__(self, node: rclpyNode, *, param_prefix: str = "ring_cue") -> None:
        self._node = node
        self._p = param_prefix + "." if param_prefix and not param_prefix.endswith(".") else param_prefix
        self._state: Optional[str] = None
        self.reload()

    def reload(self) -> None:
        node = self._node
        self._enabled = bool(get_required_param(node, "visual_cue.enabled"))
        self._geo = ring_map.geometry(lambda name: get_required_param(node, self._p + name[len(ring_map.PREFIX):]))
        lit = [str(a).strip().lower() for a in get_required_param(node, self._p + "lit")]
        bad = ring_map.arc_problem(lit)
        if bad:
            raise ValueError(f"{self._p}lit: {bad}")
        self._lit = lit
        VisualCue.apply_brightness(node)       # visual_cue.brightness, sent once per change

    def _colour(self, state: str) -> Optional[Tuple[int, ...]]:
        raw = colour_param(self._node, f"{self._p}colours.{state}")
        if raw is None:
            return None
        try:
            vals = [max(0, min(255, int(v))) for v in raw]
        except (TypeError, ValueError):
            return None
        if len(vals) not in (3, 4):
            return None
        return tuple(vals + [0] * (4 - len(vals)))

    def path_for(self, state: str, arcs: Optional[Sequence[ring_map.Arc]] = None, scale: float = 1.0,
                 accent: Optional[Tuple[str, Sequence[ring_map.Arc]]] = None) -> str:
        """The board request for `state` (kept separate so it can be checked without a board). `arcs` lights
        those instead of ring_cue.lit (the centre-out task's cued end); `scale` (0-1) fades the state by lighting
        only that share of each arc's pixels, spread evenly and each in the full colour (Foraging's fading
        warm-zone cue): dimming the colour itself would lose its hue at a low visual_cue.brightness, where a
        channel has only a few whole steps (amber turned red, then off, on the rig 2026-12-14); `accent` (a state, its arcs) shows those of the lit arcs in that
        state's colour instead (Cued Reaches' hard end; a state with no colour: no accent)."""
        colour = self._colour(state) if state != "off" else None
        lit = list(self._lit if arcs is None else arcs)
        if colour is None or not any(colour) or not lit or scale <= 0.0:
            return "/off"
        other = self._colour(accent[0]) if accent and accent[0] != "off" else None
        marked = [a for a in accent[1] if a in lit] if other is not None else []
        return ring_map.arcs_path(self._geo, [(a, colour) for a in lit if a not in marked]
                                  + [(a, other) for a in marked], fraction=scale)

    def enabled(self) -> bool:
        return self._enabled

    def show(self, state: str, arcs: Optional[Sequence[ring_map.Arc]] = None, *, label: Optional[str] = None,
             scale: float = 1.0, accent: Optional[Tuple[str, Sequence[ring_map.Arc]]] = None) -> None:
        """Show the state on the selected arcs until the next cue (fainter by `scale`, 0-1, and `accent`: see
        path_for)."""
        self._state = state
        if not self._enabled:
            return
        try:
            sender = VisualCue.sender(self._node)
            if sender is not None:
                path = self.path_for(state, arcs, scale, accent)
                if label is None:
                    VisualCue.send(sender, path, f"ring_{state}")
                elif path != "/off":
                    VisualCue.send(sender, path, label)
        except Exception as exc:
            self._node.get_logger().warn(f"Ring cue '{state}' not sent: {exc}")

    def reward(self, *, label: Optional[str] = None) -> None:
        """The reward cue: the whole ring in ring_cue.colours.reward, until the next state."""
        self.show("reward", ALL, label=label)

    def state(self) -> Optional[str]:
        return self._state

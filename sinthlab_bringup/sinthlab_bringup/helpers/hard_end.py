"""The hard end (Cued Reaches on a rail, hard_end.*): one end of the rail stiffer than the other, swapped between blocks
with no signal. No ROS, unit-tested.

Each trial the elastic (helpers/admittance_step.Spring, free_move.spring.*) pulls the apple back toward the start
with a stiffness PER SIDE of the rail: the hard end's side hard_end.stiffness_n_per_m, the easy end's side the
elastic's own stiffness (free_move.spring.stiffness_n_per_m with free_move.spring.enabled, else none). With "Either
end" it is a choice between an easy and a hard reach; with a cued tab, a cued reach that is sometimes easy and
sometimes hard.

    hard_end.enabled            on / off (live, from the next trial; turning it on starts block 1)
    hard_end.stiffness_n_per_m  the hard end's side [N/m]
    hard_end.block_trials       the hard end swaps to the other end after this many trials, with nothing to tell
                                the monkey; a very long block keeps it at one end for the whole run
    hard_end.first              the hard end in block 1: random, or an end's name (left / right on a horizontal
                                rail, down / up on a vertical one; on switchable rails left = down, right = up)
    hard_end.cue                at the go cue the hard end's quarter lights in ring_cue.colours.hard instead of
                                the go colour (the easy end's stays green); off: felt only

A trial counts toward the block when its go cue is drawn (prepare()), whatever its outcome: an early touch never
gets there, a time-out does. The ends are kept by index (0 = the rail_min_m end, 1 = the rail_max_m end), so
switchable rails keep the block going when rails.axis changes.
"""
from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

PARAMS = ("hard_end.enabled", "hard_end.stiffness_n_per_m", "hard_end.block_trials", "hard_end.first",
          "hard_end.cue")
FIRST = ("random", "left", "right", "down", "up")
_INDEX = {"left": 0, "down": 0, "right": 1, "up": 1}


def _true(v) -> bool:
    return v if isinstance(v, bool) else str(v).strip().lower() in ("true", "1", "yes", "on")


@dataclass
class HardEndSettings:
    enabled: bool = False
    stiffness: float = 100.0
    block_trials: int = 20
    first: str = "random"
    cue: bool = False


def block_trials(value) -> Optional[int]:
    """hard_end.block_trials as a whole number of trials (at least 1), or None if it is not one (2.5, 0, "x")."""
    if isinstance(value, bool):
        return None
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return int(v) if v.is_integer() and v >= 1 else None


def settings_from(get) -> HardEndSettings:
    """HardEndSettings from parameter values (get(name) -> value)."""
    first = str(get("hard_end.first")).strip().lower()
    if first not in FIRST:
        raise ValueError(f"hard_end.first must be one of {list(FIRST)}, got {first!r}")
    block = block_trials(get("hard_end.block_trials"))
    if block is None:
        raise ValueError(f"hard_end.block_trials must be a whole number of trials, at least 1, got "
                         f"{get('hard_end.block_trials')!r}")
    return HardEndSettings(enabled=_true(get("hard_end.enabled")),
                           stiffness=max(0.0, float(get("hard_end.stiffness_n_per_m"))),
                           block_trials=block, first=first, cue=_true(get("hard_end.cue")))


class HardEndBlocks:
    """Which end is hard, trial by trial."""

    def __init__(self, rng: Optional[random.Random] = None) -> None:
        self._rng = rng or random
        self.settings = HardEndSettings()
        self.block = 0                     # 0 until the first trial; then 1, 2, ...
        self.trial_in_block = 0
        self.hard: Optional[int] = None    # 0 = the rail_min_m end, 1 = the rail_max_m end

    def configure(self, s: HardEndSettings) -> None:
        """New settings (at a trial boundary). Turning it on starts block 1 at the next trial; a new block length
        applies to the block under way (it swaps at the next trial if that block is already as long)."""
        if s.enabled and not self.settings.enabled:
            self.block, self.trial_in_block, self.hard = 0, 0, None
        self.settings = s

    def next_trial(self) -> Optional[int]:
        """The hard end for the trial whose go cue is being drawn (0 or 1), or None when off. Advances the block."""
        s = self.settings
        if not s.enabled:
            return None
        if self.hard is None:
            self.hard = self._rng.choice((0, 1)) if s.first == "random" else _INDEX[s.first]
            self.block, self.trial_in_block = 1, 0
        elif self.trial_in_block >= s.block_trials:
            self.hard = 1 - self.hard          # swapped, unsignalled
            self.block += 1
            self.trial_in_block = 0
        self.trial_in_block += 1
        return self.hard

    def ends_n_per_m(self, easy: float) -> Optional[Tuple[float, float]]:
        """(the rail_min_m side's stiffness, the rail_max_m side's) this trial, or None when off."""
        if not self.settings.enabled or self.hard is None:
            return None
        return (self.settings.stiffness, easy) if self.hard == 0 else (easy, self.settings.stiffness)

    def state(self, ends: Sequence[str], easy: float) -> Optional[dict]:
        """This trial's record for the sidecar (`hard_end`): the hard end by name, the block, the trial in it, the
        two stiffnesses and whether it was cued; None when off."""
        if not self.settings.enabled or self.hard is None:
            return None
        return {"end": ends[self.hard], "block": self.block, "trial_in_block": self.trial_in_block,
                "hard_n_per_m": self.settings.stiffness, "easy_n_per_m": easy, "cued": self.settings.cue}

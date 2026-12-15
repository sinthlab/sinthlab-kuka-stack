"""The hard end (Cued Reaches on a rail, hard_end.*): one end of the rail stiffer than the other, swapped between blocks
with no signal, or (Restricted cued) hard and easy reaches mixed trial by trial. No ROS, unit-tested.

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
    hard_end.schedule           side_blocks: the hard end stays at one end for a block, as above | interleaved: hard and
                                easy reaches mixed, the cued direction saying nothing about which (Restricted cued
                                only; every other tab keeps side_blocks)
    hard_end.hard_fraction      interleaved: the hard reaches, as a fraction of the trials
    hard_end.cue                at the go cue the hard end's quarter lights in ring_cue.colours.hard instead of
                                the go colour (the easy end's stays green); off: felt only

A trial counts toward the block when its go cue is drawn (prepare()), whatever its outcome: an early touch never
gets there, a time-out does. The ends are kept by index (0 = the rail_min_m end, 1 = the rail_max_m end), so
switchable rails keep the block going when rails.axis changes.

INTERLEAVED. Direction and difficulty are drawn together, from shuffled sets: n trials each way, h of them hard, so
left and right are equal in both difficulties and h / n is hard_end.hard_fraction (set_mix: the smallest n from 4 to
20 that holds it; 0.5 is 2 of 4 each way, a set of 8; 0.25 is 1 of 4, also 8; 0.2 is 1 of 5, 10). A value within 0.005
of such a fraction is taken as it (0.33 is 1/3: 2 of 6, 12); any other is refused (mix_problem). Runs to one end stay
within centre_out.max_repeats, across sets too; runs of one difficulty are not limited. The trial's hard end is the
cued end when the reach is hard and the other, closed, end when it is easy. A set is this schedule's block.
"""
from __future__ import annotations

import random
from dataclasses import dataclass
from typing import Dict, Optional, Sequence, Tuple

PARAMS = ("hard_end.enabled", "hard_end.stiffness_n_per_m", "hard_end.block_trials", "hard_end.first",
          "hard_end.schedule", "hard_end.hard_fraction", "hard_end.cue")
SIDE_BLOCKS, INTERLEAVED = "side_blocks", "interleaved"
SCHEDULES = (SIDE_BLOCKS, INTERLEAVED)
PER_SIDE = (4, 20)         # an interleaved set's trials each way: at least, at most
NEAR = 0.005               # a fraction this close to one a set holds is taken as it (0.33 = 1/3)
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
    schedule: str = SIDE_BLOCKS
    mix: Tuple[int, int] = (2, 4)      # interleaved: (hard trials, trials) each way in a set


def block_trials(value) -> Optional[int]:
    """hard_end.block_trials as a whole number of trials (at least 1), or None if it is not one (2.5, 0, "x")."""
    if isinstance(value, bool):
        return None
    try:
        v = float(value)
    except (TypeError, ValueError):
        return None
    return int(v) if v.is_integer() and v >= 1 else None


def set_mix(fraction) -> Optional[Tuple[int, int]]:
    """hard_end.hard_fraction as (hard trials, trials) each way in an interleaved set, the smallest set that holds it,
    or None if none does."""
    try:
        f = float(fraction)
    except (TypeError, ValueError):
        return None
    if isinstance(fraction, bool) or not 0.0 <= f <= 1.0:
        return None
    for near in (1e-6, NEAR + 1e-9):           # exactly, else rounded as people type it
        for n in range(PER_SIDE[0], PER_SIDE[1] + 1):
            h = round(f * n)
            if abs(h / n - f) <= near:
                return h, n
    return None


def mix_problem(fraction) -> Optional[str]:
    """None if an interleaved set holds hard_end.hard_fraction, else the reason, with the nearest it can hold."""
    if set_mix(fraction) is not None:
        return None
    try:
        f = float(fraction)
    except (TypeError, ValueError):
        f = -1.0
    if isinstance(fraction, bool) or not 0.0 <= f <= 1.0:
        return f"hard_end.hard_fraction must be from 0 to 1, got {fraction!r}"
    held = {h / n for n in range(PER_SIDE[0], PER_SIDE[1] + 1) for h in range(n + 1)}
    below, above = max(x for x in held if x < f), min(x for x in held if x > f)
    return (f"hard_end.hard_fraction {f:g}: no set of up to {2 * PER_SIDE[1]} trials holds it with left and right equal; "
            f"the nearest that fit are {below:.3g} and {above:.3g}")


def settings_from(get) -> HardEndSettings:
    """HardEndSettings from parameter values (get(name) -> value)."""
    first = str(get("hard_end.first")).strip().lower()
    if first not in FIRST:
        raise ValueError(f"hard_end.first must be one of {list(FIRST)}, got {first!r}")
    block = block_trials(get("hard_end.block_trials"))
    if block is None:
        raise ValueError(f"hard_end.block_trials must be a whole number of trials, at least 1, got "
                         f"{get('hard_end.block_trials')!r}")
    schedule = str(get("hard_end.schedule")).strip().lower()
    if schedule not in SCHEDULES:
        raise ValueError(f"hard_end.schedule must be one of {list(SCHEDULES)}, got {schedule!r}")
    problem = mix_problem(get("hard_end.hard_fraction"))
    if problem:
        raise ValueError(problem)
    return HardEndSettings(enabled=_true(get("hard_end.enabled")),
                           stiffness=max(0.0, float(get("hard_end.stiffness_n_per_m"))),
                           block_trials=block, first=first, cue=_true(get("hard_end.cue")), schedule=schedule,
                           mix=set_mix(get("hard_end.hard_fraction")))


class HardEndBlocks:
    """Which end is hard, trial by trial. side_blocks: next_trial() alone. Interleaved (`mixed`): draw() first, which
    gives the trial's direction too."""

    def __init__(self, rng: Optional[random.Random] = None) -> None:
        self._rng = rng or random.Random()
        self.settings = HardEndSettings()
        self.block = 0                     # 0 until the first trial; then 1, 2, ...
        self.trial_in_block = 0
        self.hard: Optional[int] = None    # 0 = the rail_min_m end, 1 = the rail_max_m end
        self.mixed = False                 # interleaved is in force: on, chosen, and the tab is Restricted cued
        self._left: Dict[Tuple[int, bool], int] = {}    # interleaved: this set's trials to come, (end, hard) -> how many
        self._cap = 0

    def configure(self, s: HardEndSettings, restricted: bool = False) -> None:
        """New settings (at a trial boundary); restricted: the tab is Restricted cued. Turning it on, or the schedule in
        force changing, starts block 1 at the next trial; a new block length applies to the block under way (it swaps
        at the next trial if that block is already as long); a new fraction starts a new set."""
        mixed = s.enabled and restricted and s.schedule == INTERLEAVED
        if (s.enabled and not self.settings.enabled) or mixed != self.mixed:
            self.block, self.trial_in_block, self.hard = 0, 0, None
            self._left = {}
        if s.mix != self.settings.mix:
            self._left = {}
        self.settings, self.mixed = s, mixed

    def draw(self, cap: int = 0, run: Tuple[Optional[int], int] = (None, 0)) -> int:
        """Interleaved: this trial's direction (0 / 1) and, with it, its hard end. cap: at most this many trials in a row
        to one end (0 = no cap; a new cap starts a new set); run: the end of the last trial and how many in a row went
        there, so that the cap holds across sets."""
        if cap != self._cap:
            self._left, self._cap = {}, cap
        if not any(self._left.values()):
            h, n = self.settings.mix
            self._left = {(end, hard): (h if hard else n - h) for end in (0, 1) for hard in (False, True)}
            self.block, self.trial_in_block = self.block + 1, 0
        ends = [e for e in (0, 1) if self._can_follow(e, run)]
        # Each trial still in the set is as likely as any other, among the ends the cap allows.
        picks = [k for k, count in self._left.items() if k[0] in ends for _ in range(count)]
        end, hard = self._rng.choice(picks)
        self._left[(end, hard)] -= 1
        self.trial_in_block += 1
        self.hard = end if hard else 1 - end
        return end

    def _can_follow(self, end: int, run: Tuple[Optional[int], int]) -> bool:
        """Whether a trial to `end` can come now: the set has one, and the rest can still be ordered within the cap."""
        left = [self._left[(e, False)] + self._left[(e, True)] for e in (0, 1)]
        if not left[end]:
            return False
        cap = self._cap
        if not cap:
            return True
        length = run[1] + 1 if run[0] == end else 1
        same, other = left[end] - 1, left[1 - end]
        return length <= cap and same <= (cap - length) + cap * other and other <= cap * (same + 1)

    def next_trial(self) -> Optional[int]:
        """The hard end for the trial whose go cue is being drawn (0 or 1), or None when off. Advances the block."""
        s = self.settings
        if not s.enabled:
            return None
        if self.mixed:
            return self.hard                   # drawn with the direction (draw)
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

    def state(self, ends: Sequence[str], easy: float, target: Optional[str] = None) -> Optional[dict]:
        """This trial's record for the sidecar (`hard_end`): the hard end by name, the block, the trial in it, the
        two stiffnesses, whether it was cued, the schedule in force and the difficulty of the reach to `target` (None
        with Either end); interleaved, also the fraction its set holds and the set's length. None when off."""
        if not self.settings.enabled or self.hard is None:
            return None
        s = self.settings
        out = {"end": ends[self.hard], "block": self.block, "trial_in_block": self.trial_in_block,
               "hard_n_per_m": s.stiffness, "easy_n_per_m": easy, "cued": s.cue,
               "schedule": INTERLEAVED if self.mixed else SIDE_BLOCKS,
               "difficulty": None if target not in ends else "hard" if target == ends[self.hard] else "easy"}
        if self.mixed:
            out.update(hard_fraction=round(s.mix[0] / s.mix[1], 4), set_trials=2 * s.mix[1])
        return out

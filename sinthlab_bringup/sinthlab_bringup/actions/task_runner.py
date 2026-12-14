#!/usr/bin/env python3
"""One task's part of a trial, behind one interface, so the orchestrator (orchestrators/free_move_orchestrator.py)
holds one TaskRunner and never asks which task it runs.

The orchestrator runs every task's trial the same way: park, the move to the start, the quiet window, the go cue,
the response, the outcome cue, the snatch, park. What differs between tasks is what the go cue shows, what the
monitor watches after the go, how a trial can end, and what the sidecar records. That is a TaskRunner:

    prepare(trial)      at the quiet window's end: draw the trial (marks and sidecar fields) and return the Go:
                        what the ring shows with the go cue (state, quarters), any preview (the free reach's
                        instructed delay), and whether ring_cue.off_at may keep it lit
    start(emit)         at the go: watch the response. The monitor reports through emit(token, arg, quarters=...):
                        a token in `outcomes` ends the trial (the orchestrator's _end_trial); any other is marked
                        (`wrong_end`, `corner`, a long move), with the ring's quarters to light if given, and the
                        reward cue if the token pays
    stop()              the trial is over (an outcome, a time-out, Stop): stop watching
    result(reason)      the sidecar fields recorded at an outcome or a time-out (maze_result, chain_result, ...)
    choice              one choice per trial (True), or a free session that runs until session_sec or Stop
    reward_events()     which tokens pay, and whether rewards are sequenced (Foraging's zones)
    response_limit()    the trial's time limit, if not response_timeout_sec
    timeout_outcome()   what a time-out is instead of `response_timeout` (a Foraging probe's end), or None
    reward_shown(reason)  the reward cue shows at this outcome although the outcome itself does not pay (Foraging:
                        the last zone paid)
    quick_retreat(reason)  park at once, with this time-out at park, instead of the snatch hold (a wrong end under
                        cued, one choice), or None
    holds_ring()        the task shows its own cue now (Chained Reaches' second leg): ring_cue.off_at move leaves it
    reload(), check_live(name, value, context)   live settings, as every action

The monitors themselves (actions/centre_out.py, n_choice.py, free_reach.py, forage.py, maze_monitor.py,
chain_reach.py, long_move.py, haptic_guidance.py) keep their own interfaces and tests; a runner only adapts one.
make_runner() picks the runner from the task's YAML: the block it has (centre_out, n_choice, free_reach, forage,
maze, chain), else Free Move (with long_move, or a plain session). Two task blocks in one YAML are refused.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, List, Optional, Tuple

from sinthlab_bringup.actions.centre_out import CentreOutMonitor
from sinthlab_bringup.actions.chain_reach import ChainReachMonitor
from sinthlab_bringup.actions.forage import ForageMonitor
from sinthlab_bringup.actions.free_reach import FreeReachMonitor
from sinthlab_bringup.actions.haptic_guidance import HapticGuidance
from sinthlab_bringup.actions.long_move import LongMoveMonitor
from sinthlab_bringup.actions.maze_monitor import MazeMonitor
from sinthlab_bringup.actions.n_choice import NChoiceMonitor
from sinthlab_bringup.helpers.node_utils import get_required_param

Emit = Callable[..., None]


@dataclass
class Go:
    """What the go cue shows: the ring state on these quarters (None: ring_cue.quarters), after preview_sec (None:
    the go cue's own preview), kept lit by ring_cue.off_at when keep_lit; accent (a state, its quarters): those
    quarters in that state's colour instead (Cued Reaches' hard end)."""
    state: str = "go"
    quarters: Optional[List[int]] = None
    preview_sec: Optional[float] = None
    keep_lit: bool = True
    accent: Optional[Tuple[str, List[int]]] = None


class TaskRunner:
    """Free Move: one free-movement session per trial (session_sec, or until Stop), nothing drawn, no monitor."""
    outcomes: Tuple[str, ...] = ()
    label = "Free move"

    def __init__(self, node, admittance, recorder, ring) -> None:
        self._node, self._adm, self._rec, self._ring = node, admittance, recorder, ring

    @property
    def choice(self) -> bool:
        return False

    def reward_events(self) -> Tuple[Tuple[str, ...], bool]:
        """The tokens that pay, and whether their rewards are sequenced. Here ExperimentControl's default: a session
        that runs its full session_sec."""
        from sinthlab_bringup.helpers import experiment_control    # read now: tests substitute the module
        return tuple(experiment_control.REWARD_EVENTS), False

    def check_live(self, name: str, value, context: dict) -> Optional[str]:
        return None

    def reload(self) -> None:
        pass

    def prepare(self, trial: int) -> Go:
        return Go()

    def start(self, emit: Emit) -> Optional[str]:
        """Start watching; returns the line to log, if any."""
        return None

    def stop(self) -> None:
        pass

    def result(self, reason: str) -> Optional[dict]:
        return None

    def response_limit(self) -> Optional[float]:
        return None

    def timeout_outcome(self) -> Optional[str]:
        return None

    def reward_shown(self, reason: str) -> bool:
        return False

    def quick_retreat(self, reason: str) -> Optional[float]:
        return None

    def holds_ring(self) -> bool:
        return False

    def cue_off_at_move(self) -> bool:
        """ring_cue.off_at move applies: the go cue's light goes out once he moves (Foraging keeps its own cue)."""
        return True


class FreeMoveRunner(TaskRunner):
    """Free Move and the Reach Map: the session, with the long-movement reward when long_move.reward pays moves."""

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.long_move = LongMoveMonitor(node, admittance)

    def reward_events(self):
        if self.long_move.enabled:
            return ("long_move", "new_best"), False
        return super().reward_events()

    def check_live(self, name, value, context):
        return self.long_move.check_live(name, value, context)

    def reload(self):
        self.long_move.reload()

    def start(self, emit):
        if self.long_move.enabled:
            self.long_move.start(emit)
        return None

    def stop(self):
        self.long_move.stop()


class CentreOutRunner(TaskRunner):
    """Cued Reaches on a rail, and the Color Rule: one centre-out reach per trial (actions/centre_out.py), with the
    haptic guidance where the YAML has it. centre_out.enabled off: a plain session on the rail."""
    outcomes = ("reach", "reach_wrong")

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.centre_out = CentreOutMonitor(node, admittance)
        if str(get_required_param(node, "experiment")) == "colour_rule" and not self.centre_out.rule_on():
            raise ValueError("colour_rule.yaml must have centre_out.target: rule (the Colour Rule task always runs "
                             "the colour rule)")
        self.haptic = (HapticGuidance(node, self.centre_out.distance_to_goal)
                       if node.has_parameter("haptic.enabled") else None)

    @property
    def choice(self):
        return self.centre_out.enabled

    def reward_events(self):
        return (("reach",), False) if self.choice else super().reward_events()

    def check_live(self, name, value, context):
        return self.centre_out.check_live(name, value, context)   # e.g. no "left" on the vertical rail

    def reload(self):
        self.centre_out.reload()
        if self.haptic is not None:
            self.haptic.reload()

    def prepare(self, trial):
        if not self.choice:
            return Go()
        co, rec = self.centre_out, self._rec
        target = co.pick_target()
        # One-direction trial: close the other half of the rail before the arm may move. Marked before `target`,
        # so the dashboard's phase reads "the goal lit".
        self._adm.set_open_span(co.open_span())
        closed = co.closed_end()
        if closed is not None:
            rec.mark("closed_end", closed)
        if co.rule_on():
            # The colour rule: the state the trial runs under (mapping, block, criterion) goes into its record; a
            # reversal is marked on the first trial after it. Nothing of it reaches the animal.
            rec.annotate(rule=co.rule_state())
            mapping = co.take_reversal()
            if mapping is not None:
                rec.mark("reversal", mapping)
            rec.mark("cue_colour", co.cue_colour())
        # The hard end (hard_end.*): this trial's stiffness on each side, before the arm may move; its block in the
        # trial's record. Nothing marks a swap: it is not signalled.
        co.next_trial()
        easy = self._adm.easy_stiffness()
        self._adm.set_spring_ends(co.spring_ends(easy))
        hard = co.hard_end_state(easy)
        if hard is not None:
            rec.annotate(hard_end=hard)
        # The live view labels the hard and the easy end for the operator (never the ring, unless hard_end.cue).
        control = getattr(self._node, "control", None)
        if control is not None:
            control.set_info("hard_end", None if hard is None else {"end": hard["end"], "block": hard["block"]})
        rec.mark("target", target)
        state, quarters = co.ring_cue()
        return Go(state, quarters, accent=co.ring_accent())

    def start(self, emit):
        if not self.choice:
            return None
        self.centre_out.start(lambda end, rewarded: emit("reach" if rewarded else "reach_wrong", end),
                              lambda end: emit("wrong_end", end))
        if self.haptic is not None:
            self.haptic.start()
        return "Centre-out: reach to the lit end of the rail."

    def stop(self):
        self.centre_out.stop()
        if self.haptic is not None:
            self.haptic.stop()

    def quick_retreat(self, reason):
        # A wrong choice under cued, one choice ends the trial at once: no hold, the quick retreat to park (as
        # after an early touch) and centre_out.wrong_timeout_sec there.
        if reason != "reach_wrong" or self.centre_out.mode() != "cued":
            return None
        n = self._node
        return float(get_required_param(n, "centre_out.wrong_timeout_sec")) if n.has_parameter(
            "centre_out.wrong_timeout_sec") else 0.0


class NChoiceRunner(TaskRunner):
    """N-Choice (actions/n_choice.py): one choice per trial on the asterisk of rails, depleting rewards."""
    outcomes = ("choice", "choice_unrewarded")

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.n_choice = NChoiceMonitor(node, admittance)

    @property
    def choice(self):
        return True

    def reward_events(self):
        return ("choice",), False

    def check_live(self, name, value, context):
        return self.n_choice.check_live(name, value, context)

    def reload(self):
        self.n_choice.reload()

    def prepare(self, trial):
        self._rec.annotate(n_choice=self.n_choice.state())   # every direction's reward probability, before it
        return Go()

    def start(self, emit):
        self.n_choice.start(lambda direction, rewarded: emit("choice" if rewarded else "choice_unrewarded",
                                                             direction))
        return "N-choice: reach out along one of the rails."

    def stop(self):
        self.n_choice.stop()


class FreeReachRunner(TaskRunner):
    """Cued Reaches, Free (actions/free_reach.py): one reach per trial in 3-D, with jumps and bumps."""
    outcomes = ("reach", "reach_wrong")

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.free_reach = FreeReachMonitor(node, admittance, recorder.mark)

    @property
    def choice(self):
        return True

    def reward_events(self):
        return ("reach",), False

    def check_live(self, name, value, context):
        return self.free_reach.check_live(name, value, context)

    def reload(self):
        self.free_reach.reload()

    def prepare(self, trial):
        fr = self.free_reach                  # the direction and any perturbation, lit with the go cue
        plan = fr.pick()
        self._rec.annotate(free_reach={**plan.record(), "cue_delay_sec": fr.cue_delay()})
        self._rec.mark("target", fr.target())
        return Go("go", fr.quarters(), preview_sec=fr.cue_delay())

    def start(self, emit):
        self.free_reach.start(lambda correct, angle_deg: emit("reach" if correct else "reach_wrong", angle_deg))
        return f"Free reach: reach {self.free_reach.target()}."

    def stop(self):
        self.free_reach.stop()

    def result(self, reason):
        # The reach as far as it went, at its outcome or a time-out (before 2026-12-05 a time-out recorded none).
        return {"free_reach_result": self.free_reach.result()}


class ForageRunner(TaskRunner):
    """Foraging (actions/forage.py): one search per trial for the day's hidden zones; some trials are probes."""
    outcomes = ("forage_done", "probe_end")

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.forage = ForageMonitor(node, admittance, ring, recorder.mark)
        self._time_limit = float(get_required_param(node, "forage.time_limit_sec"))   # live: from the next trial

    @property
    def choice(self):
        return True

    def reward_events(self):
        return ("zone",), True                # several zones per trial: their pulses must not overlap

    def check_live(self, name, value, context):
        return self.forage.check_live(name, value, context)

    def reload(self):
        self.forage.reload()
        self._time_limit = float(get_required_param(self._node, "forage.time_limit_sec"))

    def _probe(self) -> bool:
        return self.forage.plan is not None and bool(self.forage.plan.probe)

    def prepare(self, trial):
        plan = self.forage.pick(trial)        # the warm cue and whether it is a probe; the go is the green flash
        self._rec.annotate(forage=plan.record(self.forage.settings()))
        if plan.probe:
            self._rec.mark("probe", None)
        return Go(keep_lit=False)

    def start(self, emit):
        # A zone that pays is marked by the monitor itself, with its pulse and the white ring (the reward tone
        # starts with the pulse: ExperimentControl.set_reward_tone).
        self.forage.start(lambda index: None, lambda why: emit(why))
        return "Foraging: searching."

    def stop(self):
        self.forage.stop()

    def result(self, reason):
        return {"forage_result": self.forage.result()} if self.forage.plan is not None else None

    def response_limit(self):
        """A probe's length (forage.probe_sec), else the search limit (forage.time_limit_sec)."""
        if self._probe():
            return float(self.forage.settings().probe_sec)
        return self._time_limit

    def timeout_outcome(self):
        return "probe_end" if self._probe() else None      # the probe's own clock: it is over, not missed

    def reward_shown(self, reason):
        return reason == "forage_done" and self.forage.last_paid()   # the last zone's reward cue

    def cue_off_at_move(self):
        return False                          # the ring shows the warm-zone cue during the search


class MazeRunner(TaskRunner):
    """The generated maze (actions/maze_monitor.py): the route to the goal, felt only; its layout is the
    admittance's (free_move.rail_axis maze)."""
    outcomes = ("goal",)

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.maze = MazeMonitor(node, admittance, recorder.mark)

    @property
    def choice(self):
        return True

    def reward_events(self):
        return ("goal",), False

    def check_live(self, name, value, context):
        return self.maze.check_live(name, value, context)

    def reload(self):
        self.maze.reload()

    def prepare(self, trial):
        self._rec.annotate(maze=self.maze.layout())   # the layout this trial runs on (it can change between trials)
        return Go()

    def start(self, emit):
        self.maze.start(lambda: emit("goal"))
        return "Maze: push the apple along the rails to the goal."

    def stop(self):
        self.maze.stop()

    def result(self, reason):
        return {"maze_result": self.maze.result()} if reason == "goal" or self.maze.watching() else None


class ChainRunner(TaskRunner):
    """Chained Reaches (actions/chain_reach.py): two cued legs at a right angle, the second cue lit at the corner."""
    outcomes = ("reach", "reach_wrong")

    def __init__(self, node, admittance, recorder, ring) -> None:
        super().__init__(node, admittance, recorder, ring)
        self.chain = ChainReachMonitor(node, admittance)

    @property
    def choice(self):
        return True

    def reward_events(self):
        return ("reach",), False

    def check_live(self, name, value, context):
        return self.chain.check_live(name, value, context)

    def reload(self):
        self.chain.reload()

    def prepare(self, trial):
        ch = self.chain                       # this trial's pair (and felt track); the first direction lit
        ch.pick()
        self._rec.annotate(chain=ch.record())
        self._rec.mark("target", ch.target())
        return Go("go", ch.first_quarters())

    def start(self, emit):
        ch = self.chain
        # Leg 1 done: the second direction's quarter lights, until the outcome.
        ch.start(lambda second: emit("corner", second, quarters=ch.second_quarters()),
                 lambda end: emit("wrong_end", end),
                 lambda correct, direction: emit("reach" if correct else "reach_wrong", direction))
        return f"Chained Reaches: {ch.target()}."

    def stop(self):
        self.chain.stop()

    def result(self, reason):
        return {"chain_result": self.chain.result()}

    def holds_ring(self):
        return self.chain.past_corner()


RUNNERS = (("centre_out.enabled", CentreOutRunner), ("n_choice.p_max", NChoiceRunner),
           ("free_reach.cue", FreeReachRunner), ("forage.n_zones", ForageRunner), ("maze.turns", MazeRunner),
           ("chain.mode", ChainRunner), ("long_move.reward", FreeMoveRunner))


def make_runner(node, admittance, recorder, ring) -> TaskRunner:
    """The runner for the task's YAML: the one task block it has, else a plain Free Move session."""
    found = [cls for param, cls in RUNNERS if node.has_parameter(param)]
    if len(found) > 1:
        raise ValueError(f"the task's YAML has the settings of {len(found)} tasks "
                         f"({', '.join(c.__name__ for c in found)}); it can have one")
    cls = found[0] if found else TaskRunner
    return cls(node, admittance, recorder, ring)

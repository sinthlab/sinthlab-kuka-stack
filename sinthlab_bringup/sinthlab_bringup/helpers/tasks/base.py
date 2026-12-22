"""What a task file declares (helpers/tasks/__init__.py): TaskSpec, Card, and the task menu's groups."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple, Union

# The task menu's groups, in training order (Zach, 2026-12-05). PROFILE comes first: a task that measures a monkey
# for his profile (the Reach Map), run once or twice per animal, opened from the profile (Profile…) and left out of
# the task menu. Then the menu: handling the arm, cued reaches, and the tasks built on them. Within a group, tasks
# keep their order in MODULES.
PROFILE = "profile"
GROUPS: List[Tuple[str, str]] = [(PROFILE, "Monkey profile"), ("handling", "Handling"),
                                 ("cued_reaching", "Cued reaching"), ("routes", "Routes"), ("choices", "Choices"),
                                 ("search", "Search")]
UNITS = ("trial", "session")

# A trial's steps, as every task marks them (TrialRecorder.mark): its own (TaskSpec.steps) go between armed and
# trial_end. The dashboard's step strip shows them; validate_recording checks them in a recording.
STEPS_BEFORE = ("trial_start", "at_start", "fixture_active", "cue_go", "armed")
STEPS_AFTER = ("trial_end", "snatch_wait", "snatch")
# How any trial can end, whatever the task: before the go cue (an early touch, the SmartPad's settings not the
# selected task's), no response in time, or a safety trip. A task adds its own outcomes (TaskSpec.outcomes).
PRE_CUE_OUTCOMES = ("early_touch", "smartpad_mismatch")
COMMON_OUTCOMES = PRE_CUE_OUTCOMES + ("response_timeout", "safety_trip")
# The live view's drawings (experiment_ctrl_gui/live_view.py DRAWINGS): TaskSpec.live_view names one.
LIVE_VIEWS = ("free", "rail", "rule", "rays", "maze", "arena", "chain", "free_reach")

# ---------------------------------------------------------------- a task's numbers (helpers/run_stats.py)
# A trials.csv row, as the CSV reader gives it: every value a string ("" when blank).
Row = Dict[str, str]


def num(v) -> Optional[float]:
    try:
        return None if v in ("", None) else float(v)
    except (TypeError, ValueError):
        return None


def scored(column: str) -> Callable[[Row], bool]:
    """A row whose `column` is 0 or 1 (blank: not scored)."""
    return lambda r: r.get(column) in ("0", "1")


def yes(column: str) -> Callable[[Row], bool]:
    return lambda r: r.get(column) == "1"


def _all(r: Row) -> bool:
    return True


@dataclass(frozen=True)
class Fraction:
    """n of `of`: the trials `counted`, of which `hit`. Counted among his trials (Stop, Pause and probes left
    out); a task's `correct` among the trials he completed."""
    key: str
    label: str                     # on the dashboard ("" : sessions.csv only)
    hint: str                      # the tile's hover help, and the column's description in tables.md
    counted: Callable[[Row], bool]
    hit: Callable[[Row], bool]
    column: str = ""               # its sessions.csv column [%] ("": none)
    live: int = 20                 # the Run view, during a run: the last `live` counted trials (0: not shown)
    summary: bool = True           # in the end-of-run summary and the notes
    only_if: Optional[Callable[[List[Row]], bool]] = None    # shown only when this holds for the run's trials


@dataclass(frozen=True)
class Average:
    """The median (or mean) of `value` over the trials `counted` that have one."""
    key: str
    label: str
    hint: str
    value: str                     # the trials.csv column
    counted: Callable[[Row], bool] = _all
    how: str = "median"            # or "mean"
    unit: str = "s"                # "s" (shown as seconds) or "" (a plain number)
    take: int = 0                  # the run's first `take` values (negative: its last); 0: all of them
    column: str = ""
    digits: int = 3                # in sessions.csv
    live: int = 0                  # the Run view: the last `live` values (0: not shown)
    summary: bool = True
    only_if: Optional[Callable[[List[Row]], bool]] = None


@dataclass(frozen=True)
class Total:
    """Anything else, from all of his trials in the run: `value(rows)` gives a number, text, or (n, of), shown
    as a fraction. `text` turns a number into what the dashboard shows."""
    key: str
    label: str
    hint: str
    value: Callable[[List[Row]], object]
    text: Optional[Callable[[object], str]] = None
    unit: str = ""                 # in sessions.csv: "%" for a fraction, else the number's unit
    column: str = ""               # a fraction is written as its percentage
    digits: int = 1                # a number, in sessions.csv
    live: bool = False             # the Run view, over the whole run so far
    summary: bool = True
    only_if: Optional[Callable[[List[Row]], bool]] = None


Stat = Union[Fraction, Average, Total]


@dataclass(frozen=True)
class Card:
    """A dashboard card holding several tasks, one per variant tab (Cued Reaches: horizontal, vertical, ...)."""
    key: str
    label: str
    summary: str
    docs: str                      # its page, docs/tasks/<docs>.md


# The elastic (free_move.spring.*, every task's; actions/admittance_move.py): on the Task page of the tasks where a
# harder-the-farther move is a useful manipulation. Not the Reach Map (it would shorten the reach it measures) nor
# Foraging (a return would carry the apple out of a zone he is dwelling in); both keep it, off, under All settings.
# The return speed shows only while the elastic is on (live_params.SHOWN_WHEN).
ELASTIC = ("free_move.spring.enabled", "free_move.spring.stiffness_n_per_m", "free_move.spring.return_speed_mps")


@dataclass(frozen=True)
class TaskSpec:
    key: str                       # the experiment key: config/<key>.yaml, task:=<key>, the recordings' experiment
    label: str
    summary: str                   # one line, under the task's name
    group: str                     # GROUPS
    # What one trial is: "trial" (a trial with an outcome) or "session" (one free-movement session per trial,
    # ended by session_sec or Stop). Live changes wait for the next one; the run view and the demo follow it.
    unit: str = "trial"
    # Variants of the task, chosen per run by `paradigm_param` and shown as tabs: ((value, label), ...). A live
    # paradigm_param can also be switched by those tabs during a run, from the next trial. Settings that belong to
    # some tabs only (PARADIGM_ONLY) are shown only under them.
    paradigms: Tuple[Tuple[str, str], ...] = ()
    paradigm_param: str = "paradigm"
    # False: the dashboard shows paradigm_param as a drop-down among the Task settings, not as tabs (N-Choice's number
    # of choices: seven values, a step up over sessions rather than a variant). It stays the task's paradigm
    # everywhere else (run names, history, the Mode tile); list it in task_settings.
    paradigm_tabs: bool = True
    # TODAY'S settings: the few the task itself needs, on the front page (Task tab). The monkey's own (feel, reach,
    # pacing, reward) come from his profile; everything else is under All settings.
    task_settings: Tuple[str, ...] = ()
    # Settings fixed by the task itself, not shown (the Color Rule: centre_out.target is always "rule"). The YAML
    # holds them; the node refuses another value.
    hidden: Tuple[str, ...] = ()
    # Its own live settings (fnmatch patterns), beyond those every free-move task has (live_params.FREE_MOVE).
    live: Tuple[str, ...] = ()
    # Its settings that go together: (values, subject) -> the problem, or None. Run by the dashboard at Start, on an
    # edit and on a live change (settings_check.py); the node checks the same.
    check: Optional[Callable[[Dict[str, object], str], Optional[str]]] = None
    # Its numbers (helpers/run_stats.py), the same in sessions.csv, the end-of-run summary and the Run view.
    # `correct`: where it has a right answer, the trials scored for it (among those he completed) and which were
    # right; only where he can be wrong. `stats`: its other numbers, in the order the dashboard shows them.
    correct: Optional[Fraction] = None
    stats: Tuple[Stat, ...] = ()
    # What a trial marks (validate_recording checks a recording against these; the step strip shows `steps`):
    #   outcomes   how a trial that got going ends, beyond the common ones (COMMON_OUTCOMES)
    #   steps      its own steps on the strip, between armed and trial_end
    #   cues       what it marks before the go cue, in order (the target, the cue colour)
    #   plan       the sidecar's record of each trial's plan (its key), and the fields it must hold
    outcomes: Tuple[str, ...] = ()
    steps: Tuple[str, ...] = ()
    cues: Tuple[str, ...] = ()
    plan: str = ""
    plan_fields: Tuple[str, ...] = ()
    # Its rewards always wait for each other, and the next trial for the last of them (its runner's reward_events,
    # sequenced). Rewards for movements (long_move.reward) do too, whatever this says: reward_timing.queued.
    # Elsewhere a long burst can run into the next go cue, and the dashboard warns (helpers/reward_timing.py).
    queued_rewards: bool = False
    live_view: str = "free"        # the live view's drawing of its bounds (LIVE_VIEWS)
    card: str = ""                 # the Card it is a variant of, else a card of its own
    variant: str = ""              # its tab on that card
    docs: str = ""                 # its page, docs/tasks/<docs>.md (a variant: the card's)

    @property
    def params_yaml(self) -> str:
        return f"{self.key}.yaml"

    @property
    def trial_steps(self) -> Tuple[str, ...]:
        return STEPS_BEFORE + self.steps + STEPS_AFTER

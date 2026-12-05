"""What a task file declares (helpers/tasks/__init__.py): TaskSpec, Card, and the task menu's groups."""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

# The task menu's groups, in training order (Zach, 2026-12-05). PROFILE comes first: a task that measures a monkey
# for his profile (the Reach Map), run once or twice per animal, opened from the profile (Profile…) and left out of
# the task menu. Then the menu: handling the arm, cued reaches, and the tasks built on them. Within a group, tasks
# keep their order in MODULES.
PROFILE = "profile"
GROUPS: List[Tuple[str, str]] = [(PROFILE, "Monkey profile"), ("handling", "Handling"),
                                 ("cued_reaching", "Cued reaching"), ("routes", "Routes"), ("choices", "Choices"),
                                 ("search", "Search")]
UNITS = ("trial", "session")


@dataclass(frozen=True)
class Card:
    """A dashboard card holding several tasks, one per variant tab (Cued Reaches: horizontal, vertical, ...)."""
    key: str
    label: str
    summary: str
    docs: str                      # its page, docs/tasks/<docs>.md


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
    card: str = ""                 # the Card it is a variant of, else a card of its own
    variant: str = ""              # its tab on that card
    docs: str = ""                 # its page, docs/tasks/<docs>.md (a variant: the card's)

    @property
    def params_yaml(self) -> str:
        return f"{self.key}.yaml"

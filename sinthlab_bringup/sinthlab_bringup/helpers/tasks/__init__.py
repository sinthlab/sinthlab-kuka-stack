"""Every dashboard task, declared once: one file per task in this folder, and one line per file in MODULES below.

A task's file declares
  TASKS     its TaskSpec(s): what the dashboard shows (label, summary, group, card, tabs, front-page settings), which
            of its settings are live, the check of its settings that go together, its numbers (helpers/run_stats.py),
            what a trial marks (outcomes, steps, cues, the plan in its sidecar: validate_recording and the step strip
            read them) and its live view's drawing.
  OWNS      the settings blocks it owns (fnmatch patterns, e.g. "forage.*"), and for them the tables below:
  LABELS    plain names on the front page        LIMITS   bounds (min, max), checked on every change
  CHOICES   the values a drop-down offers         STEPS    slider steps
  PARADIGM_ONLY   the tabs (paradigms) a setting belongs to; the dashboard shows it only under those
  CARD      (optional) a card holding several of its tasks, e.g. Cued Reaches' four variants.

Settings every task shares (the cues, the reward, the feel, the floor, ...) stay in helpers/live_params.py; a task file
adds only its own. live_params, the dashboard (experiments.py, settings_check.py, task_docs.py, live_view.py, the step strip),
run_stats, validate_recording and the docs read from here, so a new task is its own files plus one line in MODULES. No ROS, and no import of the task logic at load
time (the checks import it when they run), so live_params can load this from the orchestrator.

Tested in sinthlab_bringup/test/test_tasks.py.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from fnmatch import fnmatch
from typing import Dict, List, Optional, Tuple

from sinthlab_bringup.helpers.tasks.base import (GROUPS, LIVE_VIEWS, PROFILE, UNITS, Card,  # noqa: F401  (re-exported)
                                                 TaskSpec)


@dataclass
class Module:
    name: str
    tasks: Tuple[TaskSpec, ...]
    owns: Tuple[str, ...]
    tables: Dict[str, dict] = field(default_factory=dict)
    card: Optional[Card] = None


TABLES = ("LABELS", "LIMITS", "CHOICES", "STEPS", "PARADIGM_ONLY")


def _load() -> List[Module]:
    # One line per task file, in the dashboard's order.
    from sinthlab_bringup.helpers.tasks import (maze, free_move, reach_map, cued_reaches, chained_reaches,
                                                colour_rule, n_choice, foraging)
    out = []
    for m in (maze, free_move, reach_map, cued_reaches, chained_reaches, colour_rule, n_choice, foraging):
        out.append(Module(m.__name__.rsplit(".", 1)[1], tuple(m.TASKS), tuple(m.OWNS),
                          {t: dict(getattr(m, t, {})) for t in TABLES}, getattr(m, "CARD", None)))
    return out


MODULES: List[Module] = _load()
TASKS: List[TaskSpec] = [t for m in MODULES for t in m.tasks]
BY_KEY: Dict[str, TaskSpec] = {t.key: t for t in TASKS}
CARDS: Dict[str, Card] = {m.card.key: m.card for m in MODULES if m.card}


def _merged(table: str) -> dict:
    out: dict = {}
    for m in MODULES:
        out.update(m.tables[table])
    return out


LABELS: Dict[str, str] = _merged("LABELS")
LIMITS: Dict[str, Tuple[float, float]] = _merged("LIMITS")
CHOICES: Dict[str, List[str]] = _merged("CHOICES")
STEPS: Dict[str, float] = _merged("STEPS")
PARADIGM_ONLY: Dict[str, Tuple[str, ...]] = _merged("PARADIGM_ONLY")
# The time-out after a wrong choice (wrong_timeout_sec) is every choice task's: shown under the tabs where he can be
# wrong (Cued Reaches and Free: cued; Chained Reaches: Felt T one choice, Free; the Colour Rule; N-Choice).
PARADIGM_ONLY["wrong_timeout_sec"] = ("cued", "felt_t", "free", "y", "frontal", "2", "3", "4", "5", "6", "7", "8")


def problems() -> List[str]:
    """What is wrong with the declarations; empty when they are consistent (checked at import and by the tests)."""
    out = []
    keys = [t.key for t in TASKS]
    out += [f"two tasks are named {k}" for k in sorted({k for k in keys if keys.count(k) > 1})]
    groups = dict(GROUPS)
    for t in TASKS:
        if t.group not in groups:
            out.append(f"{t.key}: unknown group {t.group!r}")
        if t.unit not in UNITS:
            out.append(f"{t.key}: unit must be one of {UNITS}")
        if t.card and t.card not in CARDS:
            out.append(f"{t.key}: no card {t.card!r}")
        if bool(t.card) != bool(t.variant):
            out.append(f"{t.key}: a card's task names its variant, and only such a task does")
        if not t.card and not t.docs:
            out.append(f"{t.key}: name its page (docs)")
        if not t.card and t.key in CARDS:
            out.append(f"{t.key}: a task is named like a card")
        if t.live_view not in LIVE_VIEWS:
            out.append(f"{t.key}: no live view {t.live_view!r}")
        if not t.outcomes or not t.steps:
            out.append(f"{t.key}: name its outcomes and its steps")
        if bool(t.plan) != bool(t.plan_fields):
            out.append(f"{t.key}: a plan names the fields it must hold")
    for m in MODULES:
        for table, entries in m.tables.items():
            for name in entries:
                if not any(fnmatch(name, p) or name == p for p in m.owns):
                    out.append(f"tasks/{m.name}.py: {table} names {name}, which is not among its OWNS")
    for i, a in enumerate(MODULES):
        for b in MODULES[i + 1:]:
            both = [p for p in a.owns if any(fnmatch(p, q) or fnmatch(q, p) for q in b.owns)]
            if both:
                out.append(f"tasks/{a.name}.py and tasks/{b.name}.py both own {', '.join(both)}")
    return out


_PROBLEMS = problems()
assert not _PROBLEMS, "; ".join(_PROBLEMS)


def spec(key: str) -> TaskSpec:
    return BY_KEY[key]


def check(key: str, values: Dict[str, object], subject: str = "") -> Optional[str]:
    """The task's own settings check (TaskSpec.check), or None."""
    t = BY_KEY.get(key)
    return t.check(values, subject) if t and t.check else None


def docs_page(key: str) -> str:
    """The docs/tasks page of a task or a card: docs/tasks/<this>.md."""
    if key in CARDS:
        return CARDS[key].docs
    t = BY_KEY[key]
    return CARDS[t.card].docs if t.card else t.docs

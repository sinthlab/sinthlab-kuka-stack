"""The dashboard's settings checks, in one list: what it refuses at Start, on an edit for the next run, and on a
live change during a run.

Each check says when it runs. Start runs them all, first problem first. An edit (Task, Per-run and All settings
tabs) and a live change run theirs on the values with the change applied, and are refused only when the change
makes a new problem: a check that already failed before it (a profile saved since, a settings file edited) is left
for Start to refuse, so it never blocks an unrelated edit, nor a step toward fixing it (Foraging's zones that do not
fit: 5 to 4 zones still does not fit, and its message names the count, so problems are compared by check name, not
by their words).

    problem(key, values, when, subject, before)   the first problem, or None
    problems(key, values, when, subject)          every check's problem, [(check, reason)]

The node checks the same settings again when it starts and at every live change (its gate), so these checks only
refuse early, with the reason on the dashboard. No ROS here; tested in sinthlab_bringup/test/test_settings_check.py.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Sequence, Tuple

import experiments as ex   # puts sinthlab_bringup on the path
import kinematics
from sinthlab_bringup.helpers import ring_map, stiffness_profiles, tasks

START, EDIT, LIVE = "start", "edit", "live"
EVERYWHERE = (START, EDIT, LIVE)


@dataclass(frozen=True)
class Check:
    name: str
    run: Callable[[str, Dict[str, object], str], Optional[str]]   # (task key, values, subject) -> the problem
    when: Tuple[str, ...]
    fix: str = ""            # what to do, added to the reason at Start
    # On an edit or a live change: run only when a setting with one of these prefixes changed (a slow check that
    # other settings cannot affect). Empty: always.
    only_after: Tuple[str, ...] = ()
    why_not: str = ""        # why it does not run at the other moments


CHECKS: Sequence[Check] = (
    Check("choice geometry", lambda key, v, subject: ex.live_params.choice_geometry_problem(v), (START, EDIT),
          why_not="live: a reach's end tolerance needs the running rail's ends, which only the node has (its gate "
                  "checks it)"),
    Check("floor", lambda key, v, subject: kinematics.floor_problem(v), EVERYWHERE,
          fix="Change the floor or the pose on the Per-run tab", only_after=kinematics.FLOOR_RELEVANT),
    Check("ring map", lambda key, v, subject: ring_map.settings_problem(v), (START, EDIT),
          fix="Give each direction its own quarter (ring_cue.quarter_of) on the Per-run tab",
          why_not="live: the map is per-run, so it never changes during a run"),
    # The task's own (TaskSpec.check in helpers/tasks/: Foraging's zones, the maze's layout, the free reaches' box).
    Check("the task's own", lambda key, v, subject: tasks.check(key, v, subject), EVERYWHERE),
    Check("SmartPad settings", lambda key, v, subject: stiffness_profiles.task_settings_problem(key, v), (START,),
          fix="Change it on the Per-run tab",
          why_not="edits: the SmartPad settings are chosen from the app's own lists, and the dashboard says when "
                  "the selected task's cannot be sent"),
)


def problems(key: str, values: Dict[str, object], when: str, subject: str = "",
             changed: Optional[Sequence[str]] = None) -> List[Tuple[str, str]]:
    """Every check's problem with `values` at this moment, in list order: [(check name, reason)]. `changed`: the
    settings an edit or a live change touched (None: all)."""
    if when not in EVERYWHERE:
        raise ValueError(f"when must be one of {EVERYWHERE}, not {when!r}")
    out = []
    for check in CHECKS:
        if when not in check.when:
            continue
        if when != START and changed is not None and check.only_after and not any(
                n.startswith(check.only_after) for n in changed):
            continue
        reason = check.run(key, values, subject)
        if reason:
            out.append((check.name, reason))
    return out


def problem(key: str, values: Dict[str, object], when: str, subject: str = "",
            before: Optional[Dict[str, object]] = None) -> Optional[str]:
    """The first problem with `values` (the task's, with the change applied), or None. At Start, the reason says
    what to do. For an edit or a live change, `before` (the values without the change) lets a check that already
    failed there pass, whatever its message says now."""
    changed = None if before is None else [n for n in values if before.get(n) != values[n]]
    found = problems(key, values, when, subject, changed)
    if when != START and before is not None and found:
        failing = {name for name, _ in problems(key, before, when, subject, changed)}
        found = [(name, reason) for name, reason in found if name not in failing]
    if not found:
        return None
    name, reason = found[0]
    fix = next(c.fix for c in CHECKS if c.name == name)
    return f"{reason.rstrip('.')}. {fix}" if when == START and fix else reason

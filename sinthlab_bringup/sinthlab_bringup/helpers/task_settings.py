"""A task's settings on the node: read from its parameters, checked, and kept as they were when a live change does not
pass. Plain Python, no ROS: the node hands in how to read a parameter and how to log an error.

The task monitors in actions/ (Cued Reaches Free, Chained Reaches, Foraging) each hold one:

    TaskSettings(label, names, read, problem, get, error)
        names    the parameters a live change is checked for (the rest are per-run, or not this task's)
        read     get -> the settings (a helper's settings_from)
        problem  settings -> None, or why they do not work (a helper's settings_problem, with the box)

    .now                    the settings in force; checked at start-up (ValueError: "<label>: <problem>")
    .reload()               the node's parameters, from the next trial; a problem is logged and .now kept
    .check(name, value, context)
                            ExperimentControl's validator: the settings with this change (and the others pending in
                            `context`) applied, checked before the change is accepted

box_params_problem is the dashboard's side of the same check for a task in the box (free_move.box): the helpers'
params_problem.
"""
from __future__ import annotations

from typing import Callable, Dict, Generic, Iterable, Optional, TypeVar

S = TypeVar("S")
Get = Callable[[str], object]


class TaskSettings(Generic[S]):
    def __init__(self, label: str, names: Iterable[str], read: Callable[[Get], S], problem: Callable[[S], Optional[str]],
                 get: Get, error: Callable[[str], None], *, carry: Optional[Callable[[S, S], None]] = None) -> None:
        """`carry(new, old)` copies onto accepted settings what stays for the whole run (Foraging's environment)."""
        self.label, self.names = label, tuple(names)
        self._read, self._problem, self._get, self._error, self._carry = read, problem, get, error, carry
        self.now: S = self.read()
        problem_now = problem(self.now)
        if problem_now:
            raise ValueError(f"{label}: {problem_now}")

    def read(self, override: Optional[Dict[str, object]] = None) -> S:
        over = override or {}
        return self._read(lambda n: over[n] if n in over else self._get(n))

    def reload(self) -> S:
        s = self.read()
        problem = self._problem(s)
        if problem:          # a live change is checked before it is accepted (check); this guards a race
            self._error(f"{self.label}: {problem}; keeping the previous settings.")
        else:
            if self._carry is not None:
                self._carry(s, self.now)
            self.now = s
        return self.now

    def check(self, name: str, value, context: Dict[str, object]) -> Optional[str]:
        if name not in self.names:
            return None
        return self._problem(self.read({**{k: v for k, v in context.items() if k in self.names}, name: value}))


def ordered(lo_name: str, hi_name: str, get: Get) -> Optional[str]:
    """None if parameter lo_name is at most hi_name (a min and its max), else the reason."""
    if float(get(lo_name)) > float(get(hi_name)):
        return f"{lo_name} must be <= {hi_name}"
    return None


def box_params_problem(values: Dict[str, object], label: str, read: Callable[[Get], S],
                       problem: Callable[[S, object, object], Optional[str]],
                       first: Callable[[Dict[str, object]], Optional[str]] = lambda v: None) -> Optional[str]:
    """None if a full set of parameter values (flat names, the box included) makes sense together and fits the box;
    else the reason. `read` builds the task's settings, `problem(settings, lo, hi)` checks them in the box (offsets
    from the start, [x, y, z]); `first(values)` runs before it (the rail_axis the task needs, say)."""
    from sinthlab_bringup.helpers.free_move_box import box_bounds
    try:
        s = read(lambda n: values[n])
        lo, hi = box_bounds(lambda n: values[n])
    except (KeyError, TypeError, ValueError) as exc:
        return f"{label} settings: {exc}"
    return first(values) or problem(s, lo, hi)

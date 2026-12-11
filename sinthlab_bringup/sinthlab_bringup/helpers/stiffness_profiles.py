"""The SmartPad app's settings: its stiffness profiles and the other choices it offers.

Every list here is a copy of the matching array in sunrise_controller_code/LbrImpedanceControlServer.java
(test_smartpad_settings.py checks they are equal). Each task's YAML picks one of each under `smartpad.*`;
the dashboard sends those to the app (experiment_ctrl_gui/smartpad_sender.py), with the task's park (from the
sign of A4 in move_to_park.target_joint_position), and the app accepts only values from its own lists. Tasks
on the free-move orchestrator also need one particular profile (required_profile, checked against the
cabinet's report before every go cue): task_settings_problem holds the dashboard to it while editing,
before sending and at Start.
"""
from typing import Dict, List, Optional, Tuple

# The SmartPad app's stiffness profiles {X, Y, Z, A, B, C} -- a copy of stiffness_profiles_ /
# stiffness_vals_ in sunrise_controller_code/LbrImpedanceControlServer.java, kept in step with it. Every
# experiment's stiffness_profile must be one of these (checked at import).
SMARTPAD_PROFILES: Dict[str, List[float]] = {
    "Uniform 100": [100.0, 100.0, 100.0, 300.0, 300.0, 300.0],
    "Uniform 1000": [1000.0, 1000.0, 1000.0, 300.0, 300.0, 300.0],
    "Z lock 2500, X/Y 1000, rot 120": [1000.0, 1000.0, 2500.0, 120.0, 120.0, 120.0],
}


def required_profile(experiment: str) -> str:
    """Required cabinet profile for tasks on the free-move orchestrator."""
    return "Uniform 1000" if experiment == "free_move" else "Z lock 2500, X/Y 1000, rot 120"


# The free-move orchestrator's trial guard (_smartpad_ok): before each go cue it checks that the cabinet
# reports the task's required_profile. This parameter is the X stiffness the guard expects; 0 turns it off.
# Only the free-move tasks' YAMLs have it, so only they are held to a profile.
GUARD_PARAM = "free_move.smartpad_stiffness_n_per_m"


def guard_requirement(experiment: str, need: float) -> Tuple[Optional[str], Optional[str]]:
    """The trial guard's requirement for `experiment` with GUARD_PARAM = `need`: (profile, problem).
    (None, None) if the guard is off (need <= 0). Else the required profile, and a problem if `need`
    disagrees with that profile's X stiffness (every trial would then end before its go cue)."""
    if need <= 0.0:
        return None, None
    name = required_profile(experiment)
    if need != SMARTPAD_PROFILES[name][0]:
        return name, f"configured X stiffness {need:g} disagrees with {name}"
    return name, None


def _guard(experiment: str, values: Dict[str, object]) -> Tuple[Optional[str], Optional[str]]:
    """guard_requirement from a task's parameter values; (None, None) for a task without the guard. The
    orchestrator names its task by the YAML's `experiment` parameter, so that wins over `experiment`."""
    if GUARD_PARAM not in values:
        return None, None
    try:
        need = float(values[GUARD_PARAM])
    except (TypeError, ValueError):
        return None, f"{GUARD_PARAM} is not a number"
    name, problem = guard_requirement(str(values.get("experiment", experiment)), need)
    return name, (f"{GUARD_PARAM}: {problem}" if problem else None)


def allowed_profiles(experiment: str, values: Dict[str, object]) -> List[str]:
    """The stiffness profiles `experiment` can run with, given its parameter `values`: the one its trial
    guard demands, else every profile the app offers (tasks without the guard, or with it off)."""
    name, _ = _guard(experiment, values)
    return [name] if name else list(SMARTPAD_PROFILES)


def task_settings_problem(experiment: str, values: Dict[str, object]) -> Optional[str]:
    """settings_problem, plus the task's own requirement: what the dashboard checks while editing, before
    sending the settings to the app and at Start, so the SmartPad is never offered a profile the trial
    guard will refuse. The guard still checks the cabinet's own report before every go cue."""
    problem = settings_problem(values)
    if problem:
        return problem
    name, problem = _guard(experiment, values)
    if problem:
        return problem
    if name and str(values["smartpad.stiffness_profile"]) != name:
        return (f"smartpad.stiffness_profile must be {name} for this task: before every go cue it checks "
                f"that the cabinet runs {name} ({GUARD_PARAM} {float(values[GUARD_PARAM]):g})")
    return None


def edit_problem(experiment: str, name: str, before: Dict[str, object], after: Dict[str, object]) -> Optional[str]:
    """task_settings_problem for an edit of `name` (values `before` -> `after`), or None if the edit may be
    made. A problem blocks it if the edit causes it, or if it is about `name` itself (the edit leaves its
    own setting wrong). One that was already there and is about another setting does not: editing the
    damping is allowed while the profile is wrong, and the problem, naming the setting to change, is still
    refused before sending and at Start. Every task_settings_problem starts with the setting it is about."""
    problem = task_settings_problem(experiment, after)
    if problem is None or problem.startswith(name + " ") or problem.startswith(name + ":"):
        return problem
    return None if problem == task_settings_problem(experiment, before) else problem


# The app's other choices, in its order (send_periods_, client_names_, damping_vals_, ns_stiffness_vals_).
SEND_PERIODS_MS: List[int] = [1, 2, 5, 10]
REMOTE_IPS: List[str] = ["172.31.1.148", "192.170.10.100"]
DAMPINGS: List[float] = [0.1, 0.2, 0.3, 0.7, 1.0]
NULLSPACE_STIFFNESSES: List[float] = [30.0, 15.0, 5.0]
# How the app names them on the SmartPad (damping_options_, ns_stiffness_options_), for the checklist.
DAMPING_OPTIONS: List[str] = ["0.1 (Very light)", "0.2 (Light)", "0.3 (Underdamped)", "0.7 (Standard)",
                              "1.0 (Critically Damped)"]
NULLSPACE_OPTIONS: List[str] = ["30 (Standard)", "15 (Light)", "5 (Very light)"]


def option(value: object, values: List[float], options: List[str]) -> str:
    """The app's name for `value` (e.g. 0.7 -> "0.7 (Standard)"), or the value itself if it is not one."""
    for v, name in zip(values, options):
        try:
            if abs(float(value) - v) < 1e-9:
                return name
        except (TypeError, ValueError):
            break
    return str(value)

# The app's parks, by token: the dashboard's park=... and the report's "park" (park_tokens_ in the Java, which
# maps it to its own pose constant), and the app's names for them (park_options_). A task's park is the one
# whose elbow (A4) bends the same way as its move_to_park.target_joint_position. One since 2026-12: the
# elbow-negative park went with Apple Pluck and Restricted Plane (archive/legacy_tasks/), so a task whose park
# bends the elbow negative is refused (settings_problem); park_of still names the side, for the first-move check.
PARKS: List[str] = ["elbow_pos"]
PARK_OPTIONS: List[str] = ["Elbow positive (every task)"]
PARK_KEY = "move_to_park.target_joint_position"


def park_of(park_deg) -> str:
    """The side of the straight elbow a park pose (A1..A7, degrees) is on: elbow_pos if A4 > 0, elbow_neg if A4 < 0
    (not a park the app has any more: settings_problem refuses it).
    ValueError for A4 = 0 (a straight elbow is neither) or a pose that is not seven numbers."""
    try:
        joints = [float(v) for v in park_deg]
    except (TypeError, ValueError):
        raise ValueError(f"{PARK_KEY} is not a list of numbers: {park_deg!r}") from None
    if len(joints) != 7:
        raise ValueError(f"{PARK_KEY} must have 7 joints, got {len(joints)}")
    if joints[3] == 0.0:
        raise ValueError(f"{PARK_KEY} has A4 = 0, a straight elbow: neither park")
    return "elbow_pos" if joints[3] > 0 else "elbow_neg"


# The task YAML's keys, in the order the app asks for them (the park last).
SETTINGS = ("smartpad.send_period_ms", "smartpad.remote_ip", "smartpad.stiffness_profile",
            "smartpad.damping", "smartpad.nullspace_stiffness", PARK_KEY)


def settings_problem(values: Dict[str, object]) -> Optional[str]:
    """None if the task's smartpad.* values are all among the app's choices and its park pose names a park,
    else the first reason."""
    try:
        if int(values["smartpad.send_period_ms"]) not in SEND_PERIODS_MS:
            return f"smartpad.send_period_ms must be one of {SEND_PERIODS_MS}"
        if str(values["smartpad.remote_ip"]) not in REMOTE_IPS:
            return f"smartpad.remote_ip must be one of {REMOTE_IPS}"
        if str(values["smartpad.stiffness_profile"]) not in SMARTPAD_PROFILES:
            return f"smartpad.stiffness_profile must be one of {list(SMARTPAD_PROFILES)}"
        if not any(abs(float(values["smartpad.damping"]) - d) < 1e-9 for d in DAMPINGS):
            return f"smartpad.damping must be one of {DAMPINGS}"
        if not any(abs(float(values["smartpad.nullspace_stiffness"]) - k) < 1e-9 for k in NULLSPACE_STIFFNESSES):
            return f"smartpad.nullspace_stiffness must be one of {NULLSPACE_STIFFNESSES}"
        if park_of(values[PARK_KEY]) not in PARKS:
            return (f"{PARK_KEY} bends the elbow negative (A4 < 0): the SmartPad app has only the elbow-positive "
                    f"park since 2026-12")
    except KeyError as exc:
        return f"{exc.args[0]} is missing"
    except (TypeError, ValueError) as exc:
        return f"a smartpad setting is not valid: {exc}"
    return None

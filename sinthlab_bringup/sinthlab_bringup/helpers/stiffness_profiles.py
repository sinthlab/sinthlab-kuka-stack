"""The SmartPad app's settings: its stiffness profiles and the other choices it offers.

Every list here is a copy of the matching array in sunrise_controller_code/LbrImpedanceControlServer.java
(test_smartpad_settings.py checks they are equal). Each task's YAML picks one of each under `smartpad.*`;
the dashboard sends those to the app (experiment_ctrl_gui/smartpad_sender.py), with the task's park (from the
sign of A4 in move_to_park.target_joint_position), and the app accepts only values from its own lists.
"""
from typing import Dict, List, Optional

# The SmartPad app's stiffness profiles {X, Y, Z, A, B, C} -- a copy of stiffness_profiles_ /
# stiffness_vals_ in sunrise_controller_code/LbrImpedanceControlServer.java, kept in step with it. Every
# experiment's stiffness_profile must be one of these (checked at import).
SMARTPAD_PROFILES: Dict[str, List[float]] = {
    "Uniform 100": [100.0, 100.0, 100.0, 300.0, 300.0, 300.0],
    "Uniform 400": [400.0, 400.0, 400.0, 300.0, 300.0, 300.0],
    "Uniform 1000": [1000.0, 1000.0, 1000.0, 300.0, 300.0, 300.0],
    "Z lock 2500, X/Y 1000, rot 120": [1000.0, 1000.0, 2500.0, 120.0, 120.0, 120.0],
}


def required_profile(experiment: str) -> str:
    """Required cabinet profile for tasks on the free-move orchestrator."""
    return "Uniform 1000" if experiment == "free_move" else "Z lock 2500, X/Y 1000, rot 120"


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

# The app's park poses, by token: the dashboard's park=... and the report's "park" (park_tokens_ in the
# Java, which maps each to its own pose constant), and the app's names for them (park_options_). A task's
# park is the one whose elbow (A4) bends the same way as its move_to_park.target_joint_position.
PARKS: List[str] = ["elbow_neg", "elbow_pos"]
PARK_OPTIONS: List[str] = ["Elbow negative (Apple Pluck, Restricted Plane)",
                           "Elbow positive (maze, rails, Free Move, other tasks)"]
PARK_KEY = "move_to_park.target_joint_position"


def park_of(park_deg) -> str:
    """The park token for a park pose (A1..A7, degrees): elbow_pos if A4 > 0, elbow_neg if A4 < 0.
    ValueError for A4 = 0 (a straight elbow is neither) or a pose that is not seven numbers."""
    try:
        joints = [float(v) for v in park_deg]
    except (TypeError, ValueError):
        raise ValueError(f"{PARK_KEY} is not a list of numbers: {park_deg!r}") from None
    if len(joints) != 7:
        raise ValueError(f"{PARK_KEY} must have 7 joints, got {len(joints)}")
    if joints[3] == 0.0:
        raise ValueError(f"{PARK_KEY} has A4 = 0, a straight elbow: neither park")
    return PARKS[1] if joints[3] > 0 else PARKS[0]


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
        park_of(values[PARK_KEY])
    except KeyError as exc:
        return f"{exc.args[0]} is missing"
    except (TypeError, ValueError) as exc:
        return f"a smartpad setting is not valid: {exc}"
    return None

"""Reach Map: Free Move in the frontal plane, mapping how far this monkey reaches in each direction; the Reach Map
view turns the run into his profile's reach (helpers/reach_map.py). Run once or twice per animal (he sits in the same
place every day), from his profile rather than the task menu. It starts where the vertical tasks do."""
from sinthlab_bringup.helpers.tasks.base import PROFILE, TaskSpec
from sinthlab_bringup.helpers.tasks.free_move import LONG_MOVE_STATS

TASKS = [
    TaskSpec(
        key="reach_map", label="Reach Map", group=PROFILE, unit="session", docs="reach-map",
        summary="Measure reach in each direction and save the results to the monkey’s profile.",
        paradigms=(("each_move", "Long moves"), ("new_best", "New best")), paradigm_param="long_move.reward",
        task_settings=("long_move.min_m", "long_move.min_gap_sec", "reach_map.margin_m", "reach_map.min_m",
                       "reach_map.percentile"),
        # The reward (long_move.reward: each_move / new_best) and the New-best settings are live; the box is per-run.
        live=("long_move.*", "reach_map.*"),
        stats=LONG_MOVE_STATS,
        outcomes=("session_end",), steps=("session_end",),
    ),
]

OWNS = ("reach_map.*",)

LABELS = {
    "reach_map.margin_m": "Minimum improvement for a new best [m]",
    "reach_map.min_m": "Minimum reach to include [m]",
    "reach_map.percentile": "Comfortable reach percentile",
}

LIMITS = {
    "reach_map.sectors": (4, 36),
    "reach_map.margin_m": (0.0, 0.05),
    "reach_map.min_m": (0.0, 0.10),
    "reach_map.percentile": (50.0, 100.0),
}

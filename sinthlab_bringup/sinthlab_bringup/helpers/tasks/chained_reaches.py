"""Chained Reaches: two cued reaches per trial, linked at a right angle, the second cue lit at the corner
(helpers/chain_reach.py). The step between Cued Reaches and the Maze: the tabs go from a felt L, through a felt T (the
maze's T junction, cued), to free in the plane. It starts where Cued Reaches Free does."""
from sinthlab_bringup.helpers.tasks.base import TaskSpec


def _check(values, subject):
    from sinthlab_bringup.helpers import chain_reach
    return chain_reach.params_problem(values)    # the legs and the box, together


TASKS = [
    TaskSpec(
        key="chained_reach", label="Chained Reaches", group="cued_reaching", docs="chained-reaches",
        summary="Two cued reaches per trial at a right angle: the second cue lights at the corner.",
        paradigms=(("felt_l", "Felt L"), ("felt_t_retry", "Felt T, can correct"), ("felt_t", "Felt T, one choice"),
                   ("free", "Free")), paradigm_param="chain.mode",
        task_settings=("chain.first", "chain.leg_m", "chain.corner_radius_m", "chain.end_tol_m", "chain.cone_deg",
                       "ring_cue.off_at", "force_release.snatch_after_sec"),
        # The track (felt L, felt T, free), the directions and the legs are all live (actions/chain_reach.py checks
        # every change against the box); rail_axis and the box are per-run.
        live=("chain.*",),
        check=_check,
    ),
]

OWNS = ("chain.*",)

LABELS = {
    "chain.mode": "Track (tab)",
    "chain.first": "First-leg directions",
    "chain.leg_m": "Leg length [m]",
    "chain.corner_radius_m": "Corner radius [m]",
    "chain.end_tol_m": "Goal tolerance [m]",
    "chain.cone_deg": "Target cone [deg]",
}

# How the legs fit the box is checked in helpers/chain_reach.py.
LIMITS = {
    "chain.leg_m": (0.03, 0.10),
    "chain.corner_radius_m": (0.0, 0.03),
    "chain.end_tol_m": (0.003, 0.03),
    "chain.cone_deg": (1.0, 44.0),
}

CHOICES = {
    "chain.mode": ["felt_l", "felt_t_retry", "felt_t", "free"],   # helpers/chain_reach.MODES
}

# chain.mode is the tab: the rails' corner and tolerance when felt, the cone when free.
PARADIGM_ONLY = {
    "chain.corner_radius_m": ("felt_l", "felt_t_retry", "felt_t"),
    "chain.end_tol_m": ("felt_l", "felt_t_retry", "felt_t"),
    "chain.cone_deg": ("free",),
}

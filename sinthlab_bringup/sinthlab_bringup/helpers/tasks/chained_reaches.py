"""Chained Reaches: two cued reaches per trial, linked at a right angle, the second cue lit at the corner
(helpers/chain_reach.py). The step between Cued Reaches and the Maze: the tabs go from a felt L, through a felt T (the
maze's T junction, cued), to free in the plane. It starts where Cued Reaches Free does."""
from sinthlab_bringup.helpers.tasks.base import Average, Fraction, TaskSpec, scored, yes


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
        outcomes=("reach", "reach_wrong"), steps=("corner", "reach"), cues=("target",),
        plan="chain", plan_fields=("first", "second", "mode"), live_view="chain",
        # Felt L cannot go wrong (the felt holds him to the L), so its trials are not scored.
        correct=Fraction("right", "Goal", "Trials that reached the goal, of those that ended at the goal, a wrong arm "
                         "or a wrong leg (Felt L, which cannot go wrong, left out)",
                         lambda r: scored("correct")(r) and r.get("paradigm") != "felt_l", yes("correct")),
        stats=(
            Fraction("corner", "Corner reached", "Trials that got round to the second cue, of those past the go cue",
                     scored("corner"), yes("corner"), column="pct_corner"),
            Average("end_s", "Time to goal", "Median, from the go cue to the goal", "end_s", counted=yes("correct"),
                    column="median_end_s"),
            # Only Felt T, can correct, offers a wrong end first: the other tabs always record 0.
            Fraction("clean", "", "Felt T, can correct: goals with no wrong end first, over goals",
                     lambda r: r.get("paradigm") == "felt_t_retry" and yes("correct")(r) and r.get("wrong_ends") != "",
                     lambda r: r.get("wrong_ends") == "0", column="pct_clean", live=0, summary=False),
        ),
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
    # A list: any of these, each once (helpers/free_reach.DIRECTIONS). The dashboard draws a check box each.
    "chain.first": ["right", "left", "down", "up"],
}

# chain.mode is the tab: the rails' corner and tolerance when felt, the cone when free.
PARADIGM_ONLY = {
    "chain.corner_radius_m": ("felt_l", "felt_t_retry", "felt_t"),
    "chain.end_tol_m": ("felt_l", "felt_t_retry", "felt_t"),
    "chain.cone_deg": ("free",),
}

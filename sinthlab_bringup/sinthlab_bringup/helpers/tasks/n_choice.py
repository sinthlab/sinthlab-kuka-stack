"""N-Choice with depleting rewards on an asterisk of rails (actions/n_choice.py, helpers/bandit_schedule.py): the
chosen rail's reward probability drops and the others' recover. It starts where Cued Reaches Vertical does (the middle
of the arm's vertical span), so rails can go up and down."""
from sinthlab_bringup.helpers.tasks.base import ELASTIC, Fraction, TaskSpec, Total, scored, yes


def _chosen(rows):
    return [r for r in rows if r.get("choice")]


def _switches(rows):
    c = _chosen(rows)
    return sum(a["choice"] != b["choice"] for a, b in zip(c, c[1:])), max(0, len(c) - 1)


def _counts(rows):
    counts = {}
    for r in _chosen(rows):
        counts[r["choice"]] = counts.get(r["choice"], 0) + 1
    return "; ".join(f"{k}={n}" for k, n in sorted(counts.items()))

TASKS = [
    TaskSpec(
        key="n_choice", label="N-Choice", group="choices", docs="n-choice",
        summary="Reward probability drops for the chosen rail and recovers for the others.",
        # How many choices (free_move.ray_layout, per run), evenly spaced: work up from 2 over sessions. A Task
        # setting, not tabs (rig results 2026-12-07, follow-up 4).
        paradigms=(("2", "2 choices"), ("3", "3"), ("4", "4"), ("5", "5"), ("6", "6"), ("7", "7"), ("8", "8")),
        paradigm_param="free_move.ray_layout", paradigm_tabs=False,
        task_settings=("free_move.ray_layout", "n_choice.p_max", "n_choice.p_min", "n_choice.deplete",
                       "n_choice.recover", "n_choice.start", "n_choice.end_tol_m", "free_move.ray_rotated",
                       "free_move.ray_length_m", "free_move.ray_junction_m") + ELASTIC,
        # The asterisk (free_move.rail_axis, ray_layout, ray_rotated, ray_length_m) is per-run (Zach, 2026-12-13): Start
        # checks the orientation chosen (helpers/rail_shapes.shape_problem).
        live=("n_choice.*",),
        outcomes=("choice", "choice_unrewarded"), steps=("choice",), plan="n_choice", plan_fields=("p",),
        live_view="rays",
        correct=Fraction("right", "Chose best", "A direction with the highest reward probability, of the choices he "
                         "made", scored("chose_best"), yes("chose_best")),
        stats=(
            Fraction("rewarded", "Rewarded", "Choices that paid, of all choices", lambda r: bool(r.get("choice")),
                     yes("rewarded"), column="reward_rate", live=0),
            Total("switched", "Switched", "Choices of a different direction from the one before", _switches,
                  column="pct_switch", unit="%"),
            Total("choice_counts", "", "choices per direction (direction=n; ...)", _counts, column="choice_counts"),
        ),
    ),
]

OWNS = ("n_choice.*", "free_move.ray_*")

LABELS = {
    "n_choice.p_max": "Highest reward probability",
    "n_choice.p_min": "Lowest reward probability",
    "n_choice.deplete": "Depletion per choice",
    "n_choice.recover": "Recovery per choice",
    "n_choice.start": "Initial reward probabilities",
    "n_choice.end_tol_m": "End tolerance [m]",
    "free_move.ray_length_m": "Rail length [m]",
    "free_move.ray_junction_m": "Open junction, along each rail [m]",
    "free_move.ray_rotated": "Rotated half a step (2 vertical, 3 upside-down Y, 4 X)",
    "free_move.ray_layout": "Number of choices",
}

LIMITS = {
    "n_choice.end_tol_m": (0.005, 0.03),
    "n_choice.p_max": (0.0, 1.0),
    "n_choice.p_min": (0.0, 1.0),
    "n_choice.deplete": (0.0, 1.0),
    "n_choice.recover": (0.0, 1.0),
    "free_move.ray_length_m": (0.02, 0.15),
    "free_move.ray_junction_m": (0.0, 0.05),
}

CHOICES = {
    "n_choice.start": ["full", "random"],                    # helpers/bandit_schedule.STARTS
    "free_move.ray_layout": ["2", "3", "4", "5", "6", "7", "8"],   # helpers/rail_shapes.LAYOUT_COUNTS
}

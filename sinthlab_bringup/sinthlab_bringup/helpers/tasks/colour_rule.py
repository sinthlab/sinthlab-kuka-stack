"""The Color Rule with unsignaled reversals (helpers/rule_schedule.py): the ring's colour says which end pays, and the
rule reverses without warning at criterion. Rail or No rail is the run's option (free_move.rail_axis, per-run), with
the same criterion. It reuses the centre-out reach (centre_out.*, owned by cued_reaches.py) with its mode fixed to
the rule."""
from sinthlab_bringup.helpers.tasks.base import TaskSpec

TASKS = [
    TaskSpec(
        key="colour_rule", label="Color Rule", group="choices", docs="color-rule",
        summary="Ring color cues left or right. The rule reverses without warning at criterion.",
        paradigms=(("y", "Rail"), ("frontal", "No rail")), paradigm_param="free_move.rail_axis",
        task_settings=("rule.red_end", "rule.window", "rule.criterion_pct", "rule.min_trials", "rule.max_repeats",
                       "centre_out.end_tol_m", "centre_out.free_reach_m"),
        hidden=("centre_out.enabled", "centre_out.target",
                "centre_out.max_repeats", "centre_out.quarter_left", "centre_out.quarter_right"),
        # The centre-out mode is fixed to the rule, so of centre_out.* only the reach distances are live.
        live=("rule.*", "centre_out.end_tol_m", "centre_out.free_reach_m"),
    ),
]

OWNS = ("rule.*",)

LABELS = {
    "rule.red_end": "Red target in the first block",
    "rule.window": "Criterion window [choices]",
    "rule.criterion_pct": "Criterion [% correct]",
    "rule.min_trials": "Min choices per block",
    "rule.max_repeats": "Max repeats of one color",
}

LIMITS = {
    "rule.window": (1, 100),
    "rule.criterion_pct": (50.0, 100.0),
    "rule.min_trials": (1, 200),
    "rule.max_repeats": (0, 20),
}

CHOICES = {
    "rule.red_end": ["left", "right", "down", "up"],          # the node refuses an end its rail lacks
}

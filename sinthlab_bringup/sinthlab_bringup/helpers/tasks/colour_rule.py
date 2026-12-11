"""The Color Rule with unsignaled reversals (helpers/rule_schedule.py): the ring's colour says which end pays, and the
rule reverses without warning at criterion. Rail or No rail is the run's option (free_move.rail_axis, per-run), with
the same criterion. It reuses the centre-out reach (centre_out.*, owned by cued_reaches.py) with its mode fixed to
the rule."""
from sinthlab_bringup.helpers.tasks.base import ELASTIC, Fraction, TaskSpec, Total, scored, yes


def _choices_to_criterion(rows):
    """Mean choices per completed block (a block is complete once a later one starts)."""
    blocks = {}
    for r in rows:
        if scored("correct")(r) and str(r.get("block") or "").isdigit():
            blocks[int(r["block"])] = blocks.get(int(r["block"]), 0) + 1
    last = max((int(r["block"]) for r in rows if str(r.get("block") or "").isdigit()), default=0)
    done = [n for b, n in blocks.items() if b < last]
    return sum(done) / len(done) if done else None

TASKS = [
    TaskSpec(
        key="colour_rule", label="Color Rule", group="choices", docs="color-rule",
        summary="Ring color cues left or right. The rule reverses without warning at criterion.",
        paradigms=(("y", "Rail"), ("frontal", "No rail")), paradigm_param="free_move.rail_axis",
        task_settings=("rule.red_end", "rule.window", "rule.criterion_pct", "rule.min_trials", "rule.max_repeats",
                       "centre_out.end_tol_m", "centre_out.free_reach_m") + ELASTIC,
        hidden=("centre_out.enabled", "centre_out.target",
                "centre_out.max_repeats", "centre_out.quarter_left", "centre_out.quarter_right"),
        # The centre-out mode is fixed to the rule, so of centre_out.* only the reach distances are live.
        live=("rule.*", "centre_out.end_tol_m", "centre_out.free_reach_m"),
        outcomes=("reach", "reach_wrong"), steps=("reach",), cues=("cue_colour", "target"), live_view="rule",
        # The Run view shows the criterion window instead (the rule's own running accuracy).
        correct=Fraction("right", "Correct", "The end the colour means, of the choices he made", scored("correct"),
                         yes("correct"), live=0),
        stats=(
            Total("reversals", "Reversals", "Rule reversals reached",
                  lambda rows: sum(r.get("reversal") == "1" for r in rows), column="n_reversals"),
            Total("to_criterion", "Choices to criterion", "Mean choices per completed block", _choices_to_criterion,
                  text=lambda x: f"{x:.0f}", column="choices_to_criterion"),
        ),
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

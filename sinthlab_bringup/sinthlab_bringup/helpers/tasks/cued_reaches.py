"""Cued Reaches: one reach per trial, on a card with a tab per variant.

  Horizontal, Vertical   from the centre of one rail to an end (actions/centre_out.py): either end, restricted cued
                         (the cue's direction only), cued and can correct, or cued with one choice. The experiment keys
                         stay move_horizontal / move_vertical (the centre-out tasks on main), so their recordings stay
                         comparable with earlier ones. Vertical starts 5 cm lower, in the middle of its rail.
  Rails (switchable)     one rail, horizontal or vertical (rails.axis, live), switched between trials with no restart.
                         Both run from Vertical's start, checked at start-up (helpers/switch_rails.py).
  Free (3-D)             the same cue modes with no rail: free in 3-D inside a box, only the reach's part in the plane
                         facing him scored, with jump and bump perturbations (actions/free_reach.py). It starts where
                         N-Choice and Vertical do.

The rails' hard end (hard_end.*, helpers/hard_end.py): one end of the rail stiffer than the other (the elastic, per
side), swapped between blocks with no signal or (Restricted cued) mixed trial by trial, felt only or cued by the ring.

This file also owns the centre-out reach's settings (centre_out.*), which the Color Rule reuses.
"""
from sinthlab_bringup.helpers.tasks.base import Average, Card, ELASTIC, Fraction, TaskSpec, scored, yes

CARD = Card("cued_reach", "Cued Reaches", "One reach per trial: along a rail, or free in 3-D with jumps and bumps.",
            docs="cued-reaches")

# The centre-out goal (centre_out.target). It is live, so these tabs also switch it during a run, from the next trial:
# restricted cued (the cue's direction only) -> cued, can correct (both directions open; the wrong end does nothing,
# he goes on to the cued end) -> cued, one choice (the wrong end ends the trial and parks at once) -> either end.
_CENTRE_OUT = (("either", "Either end"), ("restricted", "Restricted cued"), ("retry", "Cued, can correct"),
               ("cued", "Cued, one choice"))
_CUED_TASK = ("centre_out.max_repeats", "centre_out.end_tol_m", "centre_out.wrong_timeout_sec",
              "ring_cue.off_at", "force_release.snatch_after_sec") + ELASTIC
# The rails' hard end (helpers/hard_end.py); hard_end.first stays in the YAML (random by default).
_HARD_END = ("hard_end.enabled", "hard_end.stiffness_n_per_m", "hard_end.schedule", "hard_end.block_trials",
             "hard_end.hard_fraction", "hard_end.cue")


def _free_check(values, subject):
    from sinthlab_bringup.helpers import free_reach
    return free_reach.params_problem(values)    # the reach, its perturbations and the box, together


def _rail_check(values, subject):
    from sinthlab_bringup.helpers import hard_end
    if "hard_end.hard_fraction" not in values:
        return None
    return hard_end.mix_problem(values["hard_end.hard_fraction"])


# Scored only on the cued tabs where he can be wrong (restricted cued has one end open), by the first end he reached
# (can correct: before any correction).
_RAIL_CORRECT = Fraction("right", "Correct", "Cued trials: the first end he reached was the cued end, of the cued "
                         "trials he completed", lambda r: r.get("paradigm") in ("cued", "retry")
                         and scored("first_correct")(r), yes("first_correct"))


def _side_bias(rail, end, own):
    """Reaches to `end` of all reaches on `rail` (own: the task's only rail; else the trial's, rails.axis)."""
    on = (lambda r: bool(r.get("chosen_end"))) if own else (
        lambda r: bool(r.get("chosen_end")) and (r.get("rail") or "horizontal") == rail)
    return Fraction(f"{end}_reaches", f"{end.capitalize()} reaches" + ("" if own else f" · {rail}"),
                    "Side bias: reaches that went to this end, of all reaches" + ("" if own else f" on the {rail} rail"),
                    on, lambda r: r.get("chosen_end") == end, column=f"pct_{end}",
                    only_if=None if own else (lambda rows: any(on(r) for r in rows)))


def _rail(key, variant, rails, extra_settings=(), extra_live=()):
    own = len(rails) == 1
    return TaskSpec(key=key, label=f"Cued Reaches · {variant}", group="cued_reaching", summary=CARD.summary,
                    card=CARD.key, variant=variant, paradigms=_CENTRE_OUT, paradigm_param="centre_out.target",
                    task_settings=extra_settings + _CUED_TASK + _HARD_END, live=("centre_out.*", "hard_end.*") + extra_live,
                    check=_rail_check,
                    correct=_RAIL_CORRECT, outcomes=("reach", "reach_wrong"), steps=("reach",), live_view="rail",
                    stats=tuple(_side_bias(rail, {"horizontal": "left", "vertical": "up"}[rail], own) for rail in rails))


def _free_correct(name, label, hint, which, **kw):
    """Cued reaches only: on Any direction every reach is right."""
    return Fraction(name, label, hint, lambda r: r.get("paradigm") == "cued" and scored("correct")(r) and which(r),
                    yes("correct"), **kw)


_PERTURBED = yes("perturbed")


TASKS = [
    _rail("move_horizontal", "Horizontal", ("horizontal",)),
    _rail("move_vertical", "Vertical", ("vertical",)),
    _rail("move_rails", "Rails (switchable)", ("horizontal", "vertical"), ("rails.axis",), ("rails.axis",)),
    TaskSpec(
        key="move_free", label="Cued Reaches · Free", group="cued_reaching", summary=CARD.summary,
        card=CARD.key, variant="Free (3-D)",
        paradigms=(("either", "Any direction"), ("cued", "Cued")), paradigm_param="free_reach.cue",
        task_settings=("free_reach.distance_m", "free_reach.cone_deg", "free_reach.directions",
                       "free_reach.cue_delay_min_sec", "free_reach.cue_delay_max_sec", "perturb.kind",
                       "perturb.probability", "perturb.jump_m", "perturb.jump_angles_deg",
                       "perturb.jump_delay_min_sec", "perturb.jump_delay_max_sec", "perturb.bump_force_n",
                       "perturb.bump_sec", "perturb.bump_angles_deg", "perturb.bump_at_m", "perturb.bump_depth_force_n",
                       "perturb.bump_depth_rules", "ring_cue.off_at", "force_release.snatch_after_sec") + ELASTIC,
        # The cue, the reach, the perturbations and the grip are all live (actions/free_reach.py checks every change
        # against the box); rail_axis and the box are per-run.
        live=("free_reach.*", "perturb.*", "grip.*"),
        check=_free_check,
        outcomes=("reach", "reach_wrong"), steps=("grip", "reach"), cues=("target",),
        plan="free_reach", plan_fields=("cue",), live_view="free_reach",
        # The Run view shows standard and perturbed apart instead: the comparison the perturbations are for.
        correct=_free_correct("right", "Correct", "Cued trials: a reach in the cued direction, of the cued reaches he "
                              "made", lambda r: True, live=0),
        stats=(
            _free_correct("right_standard", "Correct · standard", "Cued reaches with no jump or bump",
                          lambda r: not _PERTURBED(r), column="pct_right_standard",
                          only_if=lambda rows: any(_PERTURBED(r) for r in rows)),
            _free_correct("right_perturbed", "Correct · perturbed", "Cued reaches with a jump or bump", _PERTURBED,
                          column="pct_right_perturbed", only_if=lambda rows: any(_PERTURBED(r) for r in rows)),
            _free_correct("right_depth_against", "", "cued reaches with a bump against his depth movement",
                          lambda r: _PERTURBED(r) and r.get("depth_rule") == "against",
                          column="pct_right_depth_against", live=0, summary=False),
            _free_correct("right_depth_with", "", "cued reaches with a bump with his depth movement",
                          lambda r: _PERTURBED(r) and r.get("depth_rule") == "with",
                          column="pct_right_depth_with", live=0, summary=False),
            Average("grip", "Grip time", "Median, from the go cue to the grip", "grip_s", column="median_grip_s",
                    live=10),
        ),
    ),
]

OWNS = ("centre_out.*", "rails.*", "hard_end.*", "free_reach.*", "perturb.*", "grip.*")

LABELS = {
    "centre_out.max_repeats": "Max repeats at the same end",
    "centre_out.end_tol_m": "End tolerance [m]",
    "centre_out.wrong_timeout_sec": "Time-out after a wrong choice [s]",
    "centre_out.free_reach_m": "No-rail choice distance [m]",
    "centre_out.target": "Goal end (tab)",
    "hard_end.enabled": "Hard end: one end stiffer",
    "hard_end.stiffness_n_per_m": "Hard end stiffness [N/m]",
    "hard_end.block_trials": "Hard end swaps every [trials]",
    "hard_end.first": "Hard end in block 1",
    "hard_end.schedule": "Hard end schedule",
    "hard_end.hard_fraction": "Hard reaches, fraction of trials",
    "hard_end.cue": "Cue the hard end (ring colour)",
    "rails.axis": "Rail",
    "rails.left_m": "Horizontal rail, left end [m]",
    "rails.right_m": "Horizontal rail, right end [m]",
    "rails.down_m": "Vertical rail, lower end [m]",
    "rails.up_m": "Vertical rail, upper end [m]",
    "free_reach.distance_m": "Reach length [m]",
    "free_reach.cone_deg": "Target cone [deg]",
    "free_reach.directions": "Cued directions",
    "free_reach.cue_delay_min_sec": "Cue before go, min [s]",
    "free_reach.cue_delay_max_sec": "Cue before go, max [s]",
    "free_reach.cue": "Cue (tab)",
    "perturb.kind": "Perturbation",
    "perturb.probability": "Perturbed trials [fraction]",
    "perturb.jump_m": "Jump size [m]",
    "perturb.jump_angles_deg": "Jump angles from the cue [deg]",
    "perturb.jump_delay_min_sec": "Jump after go, earliest [s]",
    "perturb.jump_delay_max_sec": "Jump after go, latest [s]",
    "perturb.bump_force_n": "Bump force [N]",
    "perturb.bump_sec": "Bump duration [s]",
    "perturb.bump_angles_deg": "Bump angles from the cue [deg]",
    "perturb.bump_at_m": "Bump after pulling [m]",
    "perturb.bump_depth_force_n": "Bump depth force [N]",
    "perturb.bump_depth_rules": "Bump depth vs his movement",
    "perturb.bump_depth_still_mps": "Still in depth below [m/s]",
}

LIMITS = {
    # How close to a rail end counts as reaching it.
    "centre_out.end_tol_m": (0.005, 0.03),
    # The colour rule, No rail: how far left or right is a choice.
    "centre_out.free_reach_m": (0.03, 0.2),
    # Cued: at most this many trials in a row to the same end (0 = no cap).
    "centre_out.max_repeats": (0, 20),
    "centre_out.wrong_timeout_sec": (0.0, 60.0),
    # The hard end's side of the rail: the elastic's range (admittance_step.SPRING_MAX_N_PER_M); its block, in trials.
    "hard_end.stiffness_n_per_m": (0.0, 400.0),
    "hard_end.block_trials": (1, 10000),
    "hard_end.hard_fraction": (0.0, 1.0),
    # The switchable rails' ends, from the start (the vertical one is limited upward by reach).
    "rails.left_m": (0.02, 0.30),
    "rails.right_m": (0.02, 0.30),
    "rails.down_m": (0.02, 0.30),
    "rails.up_m": (0.02, 0.30),
    # Free (actions/free_reach.py, helpers/free_reach.py); how they fit the box is checked there.
    "free_reach.distance_m": (0.02, 0.15),
    "free_reach.cone_deg": (1.0, 44.0),
    "free_reach.block_trials": (1, 50),
    "free_reach.cue_delay_min_sec": (0.0, 5.0),
    "free_reach.cue_delay_max_sec": (0.0, 5.0),
    "perturb.probability": (0.0, 1.0),
    "perturb.max_in_row": (0, 10),
    "perturb.jump_m": (0.0, 0.03),
    "perturb.bump_force_n": (0.0, 15.0),    # 15 N for 0.5 s at damping 40 moves the apple 19 cm: the box bounds it
    "perturb.jump_sec": (0.05, 1.0),       # 3 cm in 0.05 s peaks at 1.1 m/s, under the 1.5 m/s safety trip
    "perturb.bump_sec": (0.05, 1.0),
    "perturb.jump_delay_min_sec": (0.0, 3.0),
    "perturb.jump_delay_max_sec": (0.0, 3.0),
    "perturb.bump_at_m": (0.005, 0.14),
    "perturb.bump_depth_force_n": (0.0, 15.0),
    "perturb.bump_depth_still_mps": (0.0, 0.3),
    "grip.threshold_n": (1.0, 30.0),
    "grip.hold_sec": (0.0, 0.5),
    "grip.move_m": (0.002, 0.03),
}

CHOICES = {
    "rails.axis": ["horizontal", "vertical"],                            # helpers/switch_rails.AXES
    # helpers/reach_targets.modes_for: either | cued | an end's name. The node refuses an end its rail
    # does not have (left / right on the vertical rail, down / up on the horizontal one).
    "centre_out.target": ["either", "restricted", "retry", "cued", "rule"],   # helpers/reach_targets.modes_for
    "centre_out.quarter_*": ["0", "1", "2", "3"],             # the ring's quarters
    "hard_end.first": ["random", "left", "right", "down", "up"],   # helpers/hard_end.FIRST; the node refuses another rail's
    "hard_end.schedule": ["side_blocks", "interleaved"],      # helpers/hard_end.SCHEDULES
    "free_reach.cue": ["either", "cued"],                     # helpers/free_reach.CUES
    "perturb.kind": ["none", "jump", "bump"],                 # helpers/free_reach.PERTURBS
}

STEPS = {
    "centre_out.max_repeats": 1,
    "hard_end.stiffness_n_per_m": 10,
    "hard_end.block_trials": 1,
    "hard_end.hard_fraction": 0.05,
}

PARADIGM_ONLY = {
    # The rails, whose tab is centre_out.target.
    "centre_out.max_repeats": ("cued", "retry", "restricted"),
    "centre_out.wrong_timeout_sec": ("cued",),
    "hard_end.schedule": ("restricted",),
    "hard_end.hard_fraction": ("restricted",),
    # The Color Rule, whose tab is Rail / No rail (free_move.rail_axis).
    "centre_out.free_reach_m": ("frontal",),
    "centre_out.end_tol_m": ("y", "x", "z", "either", "cued", "retry", "restricted"),
    # Free, whose tab is free_reach.cue: the cue and the perturbations only when cued.
    "perturb.*": ("cued",),
    "free_reach.directions": ("cued",),
    "free_reach.cone_deg": ("cued",),
    "free_reach.block_trials": ("cued",),
}

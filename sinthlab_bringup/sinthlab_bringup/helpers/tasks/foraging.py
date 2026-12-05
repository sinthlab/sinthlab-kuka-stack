"""Foraging (helpers/forage.py): search a felt arena for hidden reward zones, one environment per session (a new one
each day). The tabs pick the space (the plane facing him, or 3-D); the arena and today's zones are per-run."""
from sinthlab_bringup.helpers.tasks.base import TaskSpec


def _check(values, subject):
    from sinthlab_bringup.helpers import forage
    return forage.params_problem(values, subject)    # today's zones must fit the arena


TASKS = [
    TaskSpec(
        key="forage", label="Foraging", group="search", docs="foraging",
        summary="Search the arena for hidden rewards. One environment per session, new each day.",
        paradigms=(("frontal", "Plane"), ("none", "3-D")), paradigm_param="free_move.rail_axis",
        task_settings=("forage.n_zones", "forage.zone_radius_m", "free_move.box.shape", "forage.dwell_sec",
                       "warm.mode", "warm.start_factor", "warm.shrink_trials", "warm.fade_trials",
                       "probe.probability", "forage.time_limit_sec", "forage.seed"),
        # The dwell, the warm-zone cue and probes are live. The environment (the arena, its shape and today's zones)
        # is per-run: it must not change within the session.
        live=("forage.time_limit_sec", "forage.dwell_sec", "forage.probe_sec", "warm.*", "probe.*"),
        check=_check,
    ),
]

OWNS = ("forage.*", "warm.*", "probe.*", "free_move.box.shape")

LABELS = {
    "forage.n_zones": "Zones",
    "forage.zone_radius_m": "Zone radius [m]",
    "free_move.box.shape": "Arena shape",
    "forage.dwell_sec": "Dwell to pay [s]",
    "forage.time_limit_sec": "Search time limit [s]",
    "forage.seed": "Environment (0 = today's)",
    "warm.mode": "Warm-zone cue",
    "warm.start_factor": "Warm radius at first [x zone]",
    "warm.shrink_trials": "Trials to shrink",
    "warm.fade_trials": "Trials to fade",
    "probe.probability": "Probe trials [fraction]",
}

# Whether the zones fit the arena is checked in helpers/forage.py.
LIMITS = {
    "forage.n_zones": (1, 6),
    "forage.zone_radius_m": (0.01, 0.06),
    "forage.min_gap_m": (0.0, 0.1),
    "forage.wall_margin_m": (0.0, 0.05),
    "forage.start_clear_m": (0.0, 0.1),
    "forage.time_limit_sec": (5.0, 600.0),
    "forage.dwell_sec": (0.0, 5.0),
    "forage.probe_sec": (5.0, 120.0),
    "warm.start_factor": (1.0, 6.0),
    "warm.shrink_trials": (0, 50),
    "warm.fade_trials": (0, 50),
    "probe.probability": (0.0, 1.0),
    "probe.after_trial": (1, 500),
}

CHOICES = {
    "free_move.box.shape": ["rectangle", "ellipse"],           # helpers/forage.SHAPES
    "warm.mode": ["schedule", "always", "off"],                # helpers/forage.WARM_MODES
}

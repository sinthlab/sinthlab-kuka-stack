"""Foraging (helpers/forage.py): search a felt arena for hidden reward zones, one environment per session (a new one
each day). The tabs pick the space (the plane facing him, or 3-D); the arena and today's zones are per-run."""
from sinthlab_bringup.helpers.tasks.base import Average, Fraction, TaskSpec, Total, num, scored, yes

_SEARCHED = scored("all_found")      # a search: not a probe, not aborted


def _zones_found(rows):
    s = [r for r in rows if _SEARCHED(r)]
    return sum(int(num(r.get("n_found")) or 0) for r in s), sum(int(num(r.get("n_zones")) or 0) for r in s)


def _has_times(rows):
    return any(_SEARCHED(r) and num(r.get("t_all_s")) is not None for r in rows)


def _check(values, subject):
    from sinthlab_bringup.helpers import forage
    return forage.params_problem(values, subject)    # today's zones must fit the arena


TASKS = [
    TaskSpec(
        key="forage", label="Foraging", group="search", docs="foraging", queued_rewards=True,
        summary="Search the arena for hidden rewards. One environment per session, new each day.",
        paradigms=(("frontal", "Plane"), ("none", "3-D")), paradigm_param="free_move.rail_axis",
        task_settings=("forage.n_zones", "forage.zone_radius_m", "free_move.box.shape", "forage.dwell_sec",
                       "warm.mode", "warm.start_factor", "warm.shrink_trials", "warm.fade_factor", "warm.fade_trials",
                       "probe.probability", "probe.after_trial", "forage.probe_sec", "forage.time_limit_sec",
                       "forage.seed"),
        # The dwell, the warm-zone cue and probes are live. The environment (the arena, its shape and today's zones)
        # is per-run: it must not change within the session.
        live=("forage.time_limit_sec", "forage.dwell_sec", "forage.probe_sec", "warm.*", "probe.*"),
        check=_check,
        outcomes=("forage_done", "probe_end"), steps=("zone", "forage_done"), plan="forage", plan_fields=("zones",),
        live_view="arena",
        stats=(
            Total("zones_found", "Zones found", "Zones found, of all zones, over the searches", _zones_found,
                  column="pct_zones_found", unit="%"),
            Average("t_all_first3", "Time to all · first 3", "Median time to find every zone", "t_all_s",
                    counted=_SEARCHED, take=3, column="t_all_first3_s", digits=2, only_if=_has_times),
            Average("t_all_last3", "Time to all · last 3", "Median time to find every zone", "t_all_s",
                    counted=_SEARCHED, take=-3, column="t_all_last3_s", digits=2, only_if=_has_times),
            Average("t_all", "Time to all", "Median time to find every zone", "t_all_s", counted=_SEARCHED, live=5,
                    summary=False),
            Fraction("all_found", "", "searches that found every zone", _SEARCHED, yes("all_found"),
                     column="pct_all_found", live=0, summary=False),
            Total("n_searches", "", "trials with a search (not probes, not aborted)",
                  lambda rows: sum(_SEARCHED(r) for r in rows), column="n_searches"),
            Total("seed", "", "the environment's seed",
                  lambda rows: next((r.get("seed") for r in rows if r.get("seed")), ""), column="seed"),
        ),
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
    "warm.fade_factor": "Warm radius while fading [x zone]",
    "warm.fade_trials": "Trials to fade",
    "probe.probability": "Probe trials [fraction]",
    "probe.after_trial": "Probes from trial",
    "forage.probe_sec": "Probe length [s]",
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
    "warm.fade_factor": (1.0, 6.0),
    "warm.shrink_trials": (0, 50),
    "warm.fade_trials": (0, 50),
    "probe.probability": (0.0, 1.0),
    "probe.after_trial": (1, 500),
}

CHOICES = {
    "free_move.box.shape": ["rectangle", "ellipse"],           # helpers/forage.SHAPES
    "warm.mode": ["schedule", "always", "off"],                # helpers/forage.WARM_MODES
}

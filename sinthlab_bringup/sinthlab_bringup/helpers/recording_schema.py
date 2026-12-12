"""The trial file's columns, defined once. ROS-free: the recorder, the admittance, the force sensor and
analysis/validate_recording.py all import these, so the validator can no longer drift from what is written
(README.md section 7, Data Collected).

A trial file's header, in order:

    CORE                      every trial file (actions/trial_recorder.py)
    the experiment's own      the free-move node (every dashboard task): admittance_columns(shape), that is
                              ADMITTANCE, then TRACK on a tracked shape (actions/admittance_move.py)
    FSR                       last, when the run streams the force sensor (helpers/end_effector.py)

Experiment columns are appended after CORE, never substituted, so one loader reads every experiment.
"""
from __future__ import annotations

from typing import List, Optional

from sinthlab_bringup.helpers.rail_shapes import TRACKED_SHAPES

SCHEMA_VERSION = 1                 # in every sidecar (schema_version)

CORE: List[str] = (
    ["t", "t_wall", "t_ros", "fri_s", "fri_ns"]
    + ["x", "y", "z", "qx", "qy", "qz", "qw"]
    + [f"meas_A{i}" for i in range(1, 8)]
    + [f"cmd_A{i}" for i in range(1, 8)]
    + [f"ext_A{i}" for i in range(1, 8)]
    + ["tracking", "session", "quality", "safety", "drive", "control"]
    + ["event", "event_arg"]
)

# The admittance's equilibrium offset from the start [m] and the hand force that moved it [N].
ADMITTANCE: List[str] = ["eq_dx", "eq_dy", "eq_dz", "f_adm_x", "f_adm_y", "f_adm_z"]

# On a tracked shape (the generated maze, Chained Reaches' felt tracks: rail_shapes.TRACKED_SHAPES): the path the
# equilibrium is on (0 = the route, k = dead end k) and how far along it [m]; blank when free.
TRACK: List[str] = ["maze_path", "maze_s"]

# The apple's force sensor and the haptic strength (end_effector.record_row says what each holds).
FSR: List[str] = ["fsr_raw", "fsr_t_ms", "fsr_age_ms", "haptic_pct"]


def admittance_columns(shape: Optional[str]) -> List[str]:
    """The free-move node's columns after CORE, for its free_move.rail_axis (the shape)."""
    return ADMITTANCE + (TRACK if shape in TRACKED_SHAPES else [])

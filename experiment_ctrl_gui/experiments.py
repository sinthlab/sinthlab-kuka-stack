"""The experiments the dashboard can run, each declared in its file in sinthlab_bringup/helpers/tasks/, and how
their parameters are classified.

Three tiers, shown as three tabs in the dashboard:

  LIVE     changeable while the experiment runs; applied from the next trial. Decided by
           sinthlab_bringup/helpers/live_params.py -- the orchestrator enforces the same list, so the
           dashboard can never offer a live change that the robot side would ignore.
  PER-RUN  everything else in the experiment YAML -- poses and maze geometry included: edit before
           Start, then locked for the whole run (the orchestrator reads them once, at start-up).
           Sensitive ones carry a CAUTION note saying what else depends on them.
  FIXED    the configuration every experiment shares and that is not in the experiment YAML: launch
           arguments, iiwa7_hardware_controllers.yaml, the CLIK posture. The SmartPad app's selections
           are per-run parameters, `smartpad.*` in each YAML, which the dashboard sends to the app
           (smartpad_sender.py); the All settings tab lists them under FIXED too, as the app shows them.
"""
from __future__ import annotations

import sys
from dataclasses import dataclass, field
from fnmatch import fnmatch
from pathlib import Path
from typing import Dict, List, Optional, Tuple

REPO = Path(__file__).resolve().parent.parent
BRINGUP = REPO / "sinthlab_bringup"
CONFIG = BRINGUP / "config"
ANALYSIS = REPO / "analysis"

# The live list is shared with the orchestrators. It is plain Python (no ROS import), so load it
# from the source tree whether or not ROS is sourced.
sys.path.insert(0, str(BRINGUP))
from sinthlab_bringup.helpers import stiffness_profiles as sp  # noqa: E402
from sinthlab_bringup.helpers.stiffness_profiles import SMARTPAD_PROFILES, required_profile  # noqa: E402
from sinthlab_bringup.helpers import live_params  # noqa: E402
from sinthlab_bringup.helpers import outcome_tables, run_stats  # noqa: E402,F401  (run_stats: for server.py)
from sinthlab_bringup.helpers import standard_cues  # noqa: E402,F401  (for params.py: ex.standard_cues)
from sinthlab_bringup.helpers import tasks  # noqa: E402

# Where the recordings are: the recorder's save folder (outcome_tables.data_dir: $SINTHLAB_DATA_DIR, else the
# folder for the workspace this dashboard runs from, by the recorder's own rule). ANALYSIS
# above is this checkout's analysis CODE (validate_recording.py, nwb_export.py).
DATA = outcome_tables.data_dir()



@dataclass
class Experiment:
    key: str                       # also the `experiment` name the orchestrator reports
    label: str
    summary: str
    params_yaml: str               # file name under sinthlab_bringup/config; its stem is the launch's task:=
    node: str                      # orchestrator node name (namespace /<robot_name>)
    stiffness_profile: str         # the SmartPad stiffness profile this task needs; its YAML's smartpad.stiffness_profile must match (tested)
    ros_controller: str
    launch_args: Dict[str, str] = field(default_factory=dict)
    # Every task runs on one launch file, named by task:= (free_move.launch.py builds the CLIK posture from the
    # settings file's start pose, helpers/clik_posture.py).
    launch_file: str = "free_move.launch.py"
    group: str = ""                # the training stage it is listed under in the task menu (GROUPS), or PROFILE
    # What one trial is: "trial" (a trial with an outcome) or "session" (one free-movement session per trial,
    # ended by session_sec or Stop). Live changes wait for the next one; the run view and the demo follow it.
    unit: str = "trial"
    # Variants of one experiment, chosen per run by its `paradigm_param` parameter and shown as nested
    # tabs on its card: [(value, label), ...]. A live paradigm_param (the rails' centre_out.target) can
    # also be switched by those tabs during a run, from the next trial. Parameters that belong to one
    # paradigm only (live_params.PARADIGM_ONLY) are shown only under it.
    paradigms: List[Tuple[str, str]] = field(default_factory=list)
    paradigm_param: str = "paradigm"
    paradigm_tabs: bool = True         # False: paradigm_param is a Task setting, not tabs (TaskSpec.paradigm_tabs)
    # Parameters fixed by the task itself, not shown in the dashboard (the Color Rule: centre_out.target is
    # always "rule"). The YAML holds them; the node refuses another value.
    hidden: Tuple[str, ...] = ()
    # One CARD can hold several experiments, one per variant (Cued Reaches: a horizontal and a vertical rail,
    # each its own YAML and start pose, and more). The card shows a row of variant
    # tabs above its paradigm tabs. Empty: the experiment is a card of its own.
    card: str = ""
    variant: str = ""
    # TODAY'S settings: the few the task itself needs, shown on the dashboard's front page (Task tab). The
    # monkey's own settings (feel, reach, pacing, reward) come from its profile (profiles.py); everything
    # else is under All settings. Empty (Navin's experiments): the card opens on All settings.
    task_settings: Tuple[str, ...] = ()
    steps: Tuple[str, ...] = ()        # a trial's steps, for the step strip (TaskSpec.trial_steps)

    @property
    def task(self) -> str:
        """The launch's task:= (free_move.launch.py runs config/<task>.yaml)."""
        return Path(self.params_yaml).stem

    def smartpad(self, values: Optional[Dict[str, object]] = None) -> Dict[str, str]:
        """The SmartPad selections, in the order LbrImpedanceControlServer asks for them: the task's
        smartpad.* values (`values`, the YAML with today's edits), else the usual ones."""
        v = values or {}
        ip = str(v.get("smartpad.remote_ip", "172.31.1.148"))
        try:                # the park follows the sign of A4 in the task's park pose
            park = sp.PARK_OPTIONS[sp.PARKS.index(sp.park_of(v.get(sp.PARK_KEY)))]
        except ValueError:
            park = "this task's (move_to_park.target_joint_position)"
        return {
            "SmartPad application": "LbrImpedanceControlServer",
            "FRI send period [ms]": str(v.get("smartpad.send_period_ms", 10)),
            "Remote IP address": ip + (" (this ROS computer)" if ip == "172.31.1.148" else ""),
            "Cartesian stiffness (K diagonal)": str(v.get("smartpad.stiffness_profile", self.stiffness_profile)),
            "Damping ratio (D0)": sp.option(v.get("smartpad.damping", 0.7), sp.DAMPINGS, sp.DAMPING_OPTIONS),
            "Null-space (elbow) stiffness": sp.option(v.get("smartpad.nullspace_stiffness", 30.0),
                                                      sp.NULLSPACE_STIFFNESSES, sp.NULLSPACE_OPTIONS),
            "Park pose": park,
            "Then, automatically": ("arm goes to this park in position control (via mechanical zero unless "
                                    "already at a park); keep the space above the arm clear"),
        }


# Every task runs on the CLIK, tool along +X, from free_move.launch.py (what it passes on, for the Fixed tab).
_MAZE_LAUNCH = {"ctrl": "lbr_joint_position_command_controller",
                "extra_inactive_ctrl": "kuka_clik_controller"}


def _experiment(t: tasks.TaskSpec) -> Experiment:
    return Experiment(
        key=t.key, label=t.label, summary=t.summary, params_yaml=t.params_yaml, node="free_move_orchestrator",
        stiffness_profile=required_profile(t.key), ros_controller="kuka_clik_controller",
        launch_args=dict(_MAZE_LAUNCH), group=t.group, unit=t.unit, paradigms=list(t.paradigms),
        paradigm_param=t.paradigm_param, paradigm_tabs=t.paradigm_tabs, hidden=t.hidden, card=t.card, variant=t.variant,
        task_settings=t.task_settings, steps=t.trial_steps)


# The tasks, each declared in its file in sinthlab_bringup/helpers/tasks/ (in the dashboard's order there).
EXPERIMENTS: List[Experiment] = [_experiment(t) for t in tasks.TASKS]
BY_KEY = {e.key: e for e in EXPERIMENTS}
for _e in EXPERIMENTS:
    assert _e.stiffness_profile in SMARTPAD_PROFILES, f"{_e.key}: unknown SmartPad profile {_e.stiffness_profile!r}"
# Cards holding several experiments (Experiment.card): key -> (label, summary).
CARDS = {k: (c.label, c.summary) for k, c in tasks.CARDS.items()}
# The task menu's groups, in training order; PROFILE's tasks open from the monkey's profile (helpers/tasks/base.py).
PROFILE = tasks.PROFILE
GROUPS = list(tasks.GROUPS)

# Launch arguments every experiment shares (experiment_base.launch.py defaults).
COMMON_LAUNCH_ARGS = {"robot_type": "iiwa7", "robot_name": "lbr", "startup_delay": "0.0"}

# Per-run parameters that are editable but easy to get wrong: shown with this note, never locked.
CAUTION: Dict[str, str] = {
    "*update_rate": "Action loop rate. Keep it consistent with the controller and FRI timing.",
    "*.base_frame": "TF frame name. Must exist in the robot description.",
    "*.ee_frame": "TF frame name. Must exist in the robot description.",
    "state_topic": "Topic name. Must match what lbr_state_broadcaster publishes.",
    "base_link": "URDF link name. Must exist in the robot description.",
    "end_effector_link": "URDF link name. Must exist in the robot description.",
    "move_to_start.target_joint_position": (
        "Start pose, joint angles in degrees. For the CLIK experiments the CLIK redundancy posture "
        "follows it. Checked against the iiwa7 joint limits, and its elbow (A4) must bend the same way "
        "as the park pose's; reachability of anything relative to it (the maze) is not checked here."),
    "move_to_park.target_joint_position": (
        "Park pose: out of the monkey's reach, between trials. Its elbow (A4) must bend the same way as "
        "the start pose's -- otherwise every park <-> start move passes a straight, singular elbow."),
    "visual_cue.remote_board": "The board's own access point always serves at 192.168.4.1.",
    "free_move.rail_axis": "Workspace geometry. Use y for a horizontal rail, z for a vertical rail, none for the Free Move box, frontal for the no-rail plane, rays for N-Choice, maze for the generated maze, or chain for Chained Reaches.",
    "free_move.rail_m??_m": "Rail endpoint relative to the start. A selected monkey’s profile sets the left and right endpoints for a horizontal rail or the lower and upper endpoints for a vertical rail. Upward travel is limited.",
    "free_move.damping_ns_per_m": ("Below about 40 the arm rings (stop-go bursts) or trembles: the hand-arm loop has "
                                   "~170 ms of delay. 50 is smooth."),
    "floor.height_m": ("The lowest the end effector may go, height above the ground. The run refuses to start if the "
                       "start or park pose, or the move between them, goes below it."),
}

# Plain names for the settings on the tasks' front page (the Task view); All settings keeps the YAML names.
LABELS: Dict[str, str] = {
    "session_sec": "Session length [s]",
    "response_timeout_sec": "Time to respond [s]",
    "wrong_timeout_sec": "Time-out after a wrong choice [s]",
    "quiet_window_sec": "Quiet window [s]",
    "quiet_ramp.enabled": "Quiet window staircase",
    "quiet_ramp.step_sec": "Staircase: step up [s]",
    "quiet_ramp.after_trials": "Staircase: trials without an early touch per step",
    "quiet_ramp.back_sec": "Staircase: step down after an early touch [s]",
    "quiet_ramp.min_sec": "Staircase: shortest [s]",
    "quiet_ramp.max_sec": "Staircase: longest [s]",
    "move_to_park.early_touch_speed_scale": "Park speed, quick retreat (early touch, wrong choice, snatch)",
    "ring_cue.off_at": "Go cue light goes out at",
    "force_release.snatch_after_sec": "Snatch after the outcome cue [s]",
    "free_move.tare_tol_n": "Tare check: hand on the apple above [N]",
    "free_move.spring.enabled": "Elastic: harder farther from the start",
    "free_move.spring.stiffness_n_per_m": "Elastic stiffness [N/m]",
    "free_move.spring.return_speed_mps": "Elastic return speed [m/s]",
    "quiet_gate.flashes": "Early-touch flashes",
    # The card's tabs (paradigms): named in lists such as today's edits.
    "paradigm": "Paradigm (tab)",
    "free_move.rail_axis": "Rail / No rail (tab)",
    "reward_pulse.pulse_ms": "Valve open [ms]",
    "reward_pulse.count": "Pulses per reward",
    "reward_pulse.gap_ms": "Gap between pulses [ms]",
    **tasks.LABELS,               # each task's own (helpers/tasks/)
}

# The start pose: for the CLIK experiments the CLIK redundancy posture follows it (see params.py).
START_POSE = "move_to_start.target_joint_position"


def tier(exp: Experiment, name: str) -> str:
    return "live" if live_params.is_live(exp.key, name) else "run"


def caution(name: str) -> Optional[str]:
    for pattern, note in CAUTION.items():
        if fnmatch(name, pattern):
            return note
    return None


def choices(exp: Experiment, name: str, flat: Dict[str, object]) -> Optional[List[str]]:
    return live_params.choices_for(name)

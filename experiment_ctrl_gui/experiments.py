"""The experiments the dashboard can run -- four experiments and three pre-training tasks, shown
under two tabs -- and how their parameters are classified.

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
from sinthlab_bringup.helpers import outcome_tables  # noqa: E402
from sinthlab_bringup.helpers import standard_cues  # noqa: E402

# Where the recordings are: the recorder's save folder (outcome_tables.data_dir: $SINTHLAB_DATA_DIR, else
# ~/lbr-stack/src/sinthlab-kuka-stack/analysis), whichever checkout this dashboard runs from. ANALYSIS
# above is this checkout's analysis CODE (validate_recording.py, nwb_export.py).
DATA = outcome_tables.data_dir()



@dataclass
class Experiment:
    key: str                       # also the `experiment` name the orchestrator reports
    label: str
    summary: str
    launch_file: str
    params_yaml: str               # file name under sinthlab_bringup/config
    node: str                      # orchestrator node name (namespace /<robot_name>)
    stiffness_profile: str         # the SmartPad stiffness profile this task needs; its YAML's smartpad.stiffness_profile must match (tested)
    ros_controller: str
    launch_args: Dict[str, str] = field(default_factory=dict)
    clik_nullspace: Optional[str] = None
    group: str = "experiments"     # dashboard tab: "experiments" (organised in trials) or "pretraining"
    # Variants of one experiment, chosen per run by its `paradigm_param` parameter and shown as nested
    # tabs on its card: [(value, label), ...]. A live paradigm_param (the rails' centre_out.target) can
    # also be switched by those tabs during a run, from the next trial. Parameters that belong to one
    # paradigm only (live_params.PARADIGM_ONLY) are shown only under it.
    paradigms: List[Tuple[str, str]] = field(default_factory=list)
    paradigm_param: str = "paradigm"
    # Parameters fixed by the task itself, not shown in the dashboard (the Color Rule: centre_out.target is
    # always "rule"). The YAML holds them; the node refuses another value.
    hidden: Tuple[str, ...] = ()
    # One CARD can hold several experiments, one per variant (Restricted Move and Cued Reaches: a horizontal
    # and a vertical rail, each its own YAML, launch file and start pose). The card shows a row of variant
    # tabs above its paradigm tabs. Empty: the experiment is a card of its own.
    card: str = ""
    variant: str = ""
    # TODAY'S settings: the few the task itself needs, shown on the dashboard's front page (Task tab). The
    # monkey's own settings (feel, reach, pacing, reward) come from its profile (profiles.py); everything
    # else is under All settings. Empty (Navin's experiments): the card opens on All settings.
    task_settings: Tuple[str, ...] = ()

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


EXPERIMENTS: List[Experiment] = [
    Experiment(
        key="apple_pluck", label="Apple Pluck",
        summary="Pull the apple past the displacement threshold. The default threshold is 10 cm.",
        paradigms=[("pluck", "Pluck normal"), ("perturb", "Pluck perturb"),
                   ("perturb_bump", "Pluck perturb bump"), ("random_start", "Pluck random start")],
        launch_file="iiwa7_apple_pluck_impedance_control.launch.py",
        params_yaml="apple_pluck_impedance.yaml", node="apple_pluck_orchestrator",
        stiffness_profile="Uniform 400",
        ros_controller="lbr_joint_position_command_controller",
        launch_args={"ctrl": "lbr_joint_position_command_controller"},
        task_settings=("apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m",
                       "resistance.stiffness_n_per_m", "response_timeout_sec", "quiet_window_sec",
                       "force_release.snatch_after_sec",
                       "perturb_start.polar_r_m", "perturb_start.polar_theta_deg", "perturb_start.polar_plane",
                       "perturb_start.start_delay_sec", "grasp.threshold_n", "grasp.delay_sec"),
    ),
    Experiment(
        key="restricted_plane", label="Restricted Plane",
        summary="Move within a virtual fixture. The default is a sinusoidal rail.",
        launch_file="iiwa7_move_restricted_plane.launch.py",
        params_yaml="virtual_fixtures_params.yaml", node="restricted_plane_orchestrator",
        stiffness_profile="Uniform 1000",
        ros_controller="kuka_clik_controller",
        task_settings=("apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m",
                       "response_timeout_sec", "quiet_window_sec", "virtual_fixture_profile"),
        launch_args={"ctrl": "lbr_joint_position_command_controller",
                     "extra_inactive_ctrl": "kuka_clik_controller"},
        clik_nullspace="clik_nullspace_default.yaml",
    ),
    Experiment(
        key="maze", label="Maze · Fixed rails", card="maze", variant="Fixed rails",
        summary="Follow rails in the vertical plane. Collect rewards at forks.",
        launch_file="iiwa7_maze.launch.py",
        params_yaml="maze_params.yaml", node="maze_orchestrator",
        stiffness_profile="Z lock 2500, X/Y 1000, rot 120",
        ros_controller="kuka_clik_controller",
        task_settings=("response_timeout_sec", "quiet_window_sec", "virtual_fixtures.rail_lead_sec", "virtual_fixture_profile"),
        launch_args={"ctrl": "lbr_joint_position_command_controller",
                     "extra_inactive_ctrl": "kuka_clik_controller",
                     "clik_nullspace_cfg": "config/clik_nullspace_maze.yaml"},
        clik_nullspace="clik_nullspace_maze.yaml",
    ),
]

# Pre-training: shorter tasks that get a subject used to the arm before the real experiments. They run
# on the CLIK like the maze, tool along +X. Free Move and Restricted Move Horizontal start at the maze
# start itself; Reach Map and Restricted Move Vertical start 5 cm below it, where the vertical tasks do.
_MAZE_LAUNCH = {"ctrl": "lbr_joint_position_command_controller",
                "extra_inactive_ctrl": "kuka_clik_controller",
                "clik_nullspace_cfg": "config/clik_nullspace_pretrain.yaml"}
# Move Vertical / Horizontal: the centre-out goal (centre_out.target). It is live, so these tabs also
# switch it during a run, from the next trial: restricted cued (the cue's direction only) -> cued, can correct
# (both directions open; the wrong end does nothing, he goes on to the cued end) -> cued, one choice (the wrong
# end ends the trial and parks at once) -> either end.
_CENTRE_OUT = [("either", "Either end"), ("restricted", "Restricted cued"), ("retry", "Cued, can correct"),
               ("cued", "Cued, one choice")]
# Cards holding several experiments (Experiment.card): key -> (label, summary).
CARDS = {
    "restricted_move": ("Restricted Move", "Move freely along one rail. Completing the timed session earns a reward."),
    "cued_reach": ("Cued Reaches", "One reach per trial: along a rail, or free in 3-D with jumps and bumps."),
    "maze": ("Maze", "Push the apple along felt rails to the goal. Generated: a new maze each day, one reward."),
}
_CUED_TASK = ("centre_out.max_repeats", "centre_out.end_tol_m", "centre_out.wrong_timeout_sec",
              "ring_cue.off_at", "force_release.snatch_after_sec")
_CENTRE_OUT_VERTICAL = _CENTRE_OUT_HORIZONTAL = _CENTRE_OUT      # the same modes on either rail
EXPERIMENTS += [
    Experiment(
        key="free_move", label="Free Move", group="pretraining",
        summary="Move freely within the workspace. Reward the session or individual movements.",
        launch_file="iiwa7_pretrain_free_move.launch.py",
        params_yaml="pretrain_free_move.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("free_move"),
        ros_controller="kuka_clik_controller",
        # The reward: the session's end, or each long movement (long_move.reward, live: switchable mid-run).
        paradigms=[("session", "Session"), ("each_move", "Long moves")], paradigm_param="long_move.reward",
        task_settings=("session_sec", "long_move.min_m", "long_move.min_straightness", "long_move.min_gap_sec"),
        launch_args=dict(_MAZE_LAUNCH), clik_nullspace="clik_nullspace_pretrain.yaml",
    ),
    # Reach Map: Free Move in the frontal plane, mapping how far this monkey reaches in each direction; the
    # Reach Map view turns the run into his profile's reach. Run once or twice per animal.
    Experiment(
        key="reach_map", label="Reach Map", group="pretraining",
        summary="Measure reach in each direction and save the results to the monkey’s profile.",
        launch_file="iiwa7_reach_map.launch.py",
        params_yaml="reach_map.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("reach_map"),
        ros_controller="kuka_clik_controller",
        paradigms=[("each_move", "Long moves"), ("new_best", "New best")], paradigm_param="long_move.reward",
        task_settings=("long_move.min_m", "long_move.min_gap_sec", "reach_map.margin_m", "reach_map.min_m",
                       "reach_map.percentile"),
        # It starts where the vertical tasks do (the middle of the arm's vertical span), so it has their posture.
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
    # Restricted Move: Free Move held to one rail, a session per trial, rewarded at its end. No target.
    Experiment(
        key="restricted_move_horizontal", label="Restricted Move · Horizontal", group="pretraining",
        summary=CARDS["restricted_move"][1], card="restricted_move", variant="Horizontal",
        launch_file="iiwa7_pretrain_restricted_move_horizontal.launch.py",
        params_yaml="pretrain_restricted_move_horizontal.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("restricted_move_horizontal"),
        ros_controller="kuka_clik_controller",
        task_settings=("session_sec",),
        launch_args=dict(_MAZE_LAUNCH), clik_nullspace="clik_nullspace_pretrain.yaml",
    ),
    Experiment(
        key="restricted_move_vertical", label="Restricted Move · Vertical", group="pretraining",
        summary=CARDS["restricted_move"][1], card="restricted_move", variant="Vertical",
        launch_file="iiwa7_pretrain_restricted_move_vertical.launch.py",
        params_yaml="pretrain_restricted_move_vertical.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("restricted_move_vertical"),
        ros_controller="kuka_clik_controller",
        task_settings=("session_sec",),
        # It starts 5 cm lower, in the middle of its rail, so it has its own CLIK posture.
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
    # Cued Reaches: under Experiments, like every task organised in trials. One reach per trial from the centre of a rail to an end -- either end, restricted cued (the
    # cue's direction only), or cued end (both directions open, only the cued end pays). The experiment keys stay move_horizontal / move_vertical (the centre-out tasks on main), so
    # their recordings stay comparable with earlier ones.
    Experiment(
        key="move_horizontal", label="Cued Reaches · Horizontal", group="experiments",
        summary=CARDS["cued_reach"][1], card="cued_reach", variant="Horizontal",
        launch_file="iiwa7_pretrain_move_horizontal.launch.py",
        params_yaml="pretrain_move_horizontal.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("move_horizontal"),
        ros_controller="kuka_clik_controller",
        paradigms=list(_CENTRE_OUT_HORIZONTAL), paradigm_param="centre_out.target",
        task_settings=_CUED_TASK,
        launch_args=dict(_MAZE_LAUNCH), clik_nullspace="clik_nullspace_pretrain.yaml",
    ),
    Experiment(
        key="move_vertical", label="Cued Reaches · Vertical", group="experiments",
        summary=CARDS["cued_reach"][1], card="cued_reach", variant="Vertical",
        launch_file="iiwa7_pretrain_move_vertical.launch.py",
        params_yaml="pretrain_move_vertical.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("move_vertical"),
        ros_controller="kuka_clik_controller",
        paradigms=list(_CENTRE_OUT_VERTICAL), paradigm_param="centre_out.target",
        task_settings=_CUED_TASK,
        # It starts 5 cm lower, in the middle of its rail, so it has its own CLIK posture.
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
    # Cued Reaches, Rails (switchable): one rail, horizontal or vertical (rails.axis, live), switched between
    # trials with no restart. Both run from Move Vertical's start (and its CLIK posture), checked at start-up
    # (helpers/switch_rails.py). Horizontal and Vertical stay as they are.
    Experiment(
        key="move_rails", label="Cued Reaches · Rails (switchable)", group="experiments",
        summary=CARDS["cued_reach"][1], card="cued_reach", variant="Rails (switchable)",
        launch_file="iiwa7_pretrain_move_rails.launch.py",
        params_yaml="pretrain_move_rails.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("move_rails"),
        ros_controller="kuka_clik_controller",
        paradigms=list(_CENTRE_OUT), paradigm_param="centre_out.target",
        task_settings=("rails.axis",) + _CUED_TASK,
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
    # Cued Reaches, free (3-D): the same cue modes, no rail -- free in 3-D inside a box, only the reach's part in
    # the plane facing him scored -- with jump and bump perturbations (perturb.kind).
    # It starts where N-Choice and Move Vertical do.
    Experiment(
        key="move_free", label="Cued Reaches · Free", group="experiments",
        summary=CARDS["cued_reach"][1], card="cued_reach", variant="Free (3-D)",
        launch_file="iiwa7_pretrain_move_free.launch.py",
        params_yaml="pretrain_move_free.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("move_free"),
        ros_controller="kuka_clik_controller",
        paradigms=[("either", "Any direction"), ("cued", "Cued")], paradigm_param="free_reach.cue",
        task_settings=("free_reach.distance_m", "free_reach.cone_deg", "free_reach.directions",
                       "free_reach.cue_delay_min_sec", "free_reach.cue_delay_max_sec", "perturb.kind",
                       "perturb.probability", "perturb.jump_m", "perturb.jump_angles_deg",
                       "perturb.jump_delay_min_sec", "perturb.jump_delay_max_sec", "perturb.bump_force_n",
                       "perturb.bump_sec", "perturb.bump_angles_deg", "perturb.bump_at_m", "perturb.bump_depth_force_n",
                       "perturb.bump_depth_rules", "ring_cue.off_at", "force_release.snatch_after_sec"),
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
]
# Chained Reaches: two cued reaches per trial, linked at a right angle, the second cue lit at the corner (helpers/
# chain_reach.py). The step between Cued Reaches and the Maze: the tabs go from a felt L, through a felt T (the maze's
# T junction, cued), to free in the plane. It starts where Cued Reaches Free does.
EXPERIMENTS += [
    Experiment(
        key="chained_reach", label="Chained Reaches", group="experiments",
        summary="Two cued reaches per trial at a right angle: the second cue lights at the corner.",
        launch_file="iiwa7_chained_reach.launch.py",
        params_yaml="chained_reach.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("chained_reach"),
        ros_controller="kuka_clik_controller",
        paradigms=[("felt_l", "Felt L"), ("felt_t_retry", "Felt T, can correct"), ("felt_t", "Felt T, one choice"),
                   ("free", "Free")], paradigm_param="chain.mode",
        task_settings=("chain.first", "chain.leg_m", "chain.corner_radius_m", "chain.end_tol_m", "chain.cone_deg",
                       "ring_cue.off_at", "force_release.snatch_after_sec"),
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
]
# The Color Rule with unsignaled reversals: a task of its own, on the free-move node. Rail
# or No rail is the run's option (free_move.rail_axis, per-run), with the same criterion.
EXPERIMENTS += [
    Experiment(
        key="colour_rule", label="Color Rule", group="experiments",
        summary="Ring color cues left or right. The rule reverses without warning at criterion.",
        launch_file="iiwa7_colour_rule.launch.py",
        params_yaml="colour_rule.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("colour_rule"),
        ros_controller="kuka_clik_controller",
        paradigms=[("y", "Rail"), ("frontal", "No rail")], paradigm_param="free_move.rail_axis",
        task_settings=("rule.red_end", "rule.window", "rule.criterion_pct", "rule.min_trials", "rule.max_repeats",
                       "centre_out.end_tol_m", "centre_out.free_reach_m"),
        hidden=("centre_out.enabled", "centre_out.target",
                "centre_out.max_repeats", "centre_out.quarter_left", "centre_out.quarter_right"),
        launch_args=dict(_MAZE_LAUNCH), clik_nullspace="clik_nullspace_pretrain.yaml",
    ),
]
# N-choice with depleting rewards on an asterisk of rails: a task of its own, on the free-move node. It
# starts where Move Vertical does (the middle of the arm's vertical span), so rails can go up and down.
EXPERIMENTS += [
    Experiment(
        key="n_choice", label="N-Choice", group="experiments",
        summary="Reward probability drops for the chosen rail and recovers for the others.",
        launch_file="iiwa7_n_choice.launch.py",
        params_yaml="n_choice.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("n_choice"),
        ros_controller="kuka_clik_controller",
        # How many choices (free_move.ray_layout, per run), evenly spaced: work up from 2 over sessions.
        paradigms=[("2", "2 choices"), ("3", "3"), ("4", "4"), ("5", "5"), ("6", "6"), ("7", "7"), ("8", "8")],
        paradigm_param="free_move.ray_layout",
        task_settings=("n_choice.p_max", "n_choice.p_min", "n_choice.deplete", "n_choice.recover", "n_choice.start",
                       "n_choice.end_tol_m", "free_move.ray_length_m"),
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
]
# Foraging: search a felt arena for hidden reward zones, one environment per session (a new one each day). The
# tabs pick the space (the plane facing him, or 3-D); the arena and today's zones are per-run.
EXPERIMENTS += [
    Experiment(
        key="forage", label="Foraging", group="experiments",
        summary="Search the arena for hidden rewards. One environment per session, new each day.",
        launch_file="iiwa7_forage.launch.py",
        params_yaml="forage.yaml", node="free_move_orchestrator",
        stiffness_profile=required_profile("forage"),
        ros_controller="kuka_clik_controller",
        paradigms=[("frontal", "Plane"), ("none", "3-D")], paradigm_param="free_move.rail_axis",
        task_settings=("forage.n_zones", "forage.zone_radius_m", "free_move.box.shape", "forage.dwell_sec",
                       "warm.mode", "warm.start_factor", "warm.shrink_trials", "warm.fade_trials",
                       "probe.probability", "forage.time_limit_sec", "forage.seed"),
        launch_args={**_MAZE_LAUNCH, "clik_nullspace_cfg": "config/clik_nullspace_pretrain_vertical.yaml"},
        clik_nullspace="clik_nullspace_pretrain_vertical.yaml",
    ),
]
# The generated maze (helpers/maze_gen.py): on the free-move node, felt only, one reward at the goal. On the Maze
# card with Navin's fixed-rail maze, and first there, so the card opens on it. It starts at the maze start.
EXPERIMENTS.insert(next(i for i, e in enumerate(EXPERIMENTS) if e.key == "maze"), Experiment(
    key="maze_gen", label="Maze · Generated", group="experiments",
    summary=CARDS["maze"][1], card="maze", variant="Generated",
    launch_file="iiwa7_maze_gen.launch.py",
    params_yaml="maze_gen.yaml", node="free_move_orchestrator",
    stiffness_profile=required_profile("maze_gen"),
    ros_controller="kuka_clik_controller",
    task_settings=("maze.turns", "maze.forks", "maze.corner_radius_m", "maze.junction_room", "maze.seed", "maze.cell_m",
                   "maze.branch_cells", "maze.end_tol_m"),
    launch_args=dict(_MAZE_LAUNCH), clik_nullspace="clik_nullspace_pretrain.yaml",
))
BY_KEY = {e.key: e for e in EXPERIMENTS}
for _e in EXPERIMENTS:
    assert _e.stiffness_profile in SMARTPAD_PROFILES, f"{_e.key}: unknown SmartPad profile {_e.stiffness_profile!r}"
GROUPS = [("experiments", "Experiments"), ("pretraining", "Pre-training")]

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
    "virtual_fixtures.maze.*": "Maze rail. Run check_maze.py on the edited YAML (runs/…) to confirm reachability.",
    "checkpoint_monitor.checkpoint_*": "Checkpoints must sit on the rails. Arrays stay the same length.",
    "checkpoint_monitor.goal_[xyz]": "The goal must sit on a rail.",
    "checkpoint_monitor.relative_to_start": "Must match the rails' corridor_frame (relative = true).",
    "virtual_fixtures.*.type": "Geometry class of this profile. Normally chosen with virtual_fixture_profile instead.",
    "visual_cue.remote_board": "The board's own access point always serves at 192.168.4.1.",
    "free_move.rail_axis": "Workspace geometry. Use y for a horizontal rail, z for a vertical rail, none for the Free Move box, frontal for the no-rail plane, rays for N-Choice, maze for the generated maze, or chain for Chained Reaches.",
    "free_move.rail_m??_m": "Rail endpoint relative to the start. A selected monkey’s profile sets the left and right endpoints for a horizontal rail or the lower and upper endpoints for a vertical rail. Upward travel is limited.",
    "resistance.base_stiffness_n_per_m": ("Used only until the SmartPad app reports its profile; from then on the base "
                                          "is the reported stiffness (Uniform 100 = 100, Uniform 400 = 400), and the "
                                          "felt-stiffness slider runs up to it once the run has started."),
    "free_move.damping_ns_per_m": ("Below about 40 the arm rings (stop-go bursts) or trembles: the hand-arm loop has "
                                   "~170 ms of delay. 50 is smooth."),
    "floor.height_m": ("The lowest the end effector may go, height above the ground. The run refuses to start if the "
                       "start or park pose, or the move between them, goes below it."),
    "random_start.positions.*": ("[a, b] metres from the start pose in random_start.plane (frontal: a = +Y, b = up). "
                                 "The run solves them to joints at Start and stops with the reason if one is out of "
                                 "reach or near a limit; check first with solve_start_grid.py."),
    "perturb_start.polar_r_m": ("The cap depends on the plane: frontal 0.125, horizontal 0.175, sagittal 0.10 m "
                                "(every direction >= 10 deg from a joint limit, from the default start pose). "
                                "The flange tilts more as r grows -- up to ~22 deg at the frontal cap."),
}

# Plain names for the settings on the tasks' front page (the Task view); All settings keeps the YAML names.
LABELS: Dict[str, str] = {
    "session_sec": "Session length [s]",
    "long_move.min_m": "Shortest rewarded move [m]",
    "long_move.min_straightness": "Min straightness (0 = off)",
    "long_move.min_gap_sec": "Min time between rewards [s]",
    "centre_out.max_repeats": "Max repeats at the same end",
    "centre_out.end_tol_m": "End tolerance [m]",
    "centre_out.wrong_timeout_sec": "Time-out after a wrong choice [s]",
    "rails.axis": "Rail",
    "rails.left_m": "Horizontal rail, left end [m]",
    "rails.right_m": "Horizontal rail, right end [m]",
    "rails.down_m": "Vertical rail, lower end [m]",
    "rails.up_m": "Vertical rail, upper end [m]",
    "centre_out.free_reach_m": "No-rail choice distance [m]",
    "rule.red_end": "Red target in the first block",
    "rule.window": "Criterion window [choices]",
    "rule.criterion_pct": "Criterion [% correct]",
    "rule.min_trials": "Min choices per block",
    "rule.max_repeats": "Max repeats of one color",
    "n_choice.p_max": "Highest reward probability",
    "n_choice.p_min": "Lowest reward probability",
    "n_choice.deplete": "Depletion per choice",
    "n_choice.recover": "Recovery per choice",
    "n_choice.start": "Initial reward probabilities",
    "n_choice.end_tol_m": "End tolerance [m]",
    "free_move.ray_length_m": "Rail length [m]",
    "forage.n_zones": "Zones",
    "forage.zone_radius_m": "Zone radius [m]",
    "free_move.box.shape": "Arena shape",
    "forage.dwell_sec": "Dwell to pay [s]",
    "forage.time_limit_sec": "Search time limit [s]",
    "forage.seed": "Environment (0 = today's)",
    "maze.turns": "Turns on the route",
    "maze.forks": "Forks (T junctions)",
    "maze.junction_room": "Room at the head of each T",
    "maze.corner_radius_m": "Corner radius [m] (0 = sharp)",
    "maze.seed": "Maze (0 = today's)",
    "maze.cell_m": "Grid cell [m]",
    "maze.branch_cells": "Longest dead end [cells]",
    "maze.end_tol_m": "Goal tolerance [m]",
    "maze.left_m": "Area, left [m]",
    "maze.right_m": "Area, right [m]",
    "maze.depth_m": "Area, depth [m]",
    "warm.mode": "Warm-zone cue",
    "warm.start_factor": "Warm radius at first [x zone]",
    "warm.shrink_trials": "Trials to shrink",
    "warm.fade_trials": "Trials to fade",
    "probe.probability": "Probe trials [fraction]",
    "chain.mode": "Track (tab)",
    "chain.first": "First-leg directions",
    "chain.leg_m": "Leg length [m]",
    "chain.corner_radius_m": "Corner radius [m]",
    "chain.end_tol_m": "Goal tolerance [m]",
    "chain.cone_deg": "Target cone [deg]",
    "free_reach.distance_m": "Reach length [m]",
    "free_reach.cone_deg": "Target cone [deg]",
    "free_reach.directions": "Cued directions",
    "free_reach.cue_delay_min_sec": "Cue before go, min [s]",
    "free_reach.cue_delay_max_sec": "Cue before go, max [s]",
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
    "reach_map.margin_m": "Minimum improvement for a new best [m]",
    "reach_map.min_m": "Minimum reach to include [m]",
    "reach_map.percentile": "Comfortable reach percentile",
    "apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m": "Pull threshold [m]",
    "resistance.stiffness_n_per_m": "Felt stiffness [N/m]",
    "response_timeout_sec": "Time to respond [s]",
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
    "quiet_gate.flashes": "Early-touch flashes",
    "perturb_start.polar_r_m": "Perturbation distance [m]",
    "perturb_start.polar_theta_deg": "Perturbation direction [deg]",
    "perturb_start.polar_plane": "Perturbation plane",
    "perturb_start.start_delay_sec": "Delay before the perturbation [s]",
    "grasp.threshold_n": "Grasp force [N]",
    "grasp.delay_sec": "Delay after the grasp [s]",
    "virtual_fixture_profile": "Fixture",
    "virtual_fixtures.rail_lead_sec": "Rail assist (+) / drag (−) [s]",
    # The card's tabs (paradigms): named in lists such as today's edits.
    "paradigm": "Paradigm (tab)",
    "centre_out.target": "Goal end (tab)",
    "long_move.reward": "Reward mode (tab)",
    "free_move.rail_axis": "Rail / No rail (tab)",
    "free_move.ray_layout": "Number of choices (tab)",
    "free_reach.cue": "Cue (tab)",
    "reward_pulse.pulse_ms": "Valve open [ms]",
    "reward_pulse.count": "Pulses per reward",
    "reward_pulse.gap_ms": "Gap between pulses [ms]",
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
    if name == "virtual_fixture_profile":
        # Every block under virtual_fixtures that declares a `type` is a selectable profile.
        return sorted({k.split(".")[1] for k in flat
                       if k.startswith("virtual_fixtures.") and k.endswith(".type")})
    return live_params.choices_for(name)

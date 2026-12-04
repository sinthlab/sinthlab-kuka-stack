"""Shared base launch for all sinthlab experiments.

Brings up the KUKA hardware (FRI position mode + controllers via iiwa7_hardware.launch.py) and
starts the experiment's orchestrator node. The three experiment launches are thin wrappers that
include this and pass:

  * params_file  - the experiment parameter YAML (loaded onto the orchestrator)
  * orchestrator - the orchestrator executable (e.g. apple_pluck_orchestrator.py)
  * ctrl         - the controller spawned via FRI (joint-position for apple/perturb, clik for restricted)
  * startup_delay- optional seconds to hold the orchestrator back so the controller is active first

Not meant to be run directly (params_file and orchestrator are required).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.launch_description_sources import PythonLaunchDescriptionSource
from lbr_bringup.description import LBRDescriptionMixin


def generate_launch_description():
    # --- experiment-specific (required; supplied by each experiment launch) ---
    params_file = DeclareLaunchArgument(
        "params_file",
        description="Experiment parameter YAML loaded onto the orchestrator.",
    )
    orchestrator = DeclareLaunchArgument(
        "orchestrator",
        description="Orchestrator executable to run (e.g. apple_pluck_orchestrator.py).",
    )

    # --- common hardware/robot args (defaults; override on the CLI if needed) ---
    robot_type = DeclareLaunchArgument("robot_type", default_value="iiwa7")
    robot_name = LBRDescriptionMixin.arg_robot_name()
    ctrl = DeclareLaunchArgument(
        "ctrl",
        default_value="lbr_joint_position_command_controller",
        description="Controller spawned ACTIVE for hardware commands.",
    )
    # Optional second controller spawned INACTIVE (the restricted-plane/maze experiments set this to
    # the CLIK; their orchestrator switches to it for the fixture phase and back for the moves).
    extra_inactive_ctrl = DeclareLaunchArgument(
        "extra_inactive_ctrl",
        default_value="",
        description="Optional second controller spawned inactive (e.g. kuka_clik_controller).",
    )
    # The CLIK matches only the EE pose and resolves the arm's redundant 7th DOF toward this posture, so
    # it must equal THIS experiment's move_to_start. The maze starts with the tool along +X; every other
    # experiment starts tool-down, hence the default.
    clik_nullspace_cfg = DeclareLaunchArgument(
        "clik_nullspace_cfg",
        default_value="config/clik_nullspace_default.yaml",
        description="Per-experiment CLIK redundancy posture (overrides the shared controllers YAML).",
    )
    # Seconds to wait before starting the orchestrator, so the hardware + controller are fully
    # ACTIVE before the first move streams setpoints (the CLIK resets its target to the current
    # pose on activation). Joint-position experiments can leave it 0.
    # Optional experiment variant (apple pluck: pluck | perturb). Empty = whatever the params YAML says.
    paradigm = DeclareLaunchArgument(
        "paradigm",
        default_value="",
        description="Experiment paradigm, overriding the YAML's `paradigm` (apple pluck: pluck | perturb).",
    )
    # Who is being run: recorded in every trial's sidecar and in trials.csv / sessions.csv. The
    # dashboard asks for it at Start. Empty = not recorded.
    subject = DeclareLaunchArgument(
        "subject",
        default_value="",
        description="Subject ID, recorded with every trial (the dashboard asks for it at Start).",
    )
    # The dashboard's id for this Start: the recorder writes it into the run folder (run_launch.json), so
    # the dashboard finds this run's folder and no other. Empty from a terminal.
    start_id = DeclareLaunchArgument(
        "start_id",
        default_value="",
        description="The dashboard's Start id, written into the run folder. Empty from a terminal.",
    )
    # The dashboard's Calibrate: the free-move orchestrator only measures the tare at the start pose, saves it
    # (helpers/tare_store.py), parks and ends. Other orchestrators ignore it.
    tare_calibration_only = DeclareLaunchArgument(
        "tare_calibration_only",
        default_value="false",
        description="true = calibrate the tare with the chair empty, save it and end (no trials).",
    )
    startup_delay = DeclareLaunchArgument(
        "startup_delay",
        default_value="0.0",
        description="Seconds to delay the orchestrator so controllers are active first.",
    )

    robot_description = LBRDescriptionMixin.param_robot_description(
        model=LaunchConfiguration("robot_type"),
        robot_name=LaunchConfiguration("robot_name"),
        mode="hardware",
    )

    # Bring up the KUKA hardware (FRI position mode + controllers) — shared by all experiments.
    hardware_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [FindPackageShare("sinthlab_bringup"), "launch", "iiwa7_hardware.launch.py"]
            )
        ),
        launch_arguments={
            "model": LaunchConfiguration("robot_type"),
            "robot_name": LaunchConfiguration("robot_name"),
            "ctrl": LaunchConfiguration("ctrl"),
            "extra_inactive_ctrl": LaunchConfiguration("extra_inactive_ctrl"),
            "clik_nullspace_cfg": LaunchConfiguration("clik_nullspace_cfg"),
        }.items(),
    )

    # The experiment's orchestrator (a state machine composed of actions). Its node name comes from
    # the orchestrator code; params are matched via the YAML's /** wildcard regardless of name.
    orchestrator_node = Node(
        package="sinthlab_bringup",
        executable=LaunchConfiguration("orchestrator"),
        namespace=LaunchConfiguration("robot_name"),
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            robot_description,
            # Typed as strings: untyped, ROS reads them as YAML, so subject 001 became 1, 0 and False
            # became no subject, and null failed the launch.
            {"paradigm_override": LaunchConfiguration("paradigm"),
             "subject": ParameterValue(LaunchConfiguration("subject"), value_type=str),
             "start_id": ParameterValue(LaunchConfiguration("start_id"), value_type=str),
             "tare_calibration_only": ParameterValue(LaunchConfiguration("tare_calibration_only"), value_type=str)},
        ],
    )
    # Hold the orchestrator back by `startup_delay` s so the controller is active before it streams.
    delayed_orchestrator = TimerAction(
        period=LaunchConfiguration("startup_delay"),
        actions=[orchestrator_node],
    )

    return LaunchDescription(
        [
params_file,
            orchestrator,
            robot_type,
            robot_name,
            ctrl,
            extra_inactive_ctrl,
            clik_nullspace_cfg,
            paradigm,
            subject,
            start_id,
            tare_calibration_only,
            startup_delay,
            hardware_launch,
            delayed_orchestrator,
        ]
    )

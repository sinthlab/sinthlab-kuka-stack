"""Every task: the free-move orchestrator on the CLIK, over experiment_base.launch.py.

    ros2 launch sinthlab_bringup free_move.launch.py task:=colour_rule
    ros2 launch sinthlab_bringup free_move.launch.py task:=colour_rule params_file:=/path/edited.yaml

`task:=` names a settings file in config/ (colour_rule runs config/colour_rule.yaml); `params_file:=` runs another
file instead (the dashboard's edited copy). The CLIK's redundancy posture is built from that file's start pose
(move_to_start.target_joint_position), so the two always match (helpers/clik_posture.py); `clik_nullspace_cfg:=`
still overrides it.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from sinthlab_bringup.helpers import clik_posture


def _experiment(context):
    share = get_package_share_directory("sinthlab_bringup")
    params = clik_posture.params_path(os.path.join(share, "config"), LaunchConfiguration("task").perform(context),
                                      LaunchConfiguration("params_file").perform(context))
    posture = LaunchConfiguration("clik_nullspace_cfg").perform(context) or str(clik_posture.write_posture(params))
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "experiment_base.launch.py")),
        launch_arguments={
            "subject": LaunchConfiguration("subject"),
            "params_file": str(params),
            "orchestrator": "free_move_orchestrator.py",
            # Joint controller active for the exact-posture start and park moves; the CLIK loaded inactive and
            # switched in by the orchestrator for the trial.
            "ctrl": "lbr_joint_position_command_controller",
            "extra_inactive_ctrl": "kuka_clik_controller",
            "clik_nullspace_cfg": posture,
        }.items(),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("task", default_value="",
                              description="The task: a settings file in config/, without .yaml (e.g. colour_rule)."),
        DeclareLaunchArgument("params_file", default_value="",
                              description="Run this settings file instead of config/<task>.yaml (the dashboard's "
                                          "edited copy)."),
        DeclareLaunchArgument("clik_nullspace_cfg", default_value="",
                              description="CLIK redundancy posture file. Empty = built from the settings file's "
                                          "start pose (it must equal it)."),
        DeclareLaunchArgument("subject", default_value="",
                              description="Subject ID, recorded with every trial (the dashboard asks for it at Start)."),
        OpaqueFunction(function=_experiment),
    ])

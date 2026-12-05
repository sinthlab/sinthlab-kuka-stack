"""free_move.launch.py without ROS (helpers/clik_posture.py): the settings file a task:= names, and the CLIK
posture, built from that file's start pose so the two always match.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

from sinthlab_bringup.helpers import clik_posture as cp  # noqa: E402

CONFIG = ROOT / "sinthlab_bringup" / "config"


def doc(pose):
    return {"/**": {"ros__parameters": {"move_to_start": {"target_joint_position": pose}}}}


def test_the_posture_is_the_start_pose(tmp_path):
    f = tmp_path / "t.yaml"
    f.write_text(yaml.safe_dump(doc([1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 2])))
    out = cp.write_posture(f, tmp_path / "out")
    assert out.is_absolute() and out.parent == (tmp_path / "out").resolve()     # used as is by iiwa7_hardware
    got = yaml.safe_load(out.read_text())
    assert got == {"/**/kuka_clik_controller": {"ros__parameters": {
        "nullspace_desired_configuration": [1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 2.0]}}}


@pytest.mark.parametrize("pose", [None, [1, 2, 3], [1, 2, 3, 4, 5, 6, "x"], [1, 2, 3, 4, 5, 6, True], "0 0 0"])
def test_a_missing_or_malformed_start_pose_is_refused(pose):
    d = {"/**": {"ros__parameters": {"move_to_start": {}}}} if pose is None else doc(pose)
    with pytest.raises(ValueError):
        cp.start_pose(d)


def test_task_names_the_settings_file_and_params_file_replaces_it(tmp_path):
    assert cp.params_path(CONFIG, "colour_rule") == CONFIG / "colour_rule.yaml"
    edited = tmp_path / "edited.yaml"
    edited.write_text("x: 1\n")
    assert cp.params_path(CONFIG, "colour_rule", str(edited)) == edited     # the dashboard's edited copy
    assert cp.params_path(CONFIG, "", str(edited)) == edited
    with pytest.raises(ValueError, match="colour_rule"):          # the error lists what task:= takes
        cp.params_path(CONFIG, "colour")
    with pytest.raises(ValueError, match="name the task"):
        cp.params_path(CONFIG, "")
    with pytest.raises(ValueError, match="does not exist"):
        cp.params_path(CONFIG, "colour_rule", str(tmp_path / "missing.yaml"))


def test_every_dashboard_task_launches_by_name_with_a_matching_posture(tmp_path):
    experiments = pytest.importorskip("experiments")
    names = cp.tasks(CONFIG)
    for e in experiments.EXPERIMENTS:
        assert e.task in names, e.key
        path = cp.params_path(CONFIG, e.task)
        pose = yaml.safe_load(cp.write_posture(path, tmp_path).read_text())
        start = yaml.safe_load(path.read_text())["/**"]["ros__parameters"]["move_to_start"]["target_joint_position"]
        assert pose["/**/kuka_clik_controller"]["ros__parameters"]["nullspace_desired_configuration"] == start, e.key
    assert not {"clik_nullspace_default", "iiwa7_hardware_controllers"} & set(names)   # not tasks

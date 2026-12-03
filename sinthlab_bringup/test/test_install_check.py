"""experiment_ctrl_gui/install_check.py: the dashboard refuses to start when the installed sinthlab_bringup
is not this checkout's code and settings (a stale build would run old behaviour, or load YAMLs other than the
ones the dashboard shows and sends).

    python3 -m pytest sinthlab_bringup/test
"""
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

import pytest  # noqa: E402

import experiments as ex  # noqa: E402
import install_check as ic  # noqa: E402

TASK_YAML = "config/pretrain_move_horizontal.yaml"
POSTURE_YAML = "config/clik_nullspace_pretrain.yaml"


def make(tmp_path, mode, ws="ws"):
    """A fake checkout (ws/src/repo) and an install prefix: linked (symlink-install), copied, or none.
    Config files are installed one by one, as ament's install(DIRECTORY config) does."""
    repo = tmp_path / ws / "src" / "repo"
    pkg = repo / "sinthlab_bringup"
    for rel, text in {"orchestrators/free_move_orchestrator.py": "a", "launch/x.launch.py": "b",
                      "sinthlab_bringup/actions/visual_cue.py": "c", "sinthlab_bringup/__init__.py": "",
                      TASK_YAML: "response_timeout_sec: 10.0\n",
                      POSTURE_YAML: "nullspace_desired_configuration: [0.0, 0.5]\n"}.items():
        (pkg / rel).parent.mkdir(parents=True, exist_ok=True)
        (pkg / rel).write_text(text)
    prefix = tmp_path / ws / "install" / "sinthlab_bringup"
    (prefix / "share" / "sinthlab_bringup").mkdir(parents=True)
    targets = {pkg / "orchestrators/free_move_orchestrator.py": prefix / "lib/sinthlab_bringup/free_move_orchestrator.py",
               pkg / "launch/x.launch.py": prefix / "share/sinthlab_bringup/launch/x.launch.py",
               pkg / "sinthlab_bringup": prefix / "lib/python3.12/site-packages/sinthlab_bringup",
               pkg / TASK_YAML: prefix / "share/sinthlab_bringup" / TASK_YAML,
               pkg / POSTURE_YAML: prefix / "share/sinthlab_bringup" / POSTURE_YAML}
    for src, dst in targets.items():
        dst.parent.mkdir(parents=True, exist_ok=True)
        if mode == "link":
            dst.symlink_to(src)
        elif src.is_dir():
            shutil.copytree(src, dst)
        else:
            shutil.copy(src, dst)
    return repo, prefix


def test_a_symlink_install_or_an_identical_copy_passes(tmp_path, monkeypatch):
    for mode in ("link", "copy"):
        repo, prefix = make(tmp_path / mode, mode)
        monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
        assert ic.problem(repo) is None, mode


def test_a_stale_build_is_refused_with_the_rebuild_command(tmp_path, monkeypatch):
    repo, prefix = make(tmp_path, "copy")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    (repo / "sinthlab_bringup/sinthlab_bringup/actions/visual_cue.py").write_text("c, newer")   # pulled, not rebuilt
    (repo / "sinthlab_bringup/sinthlab_bringup/actions/free_reach.py").write_text("new file")
    msg = ic.problem(repo)
    assert "2 file(s)" in msg and "actions/visual_cue.py" in msg and "actions/free_reach.py" in msg
    assert f"cd {tmp_path / 'ws'} && colcon build --symlink-install --packages-select sinthlab_bringup" in msg


def test_nothing_installed(tmp_path, monkeypatch):
    repo, _ = make(tmp_path, "copy")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(tmp_path / "elsewhere"))
    assert "not in the sourced workspace" in ic.problem(repo)


def test_a_stale_task_yaml_is_refused(tmp_path, monkeypatch):
    # Same code, older task YAML installed: with no edits the launch would load the installed 30 s while
    # the dashboard shows and sends the checkout's 10 s.
    repo, prefix = make(tmp_path, "copy")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    (prefix / "share/sinthlab_bringup" / TASK_YAML).write_text("response_timeout_sec: 30.0\n")
    msg = ic.problem(repo)
    assert msg and "1 file(s)" in msg and TASK_YAML in msg and "colcon build --symlink-install" in msg


def test_a_stale_clik_posture_or_a_missing_config_file_is_refused(tmp_path, monkeypatch):
    repo, prefix = make(tmp_path, "copy")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    (prefix / "share/sinthlab_bringup" / POSTURE_YAML).write_text("nullspace_desired_configuration: [0.0, 0.0]\n")
    (repo / "sinthlab_bringup/config/forage.yaml").write_text("new: 1\n")       # pulled, not yet installed
    msg = ic.problem(repo)
    assert "2 file(s)" in msg and POSTURE_YAML in msg and "config/forage.yaml" in msg


def test_a_symlink_install_follows_checkout_yaml_edits(tmp_path, monkeypatch):
    repo, prefix = make(tmp_path, "link")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    (repo / "sinthlab_bringup" / TASK_YAML).write_text("response_timeout_sec: 12.0\n")
    assert ic.problem(repo) is None
    assert (prefix / "share/sinthlab_bringup" / TASK_YAML).read_text() == "response_timeout_sec: 12.0\n"


def test_editor_files_in_config_are_ignored_without_git(tmp_path, monkeypatch):
    repo, prefix = make(tmp_path, "link")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    (repo / "sinthlab_bringup/config/.pretrain_move_horizontal.yaml.swp").write_text("x")
    (repo / "sinthlab_bringup/config/pretrain_move_horizontal.yaml~").write_text("x")
    assert ic.problem(repo) is None


def test_a_shadowing_overlay_with_older_settings_is_refused(tmp_path, monkeypatch):
    # Another workspace first on AMENT_PREFIX_PATH: ros2 launch would take its YAML, not this checkout's.
    repo, fresh = make(tmp_path, "link")
    _, old = make(tmp_path, "copy", ws="other_ws")
    (old / "share/sinthlab_bringup" / TASK_YAML).write_text("response_timeout_sec: 30.0\n")
    monkeypatch.setenv("AMENT_PREFIX_PATH", f"{old}:{fresh}")
    msg = ic.problem(repo)
    assert msg and str(old) in msg and TASK_YAML in msg
    # Rebuilding this workspace would not help: say another one is sourced first, and how to get out of it.
    assert "another workspace" in msg and f"source {tmp_path / 'ws'}/install/setup.bash" in msg
    assert "Rebuild:" not in msg
    monkeypatch.setenv("AMENT_PREFIX_PATH", f"{fresh}:{old}")
    assert ic.problem(repo) is None


@pytest.mark.skipif(not shutil.which("git"), reason="needs git")
def test_only_git_tracked_config_files_are_compared(tmp_path, monkeypatch):
    # Stray files the build never installs (and the launch never reads) must not block Start; a tracked
    # file that was pulled but not installed still does.
    repo, prefix = make(tmp_path, "copy")
    monkeypatch.setenv("AMENT_PREFIX_PATH", str(prefix))
    env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path), "GIT_CONFIG_NOSYSTEM": "1",
           "GIT_CONFIG_GLOBAL": os.devnull}
    git = ["git", "-C", str(repo), "-c", "user.name=Fixture", "-c", "user.email=fixture@invalid"]
    subprocess.run([*git, "init", "-q"], env=env, check=True)
    subprocess.run([*git, "add", "."], env=env, check=True)
    subprocess.run([*git, "commit", "-qm", "fixture"], env=env, check=True)
    config = repo / "sinthlab_bringup/config"
    for stray in ("pretrain_move_horizontal.yaml.orig", "#pretrain_move_horizontal.yaml#",
                  "pretrain_move_horizontal.yaml.save", "pretrain_move_horizontal.yaml:Zone.Identifier"):
        (config / stray).write_text("response_timeout_sec: 99.0\n")
    assert ic.problem(repo) is None
    (config / "forage.yaml").write_text("new: 1\n")
    subprocess.run([*git, "add", "sinthlab_bringup/config/forage.yaml"], env=env, check=True)
    msg = ic.problem(repo)
    assert msg and "1 file(s)" in msg and "config/forage.yaml" in msg and "Rebuild:" in msg


def _launch_defaults(launch_file):
    """The config files a wrapper launch loads when the dashboard passes no override."""
    text = (ex.BRINGUP / "launch" / launch_file).read_text()
    params = re.findall(r'FindPackageShare\("sinthlab_bringup"\), "config", "([^"]+)"', text)
    posture = re.findall(r'"clik_nullspace_cfg",\s*default_value="config/([^"]+)"', text)
    return params, posture


def test_every_config_a_launch_reads_by_default_is_checked_and_is_what_the_dashboard_shows(tmp_path):
    # With no edits the dashboard passes no params_file / clik_nullspace_cfg, so ros2 launch reads the
    # wrapper defaults from the install. Those must be the files the dashboard reads (and so shows and
    # sends) from the checkout, and the install check must compare them.
    checked = {name for name, _, _ in ic._pairs(ex.REPO, tmp_path)}
    _, base_posture = _launch_defaults("experiment_base.launch.py")
    assert f"config/{base_posture[0]}" in checked
    assert "config/iiwa7_hardware_controllers.yaml" in checked     # controller gains, read by iiwa7_hardware
    for exp in ex.BY_KEY.values():
        params, posture = _launch_defaults(exp.launch_file)
        assert params == [exp.params_yaml], exp.key
        assert f"config/{exp.params_yaml}" in checked, exp.key
        if exp.clik_nullspace:
            assert (posture or base_posture) == [exp.clik_nullspace], exp.key
            assert f"config/{exp.clik_nullspace}" in checked, exp.key

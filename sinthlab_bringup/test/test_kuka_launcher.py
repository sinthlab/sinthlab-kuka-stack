"""experiment_ctrl_gui/kuka.sh: the main target only ever runs GitHub's main, unedited (with or without
--no-pull), and each target keeps its port when options are forwarded after --.

Runs the real script in a temporary rig workspace: a git checkout cloned from a temporary bare "GitHub",
with ROS, colcon and run_gui.sh replaced by stubs, so nothing is built and no dashboard starts.

    python3 -m pytest sinthlab_bringup/test
"""
import os
import shutil
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
KUKA = ROOT / "experiment_ctrl_gui" / "kuka.sh"

pytestmark = pytest.mark.skipif(not (shutil.which("bash") and shutil.which("git")), reason="needs bash and git")

# Stands in for run_gui.sh: reports what kuka.sh would start the dashboard with.
RUN_GUI = """echo "branch=$(git -C "$LBR_WS/src/sinthlab-kuka-stack" symbolic-ref --short -q HEAD)"
echo "data=${SINTHLAB_DATA_DIR-REAL}"
echo "window=$KUKA_OPEN $KUKA_TARGET $KUKA_BRANCH"
for a in "$@"; do echo "arg=$a"; done
"""


def _git(env, *args, cwd=None):
    return subprocess.run(["git", *args], cwd=cwd, env=env, check=True, capture_output=True, text=True).stdout


@pytest.fixture
def rig(tmp_path):
    """A workspace for each target, cloned from one bare origin with branches main and feature."""
    gitcfg = tmp_path / "gitconfig"
    gitcfg.write_text("[user]\n\tname = Fixture\n\temail = fixture@invalid\n[init]\n\tdefaultBranch = main\n")
    env = {"PATH": os.environ["PATH"], "HOME": str(tmp_path / "home"), "GIT_CONFIG_GLOBAL": str(gitcfg),
           "GIT_CONFIG_NOSYSTEM": "1", "LANG": "C"}
    (tmp_path / "home").mkdir()
    seed = tmp_path / "seed"
    (seed / "experiment_ctrl_gui").mkdir(parents=True)
    (seed / "experiment_ctrl_gui" / "run_gui.sh").write_text(RUN_GUI)
    _git(env, "init", "-q", "-b", "main", str(seed))
    _git(env, "add", ".", cwd=seed)
    _git(env, "commit", "-qm", "main", cwd=seed)
    _git(env, "switch", "-qc", "feature", cwd=seed)
    _git(env, "commit", "-q", "--allow-empty", "-m", "feature", cwd=seed)
    origin = tmp_path / "origin.git"
    _git(env, "clone", "-q", "--bare", str(seed), str(origin))
    ros = tmp_path / "ros_setup.bash"
    ros.write_text("colcon() { [[ $1 == list ]] && echo sinthlab_bringup; return 0; }\n")   # build: a no-op
    for target in ("main", "test"):
        ws = tmp_path / f"{target}_ws"
        _git(env, "clone", "-q", "-b", "main", str(origin), str(ws / "src" / "sinthlab-kuka-stack"))
        env[f"KUKA_{target.upper()}_WS"] = str(ws)
    env["KUKA_ROS_SETUP"] = str(ros)

    class Rig:
        def repo(self, target):
            return Path(env[f"KUKA_{target.upper()}_WS"]) / "src" / "sinthlab-kuka-stack"

        def git(self, target, *args):
            return _git(env, "-C", str(self.repo(target)), *args)

        def advance_origin(self):
            """Someone merges into main on GitHub."""
            _git(env, "-C", str(seed), "switch", "-q", "main")
            _git(env, "-C", str(seed), "commit", "-q", "--allow-empty", "-m", "merged later")
            _git(env, "-C", str(seed), "push", "-q", str(origin), "main")

        def kuka(self, *args):
            p = subprocess.run(["bash", str(KUKA), *args], env=env, capture_output=True, text=True, timeout=60)
            out = {"code": p.returncode, "err": p.stderr, "args": []}
            for line in p.stdout.splitlines():
                key, _, value = line.partition("=")
                if key == "arg":
                    out["args"].append(value)
                elif key in ("branch", "data", "window"):
                    out[key] = value
            out["started"] = "branch" in out
            return out
    return Rig()


def test_the_window_and_its_label_go_through_the_environment(rig):
    """Not as options: kuka.sh is main's copy, and a branch from before server.py had them would refuse to start."""
    r = rig.kuka("main", "--no-pull")
    assert r["window"] == "1 main main" and r["args"] == ["--port", "8080"]
    r = rig.kuka("test", "feature")
    assert r["window"] == "1 test feature" and r["args"] == ["--port", "8081"]


def test_open_starts_nothing_and_names_its_targets(rig):
    for args in (["open"], ["open", "elsewhere"]):
        r = rig.kuka(*args)
        assert r["code"] != 0 and not r["started"] and "unknown target" in r["err"], args


def _port(args):
    import server                    # the dashboard's own command line, so argparse decides which --port wins
    return server.parse_args(args).port


def test_main_no_pull_refuses_a_feature_branch(rig):
    rig.git("main", "switch", "-q", "feature")
    r = rig.kuka("main", "--no-pull")
    assert r["code"] != 0 and not r["started"]
    assert "only runs main" in r["err"] and "feature" in r["err"]


def test_main_no_pull_refuses_a_detached_head(rig):
    rig.git("main", "switch", "-q", "--detach", "main")
    r = rig.kuka("main", "--no-pull")
    assert r["code"] != 0 and not r["started"]
    assert "detached HEAD" in r["err"]


def test_main_no_pull_on_main_starts_on_8080_with_the_real_data_folder(rig):
    r = rig.kuka("main", "--no-pull")
    assert r["code"] == 0, r["err"]
    assert r["branch"] == "main" and r["data"] == str(rig.repo("main") / "analysis") and _port(r["args"]) == 8080


def test_main_no_pull_refuses_uncommitted_edits(rig):
    (rig.repo("main") / "experiment_ctrl_gui" / "run_gui.sh").write_text(RUN_GUI + "# hand edit\n")
    r = rig.kuka("main", "--no-pull")
    assert r["code"] != 0 and not r["started"] and "uncommitted edits" in r["err"]


def test_main_refuses_local_commits_with_or_without_pull(rig):
    rig.git("main", "commit", "-q", "--allow-empty", "-m", "local fix on the rig")
    for args in (["main", "--no-pull"], ["main"]):
        r = rig.kuka(*args)
        assert r["code"] != 0 and not r["started"], args
        assert "not on origin/main" in r["err"] and "kuka test <branch>" in r["err"], args


def test_main_no_pull_refuses_a_checkout_behind_the_last_fetched_main(rig):
    rig.advance_origin()
    rig.git("main", "fetch", "-q", "origin")
    r = rig.kuka("main", "--no-pull")
    assert r["code"] != 0 and not r["started"] and "behind origin/main" in r["err"]
    r = rig.kuka("main")                                # the pull brings it up to date
    assert r["code"] == 0 and r["branch"] == "main", r["err"]


def test_main_no_pull_does_not_fetch(rig):
    rig.advance_origin()                                # not fetched yet: main is still the last fetched main
    before = rig.git("main", "rev-parse", "origin/main")
    r = rig.kuka("main", "--no-pull")
    assert r["code"] == 0, r["err"]
    assert rig.git("main", "rev-parse", "origin/main") == before


def test_main_with_pull_switches_a_feature_branch_back_to_main(rig):
    rig.git("main", "switch", "-q", "feature")
    r = rig.kuka("main")
    assert r["code"] == 0, r["err"]
    assert r["branch"] == "main" and r["data"] == str(rig.repo("main") / "analysis")


def test_main_refuses_another_branch_by_name(rig):
    r = rig.kuka("main", "feature")
    assert r["code"] != 0 and not r["started"] and "kuka test feature" in r["err"]


def test_test_target_keeps_its_branch_choices(rig):
    r = rig.kuka("test", "feature")                    # named: fetched, switched to, pulled
    assert r["code"] == 0, r["err"]
    assert r["branch"] == "feature" and r["data"].endswith("test_ws/test-recordings")
    r = rig.kuka("test", "--no-pull")                   # what it has, as is
    assert r["code"] == 0 and r["branch"] == "feature"
    r = rig.kuka("test")                                # what it has, pulled again
    assert r["code"] == 0 and r["branch"] == "feature"
    (rig.repo("test") / "experiment_ctrl_gui" / "run_gui.sh").write_text(RUN_GUI + "# trying an edit\n")
    r = rig.kuka("test", "--no-pull")                   # the test target may run local edits, as before
    assert r["code"] == 0 and r["branch"] == "feature", r["err"]
    rig.git("test", "checkout", "-q", "--", ".")
    rig.git("test", "commit", "-q", "--allow-empty", "-m", "local commit")
    assert rig.kuka("test", "--no-pull")["code"] == 0
    rig.git("test", "switch", "-q", "--detach", "feature")
    r = rig.kuka("test", "--no-pull")
    assert r["code"] != 0 and not r["started"] and "not on a branch" in r["err"]


@pytest.mark.parametrize("target, port", [("test", 8081), ("main", 8080)])
@pytest.mark.parametrize("forwarded", [[], ["--demo"], ["--robot-name", "lbr2"], ["--host", "127.0.0.1", "--demo"]])
def test_forwarded_options_keep_the_targets_port(rig, target, port, forwarded):
    r = rig.kuka(target, "--no-pull", "--", *forwarded)
    assert r["code"] == 0, r["err"]
    assert r["args"] == ["--port", str(port), *forwarded] and _port(r["args"]) == port


@pytest.mark.parametrize("forwarded", [["--port", "8082"], ["--port=8082"], ["--demo", "--port", "8082"],
                                       ["--po", "8082"]])
def test_an_explicit_port_overrides_the_targets(rig, forwarded):
    r = rig.kuka("test", "--no-pull", "--", *forwarded)
    assert r["code"] == 0, r["err"]
    assert _port(r["args"]) == 8082

"""The SmartPad app's settings, sent by the dashboard (experiment_ctrl_gui/smartpad_sender.py) and checked
by the app against its own choices (sunrise_controller_code/LbrImpedanceControlServer.java)."""
import re
import socket
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

import experiments as ex  # noqa: E402
import params  # noqa: E402
import server  # noqa: E402
import smartpad_sender  # noqa: E402
from sinthlab_bringup.helpers import live_params  # noqa: E402
from sinthlab_bringup.helpers import stiffness_profiles as sp  # noqa: E402

JAVA = (ROOT / "sunrise_controller_code" / "LbrImpedanceControlServer.java").read_text()
VALUES = {"smartpad.send_period_ms": 10, "smartpad.remote_ip": "172.31.1.148",
          "smartpad.stiffness_profile": "Z lock 2500, X/Y 1000, rot 120", "smartpad.damping": 0.7,
          "smartpad.nullspace_stiffness": 30.0, sp.PARK_KEY: [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]}
# The two families (README, "Two postures, one place"): these tasks park elbow-negative, every other elbow-positive.
ELBOW_NEG_YAMLS = {"apple_pluck_impedance.yaml", "virtual_fixtures_params.yaml"}


def _java_array(name):
    body = re.search(name + r"\s*=\s*\{(.*?)\};", JAVA, re.S).group(1)
    body = re.sub(r"//[^\n]*", "", body)
    return re.findall(r'"([^"]*)"', body) or [float(x) for x in re.findall(r"-?\d+(?:\.\d+)?", body)]


def _java_park(token):
    """The app's own pose for a park token: targetPark() indexes PARK_POSES_DEG by park_tokens_."""
    names = re.search(r"PARK_POSES_DEG\s*=\s*\{(.*?)\};", JAVA, re.S).group(1).replace(" ", "").split(",")
    name = names[_java_array("park_tokens_").index(token)]
    body = re.search(name + r"\s*=\s*\{(.*?)\};", JAVA, re.S).group(1)
    return [float(x) for x in body.split(",")]


def test_python_lists_equal_the_apps_choices():
    assert _java_array("send_periods_") == [str(v) for v in sp.SEND_PERIODS_MS]
    assert _java_array("client_names_") == sp.REMOTE_IPS
    assert _java_array("stiffness_profiles_") == list(sp.SMARTPAD_PROFILES)
    assert _java_array("damping_vals_") == sp.DAMPINGS
    assert _java_array("damping_options_") == sp.DAMPING_OPTIONS
    assert _java_array("ns_stiffness_vals_") == sp.NULLSPACE_STIFFNESSES
    assert _java_array("ns_stiffness_options_") == sp.NULLSPACE_OPTIONS
    assert _java_array("park_tokens_") == sp.PARKS
    assert _java_array("park_options_") == sp.PARK_OPTIONS
    rows = re.findall(r"\{\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+)\s*\}",
                      re.search(r"stiffness_vals_\s*=\s*\{(.*?)\n    \};", JAVA, re.S).group(1))
    assert [[float(v) for v in r] for r in rows] == list(sp.SMARTPAD_PROFILES.values())


def test_port_and_magic_match_the_app():
    assert f"SETTINGS_IN_PORT = {smartpad_sender.PORT};" in JAVA
    assert f'SETTINGS_MAGIC = "{smartpad_sender.MAGIC}";' in JAVA


@pytest.mark.parametrize("exp", ex.EXPERIMENTS, ids=lambda e: e.key)
def test_every_task_yaml_has_valid_smartpad_settings(exp):
    doc = yaml.safe_load((ex.CONFIG / exp.params_yaml).read_text())
    block = doc["/**"]["ros__parameters"]["smartpad"]
    values = {f"smartpad.{k}": v for k, v in block.items()}
    park = doc["/**"]["ros__parameters"]["move_to_park"]["target_joint_position"]
    assert sp.settings_problem({**values, sp.PARK_KEY: park}) is None
    assert sp.park_of(park) == ("elbow_neg" if exp.params_yaml in ELBOW_NEG_YAMLS else "elbow_pos")
    assert park == _java_park(sp.park_of(park))          # the app's own pose for that token is the task's park
    assert values["smartpad.stiffness_profile"] == exp.stiffness_profile
    for name, value in values.items():      # the dashboard's per-run check accepts them too
        assert live_params.check_value(name, value) is None


def test_settings_problem_names_the_bad_value():
    assert sp.settings_problem(VALUES) is None
    assert "damping" in sp.settings_problem({**VALUES, "smartpad.damping": 0.5})
    assert "remote_ip" in sp.settings_problem({**VALUES, "smartpad.remote_ip": "10.0.0.1"})
    assert "stiffness_profile" in sp.settings_problem({**VALUES, "smartpad.stiffness_profile": "Uniform 50"})
    assert "missing" in sp.settings_problem({k: v for k, v in VALUES.items() if k != "smartpad.damping"})
    assert "A4 = 0" in sp.settings_problem({**VALUES, sp.PARK_KEY: [0, 0, 0, 0, 0, 0, 0]})
    assert "7 joints" in sp.settings_problem({**VALUES, sp.PARK_KEY: [0, -55, 0, -95]})
    assert "missing" in sp.settings_problem({k: v for k, v in VALUES.items() if k != sp.PARK_KEY})
    assert live_params.check_value("smartpad.damping", 0.5)


def test_line_is_one_ascii_line_the_app_can_split():
    text = smartpad_sender.line("maze_gen", "Maze · generated; a=b", VALUES)
    assert text.isascii() and "\n" not in text
    head, *fields = text.split(";")
    assert head == smartpad_sender.MAGIC
    f = dict(x.split("=", 1) for x in fields)
    assert f == {"key": "maze_gen", "task": "Maze - generated- a-b", "period": "10", "ip": "172.31.1.148",
                 "profile": "Z lock 2500, X/Y 1000, rot 120", "damping": "0.7", "elbow": "30.0",
                 "park": "elbow_pos"}
    neg = smartpad_sender.line("apple_pluck", "Apple Pluck", {**VALUES, sp.PARK_KEY: [0, -55, 0, -95, 0, 10, 0]})
    assert neg.endswith(";park=elbow_neg")


def test_sender_sends_the_target_and_skips_none():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2.0)
    target = [None]
    s = smartpad_sender.SmartPadSender.__new__(smartpad_sender.SmartPadSender)   # no background thread
    s._target, s._log, s._address = (lambda: target[0]), Mock(), rx.getsockname()
    s._sock, s._last_error, s.last_line = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), None, None
    assert s.send_once() is None
    target[0] = ("apple_pluck", "Apple Pluck", {**VALUES, "smartpad.stiffness_profile": "Uniform 400"})
    sent = s.send_once()
    assert rx.recv(2048).decode() == sent and "profile=Uniform 400" in sent


def test_checklist_shows_the_tasks_values_as_the_app_names_them():
    rows = ex.BY_KEY["apple_pluck"].smartpad({**VALUES, "smartpad.damping": 0.2,
                                               "smartpad.nullspace_stiffness": 15.0})
    assert rows["Damping ratio (D0)"] == "0.2 (Light)"
    assert rows["Null-space (elbow) stiffness"] == "15 (Light)"
    assert rows["Remote IP address"] == "172.31.1.148 (this ROS computer)"
    assert ex.BY_KEY["apple_pluck"].smartpad()["Cartesian stiffness (K diagonal)"] == "Uniform 400"


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setattr(server.ex, "DATA", tmp_path)
    monkeypatch.setattr(params, "RUNS_DIR", tmp_path / "runs")
    monkeypatch.setattr(server.install_check, "problem", lambda *_: None)
    monkeypatch.setattr(server.App, "_ticker", lambda *_: None)
    monkeypatch.setattr(server.App, "_live_ticker", lambda *_: None)
    monkeypatch.setattr(server.smartpad_sender, "SmartPadSender", Mock())
    bridge = SimpleNamespace(available=True, reason="", status=lambda: None, robot=lambda: {})
    monkeypatch.setattr(server, "make_bridge", lambda *_: bridge)
    a = server.App(demo=False, robot_name="lbr")
    monkeypatch.setattr(a.runner, "clean_leftovers", lambda: None)
    monkeypatch.setattr(a.runner, "leftovers", lambda: [])

    def start(key, command, params_file):
        a.runner.experiment, a.runner.state = key, "running"
        a.runner.proc = SimpleNamespace(poll=lambda: None)
    monkeypatch.setattr(a.runner, "start", start)
    post = server.make_handler(a)._post
    return a, (lambda path, **body: post(None, path, body))


def test_server_sends_the_selected_task_then_the_run(app):
    a, post = app
    assert a.smartpad_target() is None                      # nothing selected yet
    post("/api/select", experiment="apple_pluck")
    key, label, values = a.smartpad_target()
    assert (key, values["smartpad.stiffness_profile"]) == ("apple_pluck", "Uniform 400")
    post("/api/subject", subject="M1")
    post("/api/params/maze_gen", name="smartpad.damping", value=0.3)       # a per-run edit is sent
    post("/api/start", experiment="maze_gen", subject="M1")
    post("/api/select", experiment="apple_pluck")           # another tab: the run's settings still go out
    key, _, values = a.smartpad_target()
    assert key == "maze_gen" and values["smartpad.damping"] == 0.3
    assert smartpad_sender.line(key, _, values).endswith(";park=elbow_pos")     # the run's park goes too
    assert a.state()["smartpad_sending"]["key"] == "maze_gen"
    a.runner.proc, a.runner.state = None, "idle"
    assert a.smartpad_target()[0] == "apple_pluck"


def test_server_refuses_to_send_or_start_with_a_value_the_app_lacks(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.params["maze_gen"].session_edits["smartpad.damping"] = 0.5     # past the per-run check, e.g. a hand edit
    post("/api/select", experiment="maze_gen")
    assert a.smartpad_target() is None
    with pytest.raises(ValueError, match="smartpad.damping"):
        post("/api/start", experiment="maze_gen", subject="M1")


# ---------------------------------------------------------------- the task's own stiffness requirement
# The free-move tasks' trial guard (free_move_orchestrator._smartpad_ok) refuses every go cue unless the
# cabinet reports the task's required_profile. The dashboard holds the settings it edits, sends and starts
# with to the same requirement (stiffness_profiles.task_settings_problem), and only for tasks with the guard.

GUARDED = [e for e in ex.EXPERIMENTS if sp.GUARD_PARAM in params.ExperimentParams(e).current()]


def test_every_shipped_task_passes_its_own_requirement():
    assert {e.key for e in GUARDED} >= {"free_move", "move_horizontal", "move_vertical", "n_choice", "maze_gen"}
    assert "apple_pluck" not in {e.key for e in GUARDED}
    for e in ex.EXPERIMENTS:
        values = params.ExperimentParams(e).current()
        assert sp.task_settings_problem(e.key, values) is None, e.key
        assert values["smartpad.stiffness_profile"] in sp.allowed_profiles(e.key, values)


@pytest.mark.parametrize("exp", GUARDED, ids=lambda e: e.key)
def test_guarded_tasks_accept_only_the_profile_their_guard_demands(exp):
    values = params.ExperimentParams(exp).current()
    need = sp.required_profile(exp.key)
    assert sp.allowed_profiles(exp.key, values) == [need]
    for other in set(sp.SMARTPAD_PROFILES) - {need}:
        problem = sp.task_settings_problem(exp.key, {**values, "smartpad.stiffness_profile": other})
        assert problem and need in problem
    off = {**values, sp.GUARD_PARAM: 0.0}                 # the guard off: any of the app's profiles
    assert sp.allowed_profiles(exp.key, off) == list(sp.SMARTPAD_PROFILES)
    assert all(sp.task_settings_problem(exp.key, {**off, "smartpad.stiffness_profile": p}) is None
               for p in sp.SMARTPAD_PROFILES)
    assert "disagrees" in sp.task_settings_problem(exp.key, {**values, sp.GUARD_PARAM: 400.0})


def test_tasks_without_the_guard_keep_every_profile():
    """Apple Pluck, Restricted Plane and the fixed-rail maze have no trial guard: any profile the app offers,
    including Uniform 400 for Apple Pluck (open PR #25)."""
    for key in ("apple_pluck", "restricted_plane", "maze"):
        values = params.ExperimentParams(ex.BY_KEY[key]).current()
        assert sp.GUARD_PARAM not in values
        assert sp.allowed_profiles(key, values) == list(sp.SMARTPAD_PROFILES)
        for p in sp.SMARTPAD_PROFILES:
            assert sp.task_settings_problem(key, {**values, "smartpad.stiffness_profile": p}) is None
    pluck = params.ExperimentParams(ex.BY_KEY["apple_pluck"])
    assert pluck.set_edit("smartpad.stiffness_profile", "Uniform 400") == "Uniform 400"


def test_per_run_edit_refuses_a_profile_the_trial_guard_would_reject():
    """Review finding: Cued Reaches (horizontal) took Uniform 1000 and sent it, then its first trial refused
    the cabinet's report of that same profile."""
    p = params.ExperimentParams(ex.BY_KEY["move_horizontal"])
    with pytest.raises(ValueError, match="Z lock 2500"):
        p.set_edit("smartpad.stiffness_profile", "Uniform 1000")
    assert "smartpad.stiffness_profile" not in p.edits
    row = next(r for r in p.describe() if r["name"] == "smartpad.stiffness_profile")
    assert row["choices"] == ["Z lock 2500, X/Y 1000, rot 120"]
    with pytest.raises(ValueError, match="disagrees"):
        p.set_edit(sp.GUARD_PARAM, 400.0)
    p.set_edit(sp.GUARD_PARAM, 0.0)                       # guard off: every profile is offered and taken
    row = next(r for r in p.describe() if r["name"] == "smartpad.stiffness_profile")
    assert row["choices"] == list(sp.SMARTPAD_PROFILES)
    p.set_edit("smartpad.stiffness_profile", "Uniform 1000")
    with pytest.raises(ValueError, match="Z lock 2500"):  # and the guard cannot come back on under it
        p.set_edit(sp.GUARD_PARAM, 1000.0)


def test_the_requirement_follows_the_yamls_experiment_which_the_page_cannot_edit():
    """Central review: the orchestrator's guard names its task by the YAML's `experiment`, the dashboard by
    its key. Editing `experiment` on Cued Reaches to free_move made the orchestrator want Uniform 1000 while
    the dashboard still asked for the Z lock. It is read-only now, and the check follows it anyway."""
    for e in GUARDED:
        assert params.ExperimentParams(e).current()["experiment"] == e.key
    p = params.ExperimentParams(ex.BY_KEY["move_horizontal"])
    with pytest.raises(ValueError, match="experiment cannot be edited"):
        p.set_edit("experiment", "free_move")
    assert "experiment" not in p.edits
    row = next(r for r in p.describe() if r["name"] == "experiment")
    assert row["read_only"] and row["value"] == "move_horizontal"
    assert next(r for r in p.describe() if r["name"] == sp.GUARD_PARAM)["read_only"] is None
    renamed = {**p.current(), "experiment": "free_move", sp.GUARD_PARAM: 1000.0}
    assert sp.allowed_profiles("move_horizontal", renamed) == ["Uniform 1000"]
    assert "must be Uniform 1000" in sp.task_settings_problem("move_horizontal", renamed)


def test_per_run_dropdown_can_leave_a_profile_the_guard_rejects():
    """Central review: with only the required profile listed, a wrong current one (a YAML or saved edit)
    showed as if the required one were chosen, so choosing it sent nothing and Start kept refusing."""
    p = params.ExperimentParams(ex.BY_KEY["move_horizontal"])
    z_lock = "Z lock 2500, X/Y 1000, rot 120"
    p.session_edits["smartpad.stiffness_profile"] = "Uniform 1000"
    row = next(r for r in p.describe() if r["name"] == "smartpad.stiffness_profile")
    assert row["value"] == "Uniform 1000" and row["choices"] == ["Uniform 1000", z_lock]
    assert p.set_edit("smartpad.stiffness_profile", z_lock) == z_lock
    row = next(r for r in p.describe() if r["name"] == "smartpad.stiffness_profile")
    assert row["choices"] == [z_lock]
    assert sp.task_settings_problem("move_horizontal", p.current()) is None


def test_other_smartpad_edits_are_not_blocked_by_a_problem_they_do_not_touch():
    """Central review: with the profile already wrong, editing the damping was refused with the profile's
    message. It is now taken; edits that cause a problem, or leave their own setting wrong, are not."""
    p = params.ExperimentParams(ex.BY_KEY["move_horizontal"])
    p.session_edits["smartpad.stiffness_profile"] = "Uniform 1000"
    assert p.set_edit("smartpad.damping", 0.3) == 0.3
    with pytest.raises(ValueError, match="smartpad.stiffness_profile must be Z lock"):
        p.set_edit("smartpad.stiffness_profile", "Uniform 100")          # still wrong: refused
    assert sp.task_settings_problem("move_horizontal", p.current()).startswith("smartpad.stiffness_profile")
    p.session_edits.pop("smartpad.stiffness_profile")
    with pytest.raises(ValueError, match="disagrees"):
        p.set_edit(sp.GUARD_PARAM, 400.0)                                # causes a problem: refused
    current = p.current()
    for name, bad in (("smartpad.send_period_ms", 3), ("smartpad.remote_ip", "1.2.3.4"),
                      ("smartpad.stiffness_profile", "Uniform 7"), ("smartpad.damping", 0.5),
                      ("smartpad.nullspace_stiffness", 7.0), (sp.GUARD_PARAM, 400.0)):
        assert sp.task_settings_problem("move_horizontal", {**current, name: bad}).startswith(name)


def test_server_neither_sends_nor_starts_a_profile_the_guard_rejects(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.params["move_horizontal"].session_edits["smartpad.stiffness_profile"] = "Uniform 1000"   # a hand edit
    post("/api/select", experiment="move_horizontal")
    assert a.smartpad_target() is None
    assert a.state()["smartpad_sending"] is None
    with pytest.raises(ValueError, match="smartpad.stiffness_profile must be Z lock"):
        post("/api/start", experiment="move_horizontal", subject="M1")
    assert not a.runner.running()
    a.params["move_horizontal"].session_edits.clear()
    assert a.smartpad_target()[2]["smartpad.stiffness_profile"] == "Z lock 2500, X/Y 1000, rot 120"


# ---------------------------------------------------------------- whose settings are sent
def _heartbeat(a, experiment, age=0.0):
    """The bridge's experiment status: `experiment`'s last heartbeat, received `age` s ago (now by default)."""
    import time
    rx = time.time() - age
    a.bridge.status = lambda: {"experiment": experiment, "node": "x", "_rx": rx}


def test_sender_sends_nothing_while_a_run_outside_the_dashboard_reports(app):
    """Review finding: N-Choice launched from a terminal, Free Move selected on the page: the run-status API
    said N-Choice, the sender offered Free Move."""
    a, post = app
    a.runner.emit = Mock()
    post("/api/select", experiment="free_move")
    assert a.smartpad_target()[0] == "free_move"           # idle: the selected task
    _heartbeat(a, "n_choice")
    assert a.running_experiment().key == "n_choice"
    assert a.smartpad_target() is None and a.smartpad_target() is None
    assert a.state()["external"] and a.state()["smartpad_sending"] is None
    said = [c.args[0] for c in a.runner.emit.call_args_list]
    assert len(said) == 1 and "N-Choice is running outside the dashboard" in said[0]   # once, not every second
    _heartbeat(a, "someone_elses_task")                     # not one of ours: still nothing
    assert a.smartpad_target() is None
    _heartbeat(a, "n_choice", age=server.STATUS_STALE_SEC + 1)  # stale: it has ended, back to the selected task
    assert a.smartpad_target()[0] == "free_move"


def _heartbeat_at(a, experiment, rx):
    """The bridge's experiment status: `experiment`'s last heartbeat, received at time `rx`."""
    a.bridge.status = lambda: {"experiment": experiment, "node": "x", "_rx": rx}


def _launch_ends(a, reaped_after=None):
    """Our launch ends the way LaunchRunner._pump records it (state and ended_at under its lock), without
    the server's _on_runner_state having run yet; its leftovers reaped `reaped_after` s later, if given."""
    import time
    with a.runner._lock:
        a.runner.proc, a.runner.state = SimpleNamespace(poll=lambda: 0, pid=4242), "idle"
        a.runner.ended_at = time.time()
        a.runner.reaped_at = None if reaped_after is None else a.runner.ended_at + reaped_after
    return a.runner.ended_at


def test_sender_keeps_our_runs_settings_while_it_runs_stops_and_winds_down(app):
    a, post = app
    a.runner.emit = Mock()
    post("/api/subject", subject="M1")
    post("/api/start", experiment="n_choice", subject="M1")
    post("/api/select", experiment="free_move")
    _heartbeat(a, "n_choice")
    assert a.smartpad_target()[0] == "n_choice"            # running
    a.runner.proc, a.runner.state = SimpleNamespace(poll=lambda: 0), "stopping"
    assert a.smartpad_target()[0] == "n_choice"            # stopping, launch process already gone
    ended = _launch_ends(a)                                # idle, before _on_runner_state (the old race)
    assert a.smartpad_target()[0] == "n_choice"            # its last heartbeat, still fresh
    _heartbeat_at(a, "n_choice", ended + 1.0)              # its nodes outlive ros2 launch until reaped
    assert a.smartpad_target()[0] == "n_choice"
    st = a.state()
    assert not st["external"] and st["smartpad_sending"]["key"] == "n_choice"   # no "from a terminal" banner
    with pytest.raises(RuntimeError, match="nothing is running"):
        post("/api/stop")
    a._on_runner_state()
    assert a.smartpad_target()[0] == "n_choice"
    assert not any("outside the dashboard" in c.args[0] for c in a.runner.emit.call_args_list)
    post("/api/start", experiment="n_choice", subject="M1")    # Start is not refused by our own heartbeat
    assert a.runner.running()
    ended = _launch_ends(a, reaped_after=1.0)              # reaped 1 s after the end: nothing of ours after
    a._on_runner_state()
    _heartbeat_at(a, "n_choice", ended + 2.0)
    assert a.smartpad_target() is None and a.state()["external"]
    with pytest.raises(RuntimeError, match="outside the dashboard"):
        post("/api/start", experiment="n_choice", subject="M1")
    _heartbeat_at(a, "free_move", ended - 0.5)             # another task: never ours
    assert a.smartpad_target() is None and a.state()["external"]
    a.bridge.status = lambda: None
    assert a.smartpad_target()[0] == "n_choice"            # idle again: the selected task (the last Start's)


def test_runner_records_the_end_and_the_reap_of_its_launch(tmp_path, monkeypatch):
    """LaunchRunner.ended_at is set with state "idle" under one lock; ours_until reaches past it until the
    launch's leftovers are reaped, at most REAP_MAX_SEC."""
    import time
    import runner as rn
    monkeypatch.setattr(rn, "LOG_DIR", tmp_path)
    monkeypatch.setattr(rn, "CLEANUP_GRACE_SEC", 0.0)
    seen = []
    r = rn.LaunchRunner(lambda _: None, lambda: seen.append((r.state, r.ended_at)))
    assert r.ours_until() is None
    r.start("free_move", [sys.executable, "-c", "pass"], None)
    assert r.ours_until() is None
    deadline = time.time() + 10
    while r.reaped_at is None and time.time() < deadline:
        time.sleep(0.05)
    assert seen[0] == ("running", None)
    state, ended = seen[-1]
    assert state == "idle" and ended is not None           # the state callback already sees the end
    assert r.ours_until() == max(r.reaped_at, ended)     # a reap may finish before _pump sees the exit
    r.reaped_at = ended - 1.0                              # reaped before the exit was seen: nothing after the end
    assert r.ours_until() == ended
    r.reaped_at = None                                     # not reaped yet: the longest the reap can take
    assert r.ours_until() == ended + rn.REAP_MAX_SEC


def test_park_of_follows_the_elbow():
    assert sp.park_of([0, -55, 0, -95, 0, 10, 0]) == "elbow_neg"
    assert sp.park_of(["-3.6", "45", "-3.6", "95", "0.7", "90", "-15.7"]) == "elbow_pos"
    for bad in ([0, 0, 0, 0, 0, 0, 0], [1, 2, 3], None, "park", [0, 0, 0, "x", 0, 0, 0]):
        with pytest.raises(ValueError):
            sp.park_of(bad)


def test_the_app_takes_its_park_from_its_own_constants_and_reports_it():
    """The line's park is a token the app maps to its own pose: it never parses a pose off the network."""
    assert "static double[] targetPark(String token)" in JAVA
    assert 'choiceIndex("park", park_tokens_, f.get("park"))' in JAVA      # any other token: the line is refused
    assert "moveToStartupPose(park_token_);" in JAVA
    assert '\\"park\\": \\"%s\\"' in JAVA and "park_token_, settings_source_" in JAVA
    assert JAVA.count("ptpDeg(park);") == 2 and "ptpDeg(STARTUP_POSE_DEG)" not in JAVA


def test_checklist_names_the_tasks_park_as_the_app_does():
    rows = ex.BY_KEY["maze"].smartpad({**VALUES})
    assert rows["Park pose"] == sp.PARK_OPTIONS[1]
    rows = ex.BY_KEY["apple_pluck"].smartpad({**VALUES, sp.PARK_KEY: [0, -55, 0, -95, 0, 10, 0]})
    assert rows["Park pose"] == sp.PARK_OPTIONS[0]
    assert "move_to_park" in ex.BY_KEY["apple_pluck"].smartpad()["Park pose"]      # no values: says where it comes from

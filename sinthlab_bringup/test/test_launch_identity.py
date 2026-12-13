"""One owner of the juice valve (experiment_ctrl_gui/valve.py), the Start id that names a launch's run
folder (helpers/run_identity.py), and the subject passed to ROS as typed. No ROS, no cabinet: a fake
launch, the simulated cabinet, synthetic run folders, and controlled interleavings.

    python3 -m pytest sinthlab_bringup/test/test_launch_identity.py
"""
import ast
import datetime as dt
import os
import sys
import threading
import time
import types
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

import testkit as kit
import params
import server
import valve
from sinthlab_bringup.helpers import outcome_tables as ot
from sinthlab_bringup.helpers import run_identity

ROOT = Path(__file__).resolve().parents[2]

TASK = "free_move"
WHEN = dt.datetime(2026, 12, 3, 9, 15, 0)


class FakeProc:
    """A launch process: running until end()."""

    def __init__(self, code=None):
        self.code = code

    def poll(self):
        return self.code

    def end(self, code=0):
        self.code = code


@pytest.fixture
def dash(tmp_path, monkeypatch):
    monkeypatch.setattr(server.ex, "DATA", tmp_path / "data")
    monkeypatch.setattr(params, "RUNS_DIR", tmp_path / "runs")
    monkeypatch.setattr(server.install_check, "problem", lambda *_: None)
    monkeypatch.setattr(server.install_check, "lbr_guard_problem", lambda: None)
    monkeypatch.setattr(server.App, "_ticker", lambda *_: None)
    monkeypatch.setattr(server.App, "_live_ticker", lambda *_: None)
    monkeypatch.setattr(server.smartpad_sender, "SmartPadSender", Mock())
    monkeypatch.setattr(server.calibration.reward_volume, "FOLDER", tmp_path / "reward_calibrations")
    status = {"value": None}
    bridge = SimpleNamespace(available=True, reason="", status=lambda: status["value"], robot=lambda: {},
                             set_params=Mock(return_value=(True, "accepted")))
    monkeypatch.setattr(server, "make_bridge", lambda *_: bridge)
    app = server.App(demo=False, robot_name="lbr")
    app.calib._scale = 0.0
    app.calib.demo = True                     # the simulated cabinet
    monkeypatch.setattr(app.runner, "clean_leftovers", lambda: None)
    monkeypatch.setattr(app.runner, "leftovers", lambda: [])
    app.launched = []                         # the commands "launched"
    app.status_box = status

    def start(key, command, params_file, proc=None):
        app.launched.append(command)
        app.runner.experiment, app.runner.params_file = key, params_file
        app.runner.started_at = time.time()
        app.runner.state = "running"
        app.runner.proc = proc or FakeProc()

    monkeypatch.setattr(app.runner, "start", start)
    post = server.make_handler(app)._post
    app.post = lambda path, **body: post(None, path, body)
    app.select_subject("M1")
    return app


def go(app, subject="M1", key=TASK):
    """Select the monkey (Start refuses a monkey changed at Start), then press Start."""
    if app.subject != subject:
        app.post("/api/subject", subject=subject)
    return app.post("/api/start", experiment=key, subject=subject)


def finish(app):
    """The launch ends (as LaunchRunner._pump reports it)."""
    app.runner.proc.end(0)
    app.runner.state = "idle"
    app._on_runner_state()


def wait_until(cond, timeout=5.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        if cond():
            return
        time.sleep(0.01)
    raise AssertionError("condition never met")


def start_id_of(command):
    return next(a.split(":=", 1)[1] for a in command if a.startswith("start_id:="))


def recorder_folder(app, subject, start_id, when=WHEN, task=TASK):
    """What TrialRecorder makes at start-up: the run folder, then run_launch.json in it."""
    folder = ot.create_run_folder(server.ex.DATA, subject, task, when)
    run_identity.write(folder, start_id, subject, task, f"{when:%Y%m%d_%H%M%S}", when)
    return folder


def old_run(subject, when, version=999, task=TASK, start_id="0123456789ab", stamp=None):
    """A recording already on disk (copied in, or from an earlier run), made to look newest by mtime."""
    folder = ot.create_run_folder(server.ex.DATA, subject, task, when)
    if start_id is not None:
        run_identity.write(folder, start_id, subject, task, f"{when:%Y%m%d_%H%M%S}", when)
    (folder / "trials.csv").write_text(f"subject,outcome\n{subject},session_end\n")
    (folder / "subject_profile.yaml").write_text(f"version: {version}\n")
    stamp = stamp or time.time() + 60
    os.utime(folder, (stamp, stamp))
    return folder


# ================================================================== the valve: Start against calibration

def test_prime_during_starts_cleanup_is_refused_and_start_goes_ahead(dash):
    app = dash
    seen = {}

    def prime_meanwhile():
        with pytest.raises(RuntimeError, match="Free Move is starting or running"):
            app.calib.prime("", 4, 120, 5)
        seen["job"] = app.calib.job

    app.runner.clean_leftovers = prime_meanwhile
    go(app)
    assert seen["job"] is None and app.runner.running() and app.calib.running() is None
    assert app.valve.holder().kind == "run"
    finish(app)
    assert app.valve.holder() is None
    app.calib.prime("", 4, 120, 2)                     # free again once the launch has ended
    wait_until(lambda: app.calib.job is None)
    assert app.calib.last["ok"]


def test_start_while_a_calibration_job_dispenses_is_refused(dash):
    app = dash
    gate, entered = threading.Event(), threading.Event()
    real = app.calib._fake.call

    def held_cabinet(cmd):
        entered.set()
        gate.wait(5)
        return real(cmd)

    app.calib._fake.call = held_cabinet
    app.calib.prime("", 4, 120, 3)
    assert entered.wait(5)                              # the first pulse is under way
    with pytest.raises(RuntimeError, match=r"Reward calibration is using the valve \(Prime 3"):
        go(app)
    assert app.launched == [] and app.valve.holder().kind == "calibration"
    gate.set()
    wait_until(lambda: app.calib.job is None)
    assert app.valve.holder() is None
    go(app)
    assert app.runner.running()


def test_both_orders_race_to_one_owner(dash):
    """Start and Prime released together, many times. Each holds what it got until both have tried (Start
    in its cleanup, Prime in its first pulse): exactly one of them may have the valve."""
    app = dash
    real = app.calib._fake.call
    for _ in range(25):
        go_now, hold, in_cleanup = threading.Barrier(2), threading.Event(), threading.Event()
        out = {}

        def cleanup():
            in_cleanup.set()
            hold.wait(5)

        def cabinet(cmd):
            hold.wait(5)
            return real(cmd)

        app.runner.clean_leftovers = cleanup
        app.calib._fake.call = cabinet

        def start():
            go_now.wait()
            try:
                app.start(TASK, "M1")
                out["start"] = True
            except RuntimeError:
                out["start"] = False

        def prime():
            go_now.wait()
            try:
                app.calib.prime("", 4, 120, 1)
                out["prime"] = True
            except RuntimeError:
                out["prime"] = False

        ts = threading.Thread(target=start)
        tp = threading.Thread(target=prime)
        ts.start()
        tp.start()
        tp.join(5)                                       # Prime has tried (it returns once dispensing)
        wait_until(lambda: in_cleanup.is_set() or not ts.is_alive())    # Start has tried
        hold.set()
        ts.join(5)
        assert out["start"] != out["prime"], out
        if out["start"]:
            finish(app)
        wait_until(lambda: app.calib.job is None)
        assert app.valve.holder() is None


@pytest.mark.parametrize("failure", ["preflight", "leftovers", "exception", "terminal_run"])
def test_a_start_that_does_not_launch_gives_the_valve_back(dash, monkeypatch, failure):
    app = dash
    if failure == "preflight":
        monkeypatch.setattr(server.install_check, "problem", lambda *_: "the install is stale")
    elif failure == "leftovers":
        app.runner.leftovers = lambda: [(123, "ros2_control_node")]
    elif failure == "exception":
        def boom(*_a, **_k):
            raise OSError("ros2: not found")
        app.runner.start = boom
    else:                                                # an experiment started from a terminal
        app.status_box["value"] = {"experiment": "maze", "node": "/lbr/maze", "_rx": time.time()}
    with pytest.raises((RuntimeError, ValueError, OSError)):
        app.start(TASK, "M1")
    assert app.valve.holder() is None and app._run_launch is None
    if failure == "terminal_run":                       # the calibration's own check still refuses
        with pytest.raises(RuntimeError, match="maze is running"):
            app.calib.prime("", 4, 120, 1)
        assert app.valve.holder() is None
    else:
        app.calib.prime("", 4, 120, 1)
        wait_until(lambda: app.calib.job is None)


def test_a_launch_that_ends_at_once_gives_the_valve_back(dash):
    app = dash
    real = app.runner.start

    def exits_at_once(key, command, params_file):
        real(key, command, params_file, proc=FakeProc(code=1))
        app.runner.state = "idle"                       # _pump got there before start() returned

    app.runner.start = exits_at_once
    app.start(TASK, "M1")
    assert app.valve.holder() is None and app._run_launch is None


def test_a_second_start_while_one_is_checked_is_refused(dash):
    app = dash
    inside, release = threading.Event(), threading.Event()

    def slow_cleanup():
        inside.set()
        release.wait(5)

    app.runner.clean_leftovers = slow_cleanup
    t = threading.Thread(target=app.start, args=(TASK, "M1"))
    t.start()
    assert inside.wait(5)
    with pytest.raises(RuntimeError, match="Free Move is starting or still ending"):
        app.start("n_choice", "M1")
    release.set()
    t.join(5)
    assert len(app.launched) == 1


def test_a_calibration_job_that_fails_ends_and_frees_the_valve(dash):
    app = dash
    sent = []

    def broken(cmd):
        sent.append(cmd)
        if cmd.startswith("PULSE"):
            raise OSError("network unreachable")
        return True, "OK", 1.0

    app.calib._fake.call = broken
    app.calib.prime("", 4, 120, 3)
    wait_until(lambda: app.calib.job is None)
    assert not app.calib.last["ok"] and "network unreachable" in app.calib.last["text"]
    assert "ALLOFF" in sent and app.valve.holder() is None


def test_weighing_does_not_hold_the_valve(dash, tmp_path):
    app = dash
    r = app.calib.new_sweep("", "x", 1, 0, [30, 60], 1, 0, 2)
    app.calib.batch("", 4, r["set"], "single")
    wait_until(lambda: app.calib.job and app.calib.job["phase"] == "weigh")
    assert app.valve.holder() is None
    go(app)       # as before: Start is allowed while weighing
    with pytest.raises(RuntimeError, match="Finish the current job"):
        app.calib.prime("", 4, 120, 1)


def test_a_stopped_job_frees_the_valve(dash):
    app = dash
    app.calib._scale = 1.0
    app.calib.prime("", 4, 120, 20)
    app.calib.stop()
    wait_until(lambda: app.calib.job is None)
    assert app.valve.holder() is None


def test_diagnostics_pulses_wait_for_the_valve(dash, monkeypatch):
    app = dash
    monkeypatch.setattr(server.ttl, "call", lambda addr, cmd: (True, "OK " + cmd, 1.0))   # no cabinet
    inside, release = threading.Event(), threading.Event()

    def slow_cleanup():
        inside.set()
        release.wait(5)

    app.runner.clean_leftovers = slow_cleanup
    t = threading.Thread(target=app.start, args=(TASK, "M1"))
    t.start()
    assert inside.wait(5)
    with pytest.raises(RuntimeError, match="Free Move is using the valve"):
        app.ttl("172.31.1.147", "PULSE 4 100")
    assert app.ttl("172.31.1.147", "STATUS")["ok"]
    release.set()
    t.join(5)
    finish(app)
    assert app.ttl("172.31.1.147", "PULSE 4 100")["ok"] and app.valve.holder() is None


def test_claims_are_exclusive_and_an_old_release_frees_nothing():
    owner = valve.ValveOwner()
    a = owner.claim("run", "A")
    with pytest.raises(valve.ValveBusy) as exc:
        owner.claim("calibration", "B")
    assert exc.value.holder is a
    a.release()
    b = owner.claim("calibration", "B")
    a.release()                                          # stale: B keeps it
    assert owner.holder() is b and b.held and not a.held
    b.release()
    b.release()
    assert owner.holder() is None


# ================================================================== the run's folder, by its Start id

def test_the_runs_own_folder_gets_the_profile_however_recent_another_is(dash, monkeypatch):
    app = dash
    rows = []
    monkeypatch.setattr(server, "_session_row", lambda _app, folder: rows.append(folder))
    app.post("/api/subject", subject="M1")
    app.post("/api/profile/save", exp=TASK, values={"reward.pulse_ms": 420})
    go(app)
    sid = start_id_of(app.launched[-1])
    actual = recorder_folder(app, "M1", sid)
    (actual / "subject_profile.yaml").write_text("version: 999\n")
    older = old_run("M1", WHEN - dt.timedelta(days=1))                  # copied in after the launch
    same_second = old_run("M1", WHEN, start_id="fedcba987654")         # another launch, same second
    no_id = old_run("M1", WHEN + dt.timedelta(minutes=1), start_id=None)   # a terminal launch / old data
    assert same_second.name.endswith("-02")
    assert app.data_folder() == str(actual)
    assert app.run_trials(TASK)["run"] == actual.name
    finish(app)
    assert yaml.safe_load((actual / "subject_profile.yaml").read_text())["version"] == 1
    for other in (older, same_second, no_id):
        assert yaml.safe_load((other / "subject_profile.yaml").read_text())["version"] == 999
    assert rows == [str(actual)]
    # Later copies or touches change nothing: the folder was bound to the launch.
    os.utime(older, (time.time() + 600,) * 2)
    assert app.data_folder() == str(actual)


def test_a_launch_that_made_no_folder_writes_nowhere(dash, monkeypatch):
    app = dash
    rows = []
    monkeypatch.setattr(server, "_session_row", lambda _app, folder: rows.append(folder))
    app.post("/api/subject", subject="M1")
    app.post("/api/profile/save", exp=TASK, values={"reward.pulse_ms": 420})
    go(app)
    older = old_run("M1", WHEN)                                        # newest by mtime, not this launch's
    assert app.data_folder() is None
    finish(app)
    assert rows == [] and yaml.safe_load((older / "subject_profile.yaml").read_text())["version"] == 999
    assert any("left no recording folder" in line["text"] for line in app.runner.lines)


def test_two_folders_with_one_start_id_write_nowhere(dash, monkeypatch):
    app = dash
    rows = []
    monkeypatch.setattr(server, "_session_row", lambda _app, folder: rows.append(folder))
    go(app)
    sid = start_id_of(app.launched[-1])
    recorder_folder(app, "M1", sid)
    recorder_folder(app, "M1", sid)                     # a copy made before the dashboard looked
    assert app.data_folder() is None
    finish(app)
    assert rows == [] and any("Several folders" in line["text"] for line in app.runner.lines)


def test_same_second_launches_each_find_their_own(dash, monkeypatch):
    app = dash
    rows = []
    monkeypatch.setattr(server, "_session_row", lambda _app, folder: rows.append(folder))
    folders = []
    for _ in range(2):
        go(app)
        folders.append(recorder_folder(app, "M1", start_id_of(app.launched[-1])))
        assert app.data_folder() == str(folders[-1])
        finish(app)
    assert folders[1].name == folders[0].name + "-02" and rows == [str(f) for f in folders]
    assert start_id_of(app.launched[0]) != start_id_of(app.launched[1])


def test_between_runs_the_summary_is_this_monkeys_and_this_tasks(dash):
    app = dash
    app.post("/api/subject", subject="M1")
    m1 = old_run("M1", WHEN, stamp=time.time() - 3600)
    old_run("M1", WHEN - dt.timedelta(days=3))           # older, but copied (touched) just now
    old_run("M2", WHEN + dt.timedelta(hours=1))          # another monkey's, newer
    old_run("M1", WHEN + dt.timedelta(hours=2), task="n_choice")   # another task's
    assert app.run_trials(TASK)["run"] == m1.name
    app.post("/api/subject", subject="M2")
    assert app.run_trials(TASK)["run"].startswith("20261203_M2_")
    app.post("/api/subject", subject="M3")
    assert app.run_trials(TASK)["run"] is None


def test_between_runs_the_dashboards_last_run_and_terminal_runs(dash):
    app = dash
    app.post("/api/subject", subject="M1")
    go(app)
    mine = recorder_folder(app, "M1", start_id_of(app.launched[-1]), when=WHEN - dt.timedelta(days=1))
    finish(app)
    assert app.run_trials(TASK)["run"] == mine.name
    assert app.data_folder() == str(mine)                # the last run's folder, for Validate
    # A run launched from a terminal afterwards (no Start id) is in the history and is now the latest.
    terminal = old_run("M1", WHEN, start_id=None)
    app._last_run_launch = None
    assert app.run_trials(TASK)["run"] == terminal.name


def test_the_launch_passes_subject_and_start_id_as_typed(dash):
    app = dash
    for subject in ("001", "1", "0", "False", "null"):
        go(app, subject)
        cmd = app.launched[-1]
        assert f"subject:={subject}" in cmd
        sid = start_id_of(cmd)
        assert run_identity.check_start_id(sid) == sid
        folder = recorder_folder(app, subject, sid)
        assert app.data_folder() == str(folder)
        finish(app)
    names = {Path(p).name.split("_")[1] for p in map(str, server.ex.DATA.iterdir()) if "_" in Path(p).name}
    assert {"001", "1", "0", "False", "null"} <= names


# ================================================================== the subject and Start id at the ROS boundary

def _orchestrator_parameters():
    tree = ast.parse((ROOT / "sinthlab_bringup/launch/experiment_base.launch.py").read_text())
    node = next(n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "Node")
    params_list = next(k.value for k in node.keywords if k.arg == "parameters")
    launch_dict = next(e for e in params_list.elts if isinstance(e, ast.Dict))
    return {k.value: v for k, v in zip(launch_dict.keys, launch_dict.values)}, tree


@pytest.mark.parametrize("name", ["subject", "start_id"])
def test_the_launch_hands_subject_and_start_id_to_ros_as_strings(name):
    """Untyped, Jazzy's launch_ros reads a substitution as YAML: 001 -> 1, 0 -> 0, False -> False, null fails,
    and a hex Start id like 1234567e1234 would become a float. ParameterValue(value_type=str) keeps the text."""
    entries, tree = _orchestrator_parameters()
    v = entries[name]
    assert isinstance(v, ast.Call) and v.func.id == "ParameterValue"
    assert isinstance(v.args[0], ast.Call) and v.args[0].func.id == "LaunchConfiguration"
    assert v.args[0].args[0].value == name
    assert any(k.arg == "value_type" and getattr(k.value, "id", "") == "str" for k in v.keywords)
    declared = [n for n in ast.walk(tree) if isinstance(n, ast.Call) and getattr(n.func, "id", "") == "DeclareLaunchArgument"
                and n.args and getattr(n.args[0], "value", None) == name]
    assert declared and any(k.arg == "default_value" and k.value.value == "" for k in declared[0].keywords)


@pytest.mark.parametrize("value, kept", [("001", "001"), ("1", "1"), ("0", "0"), ("False", "False"),
                                         ("null", "null"), ("M1", "M1"), (" M7-b ", "M7-b"), ("", None),
                                         (None, None), (False, "False"), (0, "0")])
def test_the_recorder_keeps_the_subject_as_text(value, kept):
    assert run_identity.launch_text(value) == kept


def test_start_ids():
    sid = run_identity.new_start_id()
    assert run_identity.check_start_id(sid) == sid and run_identity.check_start_id("") is None
    for bad in ("../x", "ABCDEF012345", "123", "1234567e1234x"):
        with pytest.raises(ValueError):
            run_identity.check_start_id(bad)


def test_the_recorder_writes_the_launch_identity_first(tmp_path, monkeypatch):
    """TrialRecorder's start-up, with ROS stand-ins: the folder for the exact subject, and its run_launch.json."""
    sys.modules.setdefault("optas", types.ModuleType("optas"))
    monkeypatch.setattr(sys.modules["optas"], "RobotModel", lambda **_: SimpleNamespace(
        get_link_transform_function=lambda **_: None), raising=False)
    from sinthlab_bringup.actions import trial_recorder as tr
    from sinthlab_bringup.helpers import end_effector
    monkeypatch.setattr(end_effector, "record_columns", lambda node: None)
    monkeypatch.setattr(tr.SmartPadLink, "get", classmethod(lambda cls, log: SimpleNamespace(write_to=lambda d: None)))
    monkeypatch.setattr(tr.TrialRecorder, "_clock_triple", lambda self: {})
    sid = run_identity.new_start_id()
    node = kit.FakeNode({"subject": "001", "start_id": sid, "robot_description": ""})
    node.create_subscription = lambda *a, **k: None
    rec = tr.TrialRecorder(node, experiment=TASK, save_dir=str(tmp_path))
    folder = Path(rec._save_dir)
    assert folder.name.split("_")[1] == "001"
    data = run_identity.read(folder)
    assert (data["start_id"], data["subject"], data["experiment"]) == (sid, "001", TASK)
    assert run_identity.find(tmp_path, sid, TASK, "001") == [folder]
    assert run_identity.find(tmp_path, sid, TASK, "1") == []
    # A terminal launch: no id, never matched.
    node = kit.FakeNode({"subject": "", "robot_description": ""})
    node.create_subscription = lambda *a, **k: None
    rec = tr.TrialRecorder(node, experiment=TASK, save_dir=str(tmp_path))
    assert "_unknown_" in Path(rec._save_dir).name and run_identity.read(Path(rec._save_dir))["start_id"] is None


# ================================================================== errors once the launch has begun

@pytest.mark.parametrize("where", ["runner_start", "log_line"])
def test_an_error_after_the_launch_began_keeps_the_claim_and_the_record(dash, monkeypatch, where):
    """Start must not free the valve of a launch that runs: the run goes on, so its end still writes the
    profile copy and the sessions.csv row, and gives the valve back then."""
    app = dash
    rows = []
    monkeypatch.setattr(server, "_session_row", lambda _app, folder: rows.append(folder))
    app.post("/api/profile/save", exp=TASK, values={"reward.pulse_ms": 420})
    if where == "runner_start":                          # the process began, then its state broadcast failed
        fake = app.runner.start

        def start_then_raise(*args):
            fake(*args)
            raise RuntimeError("broadcast failed")
        app.runner.start = start_then_raise
    else:                                                # a log line after the launch failed
        real_emit, warned = app.runner.emit, []

        def emit(text, level=None):
            if text.startswith("Subject:"):
                raise ValueError("emit failed")
            if level == "warn":
                warned.append(text)
            return real_emit(text, level)
        app.runner.emit = emit
    assert go(app) == {"ok": True}
    if where == "log_line":
        assert any("ValueError: emit failed" in w and "The run goes on" in w for w in warned)
    launch = app._run_launch
    assert launch is not None and launch.proc is app.runner.proc
    assert app.valve.holder() is launch.claim
    with pytest.raises(RuntimeError, match="Free Move"):
        app.calib.prime("", 4, 120, 1)
    actual = recorder_folder(app, "M1", start_id_of(app.launched[-1]))
    finish(app)
    assert yaml.safe_load((actual / "subject_profile.yaml").read_text())["version"] == 1
    assert rows == [str(actual)]
    assert app.valve.holder() is None and app._run_launch is None


def test_a_start_whose_process_never_began_still_gives_the_valve_back(dash):
    app = dash

    def fails_before_popen(*_a):
        raise OSError("logs/ is read-only")
    app.runner.start = fails_before_popen
    with pytest.raises(OSError):
        app.start(TASK, "M1")
    assert app.valve.holder() is None and app._run_launch is None


# ================================================================== the runner reaches idle whatever its output

def _real_runner(tmp_path, monkeypatch, on_line=lambda _e: None):
    import runner as runner_mod
    monkeypatch.setattr(runner_mod, "LOG_DIR", tmp_path / "logs")
    monkeypatch.setattr(runner_mod, "CLEANUP_GRACE_SEC", 0.0)
    monkeypatch.setattr(runner_mod.LaunchRunner, "reap_group", lambda *_: None)
    ended = threading.Event()
    r = runner_mod.LaunchRunner(on_line, lambda: ended.set() if r.state == "idle" else None)
    return r, ended


def test_bytes_that_are_not_utf8_neither_crash_the_output_nor_hang_the_runner(tmp_path, monkeypatch):
    r, ended = _real_runner(tmp_path, monkeypatch)
    script = "import sys; w = sys.stdout.buffer.write; w(b'ok \\xff\\xfe bad\\n'); w(b'after\\n')"
    r.start("free_move", [sys.executable, "-c", script], None)
    assert ended.wait(10) and r.state == "idle" and r.exit_code == 0
    texts = [e["text"] for e in r.lines]
    assert "ok �� bad" in texts and "after" in texts


def test_a_failing_output_relay_still_ends_in_idle(tmp_path, monkeypatch):
    def on_line(entry):
        if entry["text"].startswith("line"):
            raise RuntimeError("relay failed")
    r, ended = _real_runner(tmp_path, monkeypatch, on_line)
    script = "import sys\nfor i in range(20000): print('line', i)\n"    # more than a pipe holds
    r.start("free_move", [sys.executable, "-c", script], None)
    assert ended.wait(10) and r.state == "idle" and r.exit_code == 0


def test_a_launch_that_exits_at_once_with_an_error_is_marked_failed(tmp_path, monkeypatch, dash):
    """Review 2026-12-06, B11: a launch that exited at once left the run lamp grey; the page turns it red from
    the state's exit_failed, which follows the runner's own rule for the log."""
    r, ended = _real_runner(tmp_path, monkeypatch)
    r.start("free_move", [sys.executable, "-c", "raise SystemExit(1)"], None)
    assert ended.wait(10) and r.state == "idle" and r.exit_code == 1
    assert any(e["text"] == "Launch exited with code 1." and e["level"] == "error" for e in r.lines)
    app = dash
    for code, failed in ((None, False), (0, False), (-2, False), (130, False), (1, True), (-15, True)):
        app.runner.exit_code = code
        assert app.state()["runner"]["exit_failed"] is failed, code


def test_a_stop_that_needs_sigterm_is_reported_as_not_stopping_cleanly(tmp_path, monkeypatch):
    """Review of #97: a Stop that had to escalate past Ctrl-C reads "did not stop cleanly", not "failed"."""
    import runner as runner_mod
    monkeypatch.setattr(runner_mod, "SIGINT_GRACE_SEC", 0.5)
    r, ended = _real_runner(tmp_path, monkeypatch)
    script = "import signal, sys, time\nsignal.signal(signal.SIGINT, signal.SIG_IGN)\nprint('up', flush=True)\ntime.sleep(30)\n"
    r.start("free_move", [sys.executable, "-c", script], None)
    deadline = time.time() + 10
    while not any(e["text"] == "up" for e in r.lines) and time.time() < deadline:
        time.sleep(0.05)
    r.stop()
    assert ended.wait(10) and r.state == "idle" and r.exit_code == -15 and r.forced == "SIGTERM"
    r.start("free_move", [sys.executable, "-c", "pass"], None)       # the next launch starts unforced
    assert r.forced is None

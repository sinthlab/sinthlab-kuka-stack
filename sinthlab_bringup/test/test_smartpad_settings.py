"""The SmartPad app's settings, sent by the dashboard (experiment_ctrl_gui/smartpad_sender.py) and checked
by the app against its own choices (sunrise_controller_code/LbrImpedanceControlServer.java)."""
import re
import socket
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

import experiments as ex
import params
import server
import smartpad_sender
from sinthlab_bringup.helpers import live_params
from sinthlab_bringup.helpers import stiffness_profiles as sp

ROOT = Path(__file__).resolve().parents[2]

JAVA = (ROOT / "sunrise_controller_code" / "LbrImpedanceControlServer.java").read_text()
VALUES = {"smartpad.send_period_ms": 10, "smartpad.remote_ip": "172.31.1.148",
          "smartpad.stiffness_profile": "Z lock 2500, X/Y 1000, rot 120", "smartpad.damping": 0.7,
          "smartpad.nullspace_stiffness": 30.0, sp.PARK_KEY: [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]}
# Every task parks elbow-positive, the app's one park since 2026-12 (the elbow-negative park went with the archived
# Apple Pluck and Restricted Plane). An app on the cabinet from before that deploy can still report elbow_neg.


def _java_array(name):
    body = re.search(name + r"\s*=\s*\{(.*?)\};", JAVA, re.S).group(1)
    body = re.sub(r"//[^\n]*", "", body)
    return re.findall(r'"([^"]*)"', body) or [float(x) for x in re.findall(r"-?\d+(?:\.\d+)?", body)]


def _java_park():
    """The app's own park pose (PARK_DEG)."""
    return [float(x) for x in re.search(r"PARK_DEG\s*=\s*\{(.*?)\};", JAVA, re.S).group(1).split(",")]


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


def test_the_other_ports_and_the_cabinet_address_are_written_alike():
    """Review 2026-12-06, section 5 item 4: UDP 30001 (the app's report to ROS), 30002 (TTL pulses) and the
    cabinet's address, each written in Python and Java."""
    from sinthlab_bringup.helpers import smartpad_link
    import ttl
    ttl_java = (ROOT / "sunrise_controller_code" / "TtlPulser.java").read_text()
    control = (ROOT / "sinthlab_bringup" / "sinthlab_bringup" / "helpers" / "experiment_control.py").read_text()
    calibration = (ROOT / "analysis" / "reward_calibration.py").read_text()
    sender = (ROOT / "experiment_ctrl_gui" / "smartpad_sender.py").read_text()
    assert f"SETTINGS_PORT = {smartpad_link.SETTINGS_PORT};" in JAVA
    assert f"DEFAULT_PORT = {ttl.PORT};" in ttl_java
    assert re.search(r"^PULSE_PORT = (\d+)$", control, re.M).group(1) == str(ttl.PORT)   # needs ROS to import
    cabinet = re.search(r'os\.environ\.get\("KUKA_CABINET_IP", "([\d.]+)"\)', sender).group(1)   # the default
    assert re.search(r'^DEFAULT_CABINET = "([\d.]+)"', calibration, re.M).group(1) == cabinet
    for exp in ex.EXPERIMENTS:
        doc = yaml.safe_load((ex.CONFIG / exp.params_yaml).read_text())
        assert doc["/**"]["ros__parameters"]["nsp_sync"]["cabinet_ip"] == cabinet, exp.params_yaml
    assert f"nc -u -w1 {cabinet} {ttl.PORT}" in ttl_java        # the example in its doc


def test_every_state_the_app_reports_is_documented_and_handled():
    """Review B10: smartpad_link's doc and the dashboard's Start gate know every state the app reports."""
    from sinthlab_bringup.helpers import smartpad_link
    states = set(re.findall(r'(?<!\w)state_ = "(\w+)"', JAVA))
    assert states == {"starting", "parking", "waiting", "asking", "running", "ending"}
    listed = re.search(r"`state`: ([a-z /]+);", smartpad_link.__doc__).group(1)
    assert set(listed.split(" / ")) == states
    for state in states - {"waiting"}:
        verdict, msg = smartpad_sender.start_gate(_report(state=state), 0.5, VALUES, "tok", waiting=True)
        assert verdict == "wait" and msg != f"Waiting for the SmartPad app: it is {state}.", state   # its own words


def test_port_and_magic_match_the_app():
    assert f"SETTINGS_IN_PORT = {smartpad_sender.PORT};" in JAVA
    assert f'SETTINGS_MAGIC = "{smartpad_sender.MAGIC}";' in JAVA
    assert f"STATUS_PORT = {smartpad_sender.STATUS_PORT};" in JAVA


def test_the_apps_report_and_answers_are_what_the_dashboard_reads():
    for field in ("keep_alive", "state", "runs", "answered", "answer", "remote_ip", "send_period_ms",
                  "stiffness_profile", "damping", "nullspace_stiffness", "mode", "paused"):
        assert f'\\"{field}\\"' in JAVA, field
    for state in ("parking", "waiting", "asking", "running"):
        assert f'state_ = "{state}"' in JAVA, state
    for answer in ("use", "keep", "invalid", "cancelled"):
        assert f'answer_ = new String[] {{ start, "{answer}" }}' in JAVA, answer
    assert 'indexOf(";start=")' in JAVA
    assert "String why = startLineRefusal();" in JAVA          # refuses ROS for a Start with other settings
    assert "dash != null ? dash : to, STATUS_PORT" in JAVA     # the report goes to the dashboard that sent the line
    assert "IDLE_LIMIT_MS = 30L * 60L * 1000L" in JAVA


@pytest.mark.parametrize("exp", ex.EXPERIMENTS, ids=lambda e: e.key)
def test_every_task_yaml_has_valid_smartpad_settings(exp):
    doc = yaml.safe_load((ex.CONFIG / exp.params_yaml).read_text())
    block = doc["/**"]["ros__parameters"]["smartpad"]
    values = {f"smartpad.{k}": v for k, v in block.items()}
    park = doc["/**"]["ros__parameters"]["move_to_park"]["target_joint_position"]
    assert sp.settings_problem({**values, sp.PARK_KEY: park}) is None
    assert sp.park_of(park) == "elbow_pos"
    assert park == _java_park()                          # the app's own pose is the task's park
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
    assert "elbow negative" in sp.settings_problem({**VALUES, sp.PARK_KEY: [0, -55, 0, -95, 0, 10, 0]})   # retired
    assert "stiffness_profile" in sp.settings_problem({**VALUES, "smartpad.stiffness_profile": "Uniform 400"})
    assert live_params.check_value("smartpad.damping", 0.5)


def test_line_is_one_ascii_line_the_app_can_split():
    text = smartpad_sender.line("maze_gen", "Maze · generated; a=b", VALUES)
    assert text.isascii() and "\n" not in text
    head, *fields = text.split(";")
    assert head == smartpad_sender.MAGIC
    f = dict(x.split("=", 1) for x in fields)
    assert f == {"key": "maze_gen", "task": "Maze - generated- a-b", "period": "10", "ip": "172.31.1.148",
                 "profile": "Z lock 2500, X/Y 1000, rot 120", "damping": "0.7", "elbow": "30.0",
                 "park": "elbow_pos", "settle": "skip"}
    neg = smartpad_sender.line("free_move", "Free Move", {**VALUES, sp.PARK_KEY: [0, -55, 0, -95, 0, 10, 0]})
    assert neg.endswith(";park=elbow_neg;settle=skip")
    assert "start" not in text


def test_line_with_a_start_request_ends_with_its_id():
    text = smartpad_sender.line("maze_gen", "Maze", VALUES, start="ab12;x")
    assert text.endswith(";park=elbow_pos;settle=skip;start=ab12-x")    # last, as the app's startOf() reads it either way
    assert smartpad_sender.line("maze_gen", "Maze", VALUES, start=None) == smartpad_sender.line("maze_gen", "Maze", VALUES)


def _report(**kw):
    """The app's report (LbrImpedanceControlServer.reportJson) holding VALUES (maze_gen's YAML), waiting for ROS."""
    r = {"app": "LbrImpedanceControlServer", "stiffness_profile": "Z lock 2500, X/Y 1000, rot 120",
         "stiffness": [1000.0, 1000.0, 2500.0, 120.0, 120.0, 120.0], "damping": 0.70, "nullspace_stiffness": 30.0,
         "nullspace_damping": 0.70, "send_period_ms": 10, "remote_ip": "172.31.1.148", "park": "elbow_pos", "keep_alive": True,
         "state": "waiting", "runs": 1, "answered": "", "answer": ""}
    r.update(kw)
    return r


def test_settings_difference():
    assert smartpad_sender.settings_difference(_report(), VALUES) == []
    diff = smartpad_sender.settings_difference(_report(stiffness_profile="Uniform 100", damping=0.2), VALUES)
    assert len(diff) == 2 and "Uniform 100" in diff[0] and "damping" in diff[1]
    assert smartpad_sender.settings_difference(_report(remote_ip="192.170.10.100"), VALUES)
    assert smartpad_sender.settings_difference(_report(send_period_ms=5), VALUES)
    assert smartpad_sender.settings_difference(_report(nullspace_stiffness=15.0), VALUES)
    assert smartpad_sender.settings_difference({}, VALUES)       # nothing reported: differs
    diff = smartpad_sender.settings_difference(_report(park="elbow_neg"), VALUES)   # the other park family
    assert diff == ["park elbow_neg (needs elbow_pos)"]
    no_park = {k: v for k, v in _report().items() if k != "park"}   # an app before the per-task park: elbow_neg
    assert smartpad_sender.settings_difference(no_park, VALUES) == ["park elbow_neg (needs elbow_pos)"]


@pytest.mark.parametrize("report, age, waiting, verdict, words", [
    (None, float("inf"), False, "launch", "as before"),            # no app running, or bind failed
    (_report(), 10.0, False, "launch", "as before"),               # an old report: the app has ended
    (_report(), 10.0, True, "declined", "stopped reporting"),      # ended while the Start waited (End app)
    ({**_report(), "keep_alive": None}, 0.5, False, "launch", "as before"),   # an older app
    (_report(), 0.5, False, "launch", "holds these"),
    (_report(stiffness_profile="Uniform 100"), 0.5, False, "wait", "Tap Use"),
    (_report(park="elbow_neg"), 0.5, False, "wait", "park elbow_neg"),     # a task of the other park family
    (_report(park="elbow_neg", listening=False), 0.5, False, "declined", "does not hear"),   # no dialog would come
    (_report(stiffness_profile="Uniform 100", listening=False), 0.5, True, "declined", "does not hear"),
    (_report(listening=False), 0.5, False, "launch", "holds these"),        # it holds them: no dialog needed
    (_report(state="parking"), 0.5, False, "wait", "park"),
    (_report(state="running"), 0.5, False, "wait", "last run"),
    (_report(state="asking"), 0.5, True, "wait", "dialog"),
    (_report(stiffness_profile="Uniform 100", answered="tok", answer="keep"), 0.5, True, "declined", "Keep current"),
    (_report(stiffness_profile="Uniform 100", answered="tok", answer="invalid"), 0.5, True, "declined", "refused"),
    (_report(stiffness_profile="Uniform 100", answered="old", answer="keep"), 0.5, True, "wait", "Tap Use"),
    (_report(answered="tok", answer="use"), 0.5, True, "launch", "holds these"),
    (_report(state="parking", paused=True, mode="AUT"), 0.5, True, "wait", "paused. Press Start on the SmartPad"),
    (_report(state="parking", paused=True, mode="T1"), 0.5, True, "wait", "Hold the enabling switch and press Start"),
    (_report(state="asking", paused=True), 0.5, True, "wait", "Hold the enabling switch"),   # no mode: say both
    (_report(state="ending"), 0.5, True, "wait", "30 min with no run"),     # a Start now still keeps the app
    (_report(state="starting"), 0.5, False, "wait", "set up"),
])
def test_start_gate(report, age, waiting, verdict, words):
    got, msg = smartpad_sender.start_gate(report, age, VALUES, "tok", waiting=waiting)
    assert got == verdict and words in msg


@pytest.mark.parametrize("env, sent", [("skip", "skip"), ("ptp", "ptp"), ("PTP", "skip"), ("", "skip")])
def test_the_settle_mode_goes_on_every_line(monkeypatch, env, sent):
    """KUKA_SMARTPAD_SETTLE (SETTLE in the app): anything but skip or ptp sends skip, and the sender says so."""
    monkeypatch.setattr(smartpad_sender, "SETTLE", env)
    assert f";settle={sent};start=t1" in smartpad_sender.line("maze_gen", "Maze", VALUES, start="t1")
    log = Mock()
    monkeypatch.setattr(smartpad_sender.threading, "Thread", Mock())
    smartpad_sender.SmartPadSender(lambda: None, log)
    assert log.called == (env not in smartpad_sender.SETTLE_MODES)


def test_the_app_settles_after_a_run_only_when_the_dashboard_asks():
    """SETTLE: after a run that ended at the park nothing moves; only the line's settle=ptp brings back the settling
    PTP. The cabinet's commanded pose is not used: it follows the measured one once the session ends. The harness
    (test_smartpad_app_sim) runs it."""
    end = JAVA[JAVA.index("            if (atPark()) {"):JAVA.index('"Run " + runs_ + " ended with the arm away from park.')]
    assert "if (!holdWhereRunEnded()) {" in end and end.index("holdWhereRunEnded") < end.index("ptpDeg(PARK_DEG);")
    assert "getCommandedJointPosition" not in JAVA and "SETTLE_SKIP_DEG" not in JAVA
    assert f'SETTLE_PTP = "{smartpad_sender.SETTLE_MODES[1]}";' in JAVA
    assert 'settingsFields(line).get("settle")' in JAVA


def test_the_page_says_when_the_apps_move_is_paused(app):
    a, _post = app
    a.app_status.receive(_report(state="parking", paused=True, mode="AUT"))
    got = a.state()["smartpad_app"]
    assert got["paused"] is True and got["mode"] == "AUT" and got["press"] == "Press Start on the SmartPad."
    a.app_status.receive(_report())                 # an app before 2026-12-11 sends neither
    got = a.state()["smartpad_app"]
    assert got["paused"] is False and got["mode"] is None


def test_the_page_says_how_to_clear_a_pause_between_runs(app):
    """OFF THE PATH: one long Start moves the arm back, another press goes on (the rig, 2026-12-15)."""
    a, _post = app
    off = _report(paused=True, off_path=True, mode="AUT")
    a.app_status.receive(off)
    got = a.state()["smartpad_app"]
    assert got["paused"] is True and got["press"].startswith("Hold Start on the SmartPad until the arm stops")
    assert smartpad_sender.press_start({**off, "mode": "T1"}).startswith("Hold the enabling switch and hold Start")
    verdict, msg = smartpad_sender.start_gate(off, 0.5, VALUES, "tok")
    assert verdict == "wait" and "paused after the last run" in msg and "until the arm stops" in msg


def _running(a, post, **report):
    """A run of maze_gen that Stop was pressed on, with the app serving it; returns its start id."""
    post("/api/subject", subject="M1")
    a.app_status.receive(_report())
    post("/api/start", experiment="maze_gen", subject="M1")
    a.app_status.receive(_report(**{"state": "running", "listening": True, "can_release": True, "released": "", **report}))
    a.bridge.stop = lambda exp: (True, "stopping")
    a.runner.stop = Mock(side_effect=lambda *args, **kw: setattr(a.runner, "state", "stopping"))
    a._own_heartbeat = lambda *_: True
    post("/api/stop")
    return a._start_token()


HELD = {"held": True, "phase": "stopped", "experiment": "maze_gen"}


def test_stop_has_the_app_end_its_hold_before_the_launch_ends(app):
    """RELEASE: ROS leaves only once the app reports that the hold of this run is over."""
    a, post = app
    token = _running(a, post)
    assert a._release is None                               # the arm is still parking: nothing asked
    a._on_status({"held": False, "phase": "parking"})
    assert a._release is None
    a._on_status(HELD)
    assert a._release == token and a.smartpad.send_once.called
    line = smartpad_sender.line(*a.smartpad_target(), start=a._start_token(), release=a._release)
    assert line.endswith(f";start={token};release={token}")
    for _ in range(3):
        a._on_status(HELD)                                  # every later status: asked once, still waiting
    assert sum("asking the SmartPad app" in str(c) for c in a.runner.emit.call_args_list) == 1
    a.app_status.receive(_report(state="running", can_release=True, released="another run"))
    assert not _wait_for(lambda: a.runner.stop.called, timeout=0.2)
    a.app_status.receive(_report(state="running", can_release=True, released=token))
    assert _wait_for(lambda: a.runner.stop.called)
    assert a.runner.stop.call_count == 1 and "has ended its hold" in a.runner.stop.call_args.args[0]
    assert a.runner.stop.call_args.kwargs["only"] is a.runner.proc and not a.stopping
    a.runner.proc, a.runner.state = None, "idle"
    a._on_runner_state()
    assert a._release is None                               # the line no longer asks


def test_stop_does_not_wait_for_an_app_that_never_answers(app, monkeypatch):
    a, post = app
    monkeypatch.setattr(smartpad_sender, "RELEASE_TIMEOUT_SEC", 0.1)
    _running(a, post)
    a._on_status(HELD)
    assert _wait_for(lambda: a.runner.stop.called)
    assert "ended its hold" not in a.runner.stop.call_args.args[0]
    assert any("did not end its hold" in str(c) for c in a.runner.emit.call_args_list)


@pytest.mark.parametrize("report", [{"can_release": False}, {"listening": False}, {"state": "waiting"}])
def test_stop_ends_the_launch_at_once_if_the_app_cannot_end_its_hold(app, report):
    a, post = app
    _running(a, post, **report)
    a._on_status(HELD)
    assert a.runner.stop.call_count == 1 and a._release is None


def test_stop_ends_the_launch_at_once_with_no_current_report(app):
    a, post = app
    _running(a, post)
    a.app_status._rx -= 10
    a._on_status(HELD)
    assert a.runner.stop.call_count == 1 and a._release is None


def test_stop_pressed_again_does_not_wait_for_the_app(app):
    a, post = app
    _running(a, post)
    a._on_status(HELD)
    assert not a.runner.stop.called
    post("/api/stop")
    assert a.runner.stop.call_count == 1 and "pressed again" in a.runner.stop.call_args.args[0]
    time.sleep(0.15)                                        # the waiting thread has seen it and adds nothing
    assert a.runner.stop.call_count == 1


def test_a_late_release_never_ends_the_next_launch():
    from runner import LaunchRunner
    r = LaunchRunner(on_line=Mock(), on_state=Mock())
    r.proc, r.state = SimpleNamespace(poll=lambda: None, pid=0), "running"
    r.stop("late", only=SimpleNamespace())
    assert r.state == "running"


def test_the_app_and_the_dashboard_agree_on_the_release():
    for field in ("off_path", "can_release", "released"):
        assert f'\\"{field}\\"' in JAVA, field
    assert 'settingsFields(line).get("release")' in JAVA
    assert "return ErrorHandlingAction.Ignore;" in JAVA and "EndApplication" not in JAVA


def test_app_status_keeps_the_latest_report():
    st = smartpad_sender.AppStatus(Mock(), port=0)
    assert st.latest() == (None, float("inf"))
    st.receive(_report(runs=3))
    report, age = st.latest()
    assert report["runs"] == 3 and 0 <= age < 1


def test_app_status_pauses_after_a_receive_error(monkeypatch):
    """Review: an OSError looped straight back into recvfrom, so a lasting error spun a core."""
    log, sleeps = Mock(), []
    st = smartpad_sender.AppStatus.__new__(smartpad_sender.AppStatus)
    st._log, st.port = log, 30004

    class Done(Exception):
        pass
    st._sock = Mock(recvfrom=Mock(side_effect=[OSError("down"), OSError("down"), Done()]))
    monkeypatch.setattr(smartpad_sender.time, "sleep", sleeps.append)
    with pytest.raises(Done):
        st._listen()
    assert sleeps == [1.0, 1.0] and log.call_count == 1 and "receiving on UDP 30004 failed" in log.call_args[0][0]


def test_app_status_listens_to_the_cabinet_only():
    log = Mock()
    st = smartpad_sender.AppStatus(log, port=0, source="127.0.0.1")
    tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    tx.sendto(b'{"runs": 4}', ("127.0.0.1", st.port))          # from the "cabinet"
    assert _wait_for(lambda: (st.latest()[0] or {}).get("runs") == 4)
    other = smartpad_sender.AppStatus(log, port=0, source="10.9.9.9")
    assert not other.accept("127.0.0.1", b'{"keep_alive": true, "state": "waiting"}')
    assert not other.accept("127.0.0.1", b'{"runs": 5}') and other.latest() == (None, float("inf"))
    assert log.call_count == 1 and "ignored a report from 127.0.0.1" in log.call_args[0][0]   # said once
    assert not st.accept("127.0.0.1", b"not json") and not st.accept("127.0.0.1", b"[1, 2]")


def test_sender_sends_the_target_and_skips_none():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2.0)
    target = [None]
    s = smartpad_sender.SmartPadSender.__new__(smartpad_sender.SmartPadSender)   # no background thread
    s._target, s._log, s._address = (lambda: target[0]), Mock(), rx.getsockname()
    s._token = s._release = lambda: None
    s._sock, s._last_error, s.last_line = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), None, None
    assert s.send_once() is None
    target[0] = ("free_move", "Free Move", {**VALUES, "smartpad.stiffness_profile": "Uniform 100"})
    sent = s.send_once()
    assert rx.recv(2048).decode() == sent and "profile=Uniform 100" in sent


def test_checklist_shows_the_tasks_values_as_the_app_names_them():
    rows = ex.BY_KEY["free_move"].smartpad({**VALUES, "smartpad.damping": 0.2,
                                             "smartpad.nullspace_stiffness": 15.0})
    assert rows["Damping ratio (D0)"] == "0.2 (Light)"
    assert rows["Null-space (elbow) stiffness"] == "15 (Light)"
    assert rows["Remote IP address"] == "172.31.1.148 (this ROS computer)"
    assert ex.BY_KEY["free_move"].smartpad()["Cartesian stiffness (K diagonal)"] == "Uniform 1000"


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setattr(server.ex, "DATA", tmp_path)
    monkeypatch.setattr(params, "RUNS_DIR", tmp_path / "runs")
    monkeypatch.setattr(server.install_check, "problem", lambda *_: None)
    monkeypatch.setattr(server.install_check, "lbr_guard_problem", lambda: None)
    monkeypatch.setattr(server.App, "_ticker", lambda *_: None)
    monkeypatch.setattr(server.App, "_live_ticker", lambda *_: None)
    monkeypatch.setattr(server.smartpad_sender, "SmartPadSender", Mock())
    status = smartpad_sender.AppStatus.__new__(smartpad_sender.AppStatus)     # no socket
    status._lock, status._report, status._rx = threading.Lock(), None, 0.0
    monkeypatch.setattr(server.smartpad_sender, "AppStatus", lambda *_: status)
    monkeypatch.setattr(server, "PENDING_POLL_SEC", 0.01)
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
    a.launched = []
    monkeypatch.setattr(a.runner, "emit", Mock())
    monkeypatch.setattr(a.runner, "start", lambda key, *args: (a.launched.append(key), start(key, *args)))
    return a, (lambda path, **body: post(None, path, body))


def test_server_sends_the_selected_task_then_the_run(app):
    a, post = app
    assert a.smartpad_target() is None                      # nothing selected yet
    post("/api/select", experiment="free_move")
    key, label, values = a.smartpad_target()
    assert (key, values["smartpad.stiffness_profile"]) == ("free_move", "Uniform 1000")
    post("/api/subject", subject="M1")
    post("/api/params/maze_gen", name="smartpad.damping", value=0.3)       # a per-run edit is sent
    post("/api/start", experiment="maze_gen", subject="M1")
    post("/api/select", experiment="free_move")             # another tab: the run's settings still go out
    key, _, values = a.smartpad_target()
    assert key == "maze_gen" and values["smartpad.damping"] == 0.3
    assert ";park=elbow_pos;" in smartpad_sender.line(key, _, values)     # the run's park goes too
    assert a.state()["smartpad_sending"]["key"] == "maze_gen"
    a.runner.proc, a.runner.state = None, "idle"
    assert a.smartpad_target()[0] == "free_move"


def test_server_refuses_to_send_or_start_with_a_value_the_app_lacks(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.params["maze_gen"].session_edits["smartpad.damping"] = 0.5     # past the per-run check, e.g. a hand edit
    post("/api/select", experiment="maze_gen")
    assert a.smartpad_target() is None
    with pytest.raises(ValueError, match="smartpad.damping"):
        post("/api/start", experiment="maze_gen", subject="M1")


def _wait_for(cond, timeout=2.0):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(0.01)
    return False


def test_start_launches_at_once_when_the_app_holds_the_tasks_settings_or_is_silent(app):
    a, post = app
    post("/api/subject", subject="M1")
    assert post("/api/start", experiment="maze_gen", subject="M1") == {"ok": True}    # no report: as before
    assert a.launched == ["maze_gen"]
    token = a._start_token()                # but the line still names this Start, for the whole run,
    assert token and smartpad_sender.line(*a.smartpad_target(), start=token).endswith(f"start={token}")
    a.runner.proc, a.runner.state = None, "idle"
    a._on_runner_state()                    # the launch ended: its valve claim back
    assert a._start_token() is None         # so an app nobody hears refuses a connection for other settings
    a.app_status.receive(_report())
    assert post("/api/start", experiment="maze_gen", subject="M1") == {"ok": True}
    assert a.launched == ["maze_gen", "maze_gen"] and a.state()["smartpad_app"]["state"] == "waiting"


def test_start_with_other_settings_waits_for_use_then_launches(app):
    a, post = app
    post("/api/subject", subject="M1")
    post("/api/select", experiment="maze_gen")
    a.app_status.receive(_report(stiffness_profile="Uniform 100", task="Apple Pluck"))
    r = post("/api/start", experiment="maze_gen", subject="M1")
    assert r["pending"] and "Tap Use" in r["message"] and a.launched == []
    st = a.state()
    assert st["pending_start"]["key"] == "maze_gen" and "Tap Use" in st["pending_start"]["message"]
    post("/api/select", experiment="free_move")             # browsing while it waits: the request stays
    key, _, _ = a.smartpad_target()
    token = a._start_token()
    assert key == "maze_gen" and token
    assert smartpad_sender.line(*a.smartpad_target(), start=token).endswith(f"start={token}")
    with pytest.raises(RuntimeError, match="Cancel start"):
        post("/api/start", experiment="maze_gen", subject="M1")
    a.app_status.receive(_report(answered=token, answer="use", state="waiting"))     # Use tapped
    assert _wait_for(lambda: a.launched == ["maze_gen"])
    assert a.state()["pending_start"] is None and a._start_token() == token     # kept for the run



def test_a_start_waiting_for_use_locks_its_tasks_settings(app):
    """Review 2026-12-06, B11: an edit made while a Start waited for Use was accepted and went into that run."""
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(stiffness_profile="Uniform 100", task="Apple Pluck"))
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    before = a.params["maze_gen"].current()["maze.turns"]
    for path, body in (("/api/params/maze_gen", {"name": "maze.turns", "value": before + 1}),
                       ("/api/params/maze_gen/reset", {}), ("/api/start_height/maze_gen", {"height_m": 0.5})):
        with pytest.raises(RuntimeError, match="waiting for Use.*Cancel start"):
            post(path, **body)
    assert a.params["maze_gen"].current()["maze.turns"] == before
    post("/api/params/free_move", name="reward_pulse.count", value=2)            # another task: still editable
    post("/api/cancel_start")
    post("/api/params/maze_gen", name="maze.turns", value=before + 1)           # dropped: editable again

def test_keep_current_declines_the_start(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(stiffness_profile="Uniform 100"))
    post("/api/start", experiment="maze_gen", subject="M1")
    token = a._start_token()
    a.app_status.receive(_report(stiffness_profile="Uniform 100", answered=token, answer="keep"))
    assert _wait_for(lambda: any("Keep current" in str(c) for c in a.runner.emit.call_args_list))
    assert a.launched == [] and not a.runner.running() and a._pending is None


def test_cancel_start_drops_a_pending_start_and_only_that(app):
    a, post = app
    post("/api/subject", subject="M1")
    with pytest.raises(RuntimeError, match="No Start is waiting"):
        post("/api/cancel_start")
    a.app_status.receive(_report(state="parking"))          # the app is still moving to park
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    with pytest.raises(RuntimeError, match="Cancel start before changing the monkey"):
        post("/api/subject", subject="M2")
    assert post("/api/cancel_start")["message"] == "nothing was launched"
    a.app_status.receive(_report())                          # it would launch now, but the start is gone
    assert not _wait_for(lambda: a.launched, timeout=0.2)
    post("/api/start", experiment="maze_gen", subject="M1")   # launches at once now
    with pytest.raises(RuntimeError, match="No Start is waiting"):
        post("/api/cancel_start")           # a page a second behind: the run is not stopped
    assert a.launched == ["maze_gen"] and a.runner.running()


def test_stop_cancels_a_pending_start(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(state="parking"))          # the app is still moving to park
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    assert post("/api/stop")["message"] == "nothing was launched"
    a.app_status.receive(_report())                          # it would launch now, but the start is gone
    assert not _wait_for(lambda: a.launched, timeout=0.2)
    assert a.state()["pending_start"] is None
    with pytest.raises(RuntimeError, match="nothing is running"):
        post("/api/stop")


def test_a_pending_start_runs_starts_checks_again_before_it_launches(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(state="parking"))
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    a.bridge.status = lambda: {"experiment": "free_move", "node": "terminal", "_rx": time.time()}
    a.app_status.receive(_report())                          # ready, but a run from a terminal started meanwhile
    assert _wait_for(lambda: any("outside the dashboard" in str(c) for c in a.runner.emit.call_args_list))
    assert a.launched == [] and a._pending is None


def test_a_pending_start_is_dropped_if_its_smartpad_settings_change(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(state="parking"))
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    # The page cannot edit a waiting task (check_not_waiting); the YAML or the profile can still change under it.
    a.params["maze_gen"].session_edits["smartpad.damping"] = 0.3
    a.app_status.receive(_report())
    assert _wait_for(lambda: any("changed while it waited" in str(c) for c in a.runner.emit.call_args_list))
    assert a.launched == [] and a._pending is None


# ---------------------------------------------------------------- the task's own stiffness requirement
# The free-move tasks' trial guard (free_move_orchestrator._smartpad_ok) refuses every go cue unless the
# cabinet reports the task's required_profile. The dashboard holds the settings it edits, sends and starts
# with to the same requirement (stiffness_profiles.task_settings_problem), and only for tasks with the guard.

GUARDED = [e for e in ex.EXPERIMENTS if sp.GUARD_PARAM in params.ExperimentParams(e).current()]


def test_every_shipped_task_passes_its_own_requirement():
    assert {e.key for e in GUARDED} >= {"free_move", "move_horizontal", "move_vertical", "n_choice", "maze_gen"}
    assert [e.key for e in GUARDED] == [e.key for e in ex.EXPERIMENTS]      # every task has the guard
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
    """The line's park is a token checked against the app's own (one since 2026-12): it never parses a pose off the
    network, and park=elbow_neg is refused like any value the app does not offer."""
    assert _java_array("park_tokens_") == ["elbow_pos"] and "elbow_neg" not in sp.PARKS
    assert 'choiceIndex("park", park_tokens_, f.get("park"))' in JAVA      # any other token: the line is refused
    assert "ELBOW_NEG" not in JAVA and "PARK_POSES_DEG" not in JAVA
    assert JAVA.count("ptpDeg(PARK_DEG);") == 3     # start-up (onto it, or after zero) and the settle; nothing else
    assert '\\"park\\": \\"%s\\"' in JAVA and "park_token_, settings_source_" in JAVA
    assert "ptpDeg(STARTUP_POSE_DEG)" not in JAVA


def test_checklist_names_the_tasks_park_as_the_app_does():
    rows = ex.BY_KEY["maze_gen"].smartpad({**VALUES})
    assert rows["Park pose"] == sp.PARK_OPTIONS[0]
    rows = ex.BY_KEY["free_move"].smartpad({**VALUES, sp.PARK_KEY: [0, -55, 0, -95, 0, 10, 0]})
    assert "move_to_park" in rows["Park pose"]          # not a park the app has: says where it comes from
    assert "move_to_park" in ex.BY_KEY["free_move"].smartpad()["Park pose"]      # no values: the same


def test_a_pending_start_holds_the_valve_and_its_start_id_until_dropped(app):
    """#33: a Start claims the valve before its checks; one waiting for the app keeps it (no calibration can
    start meanwhile), and its start_id is the start=<id> the app answers. Every drop gives the valve back."""
    from valve import ValveBusy
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(state="parking"))
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    assert a._start_token() == a._run_launch.start_id
    with pytest.raises(ValveBusy):
        a.valve.claim("calibration", "sweep")
    post("/api/cancel_start")
    assert a._run_launch is None
    a.valve.claim("calibration", "sweep").release()
    a.app_status.receive(_report(stiffness_profile="Uniform 100"))       # Keep current gives it back too
    post("/api/start", experiment="maze_gen", subject="M1")
    token = a._start_token()
    a.app_status.receive(_report(stiffness_profile="Uniform 100", answered=token, answer="keep"))
    assert _wait_for(lambda: a._pending is None and a._run_launch is None)
    a.valve.claim("calibration", "sweep").release()
    a.app_status.receive(_report(state="parking"))                      # and a re-check that refuses
    post("/api/start", experiment="maze_gen", subject="M1")
    a.params["maze_gen"].session_edits["smartpad.damping"] = 0.3       # changed under it (not from the page)
    a.app_status.receive(_report())
    assert _wait_for(lambda: a._pending is None and a._run_launch is None)
    a.valve.claim("calibration", "sweep").release()
    assert a.launched == []


def test_a_start_the_app_cannot_hear_is_not_left_waiting(app):
    """Review: an app that cannot hear the dashboard's line never shows the dialog, so a Start for other settings
    would wait forever with the valve claimed. It is declined at once, and a pending one once the app says so."""
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(park="elbow_neg", listening=False))
    with pytest.raises(RuntimeError, match="does not hear the dashboard"):
        post("/api/start", experiment="maze_gen", subject="M1")
    assert a.launched == [] and a._run_launch is None and a._pending is None
    a.app_status.receive(_report(park="elbow_neg"))
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    a.app_status.receive(_report(park="elbow_neg", listening=False))      # the listener went down meanwhile
    assert _wait_for(lambda: a._pending is None and a._run_launch is None)
    assert a.launched == []


def test_a_start_on_the_other_park_family_waits_for_use(app):
    """#39 x #26: the park is one of the settings the app holds. An app from before 2026-12 can still hold the
    elbow-negative park (Apple Pluck's): a maze task then waits for Use, which moves the arm across first."""
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(park="elbow_neg", task="Apple Pluck"))
    r = post("/api/start", experiment="maze_gen", subject="M1")
    assert r["pending"] and "park elbow_neg (needs elbow_pos)" in r["message"]
    token = a._start_token()
    assert ";park=elbow_pos;settle=skip;start=" in smartpad_sender.line(*a.smartpad_target(), start=token)
    a.app_status.receive(_report(answered=token, answer="use"))          # moved across, now holds elbow_pos
    assert _wait_for(lambda: a.launched == ["maze_gen"])
    assert a.state()["smartpad_app"]["park"] == "elbow_pos"


def test_the_app_holds_its_one_park_and_use_moves_nothing():
    """One park since 2026-12: Use never moves the arm, and Move to park after a run away from it goes via zero."""
    for gone in ("parkChanged", "nextTaskPark", "setPark", "parkAt()", "targetPark"):
        assert gone not in JAVA, gone
    use = JAVA[JAVA.index('getLogger().info("Using the dashboard\'s settings for " + task + ".");\n            boolean sessionChanged'):
               JAVA.index('answer_ = new String[] { start, "use" };')]
    assert "ptpDeg" not in use and "moveToStartupPose" not in use and "closeFri();" in use
    away = JAVA[JAVA.index('"Run " + runs_ + " ended with the arm away from park.'):JAVA.index("public void dispose()")]
    assert "moveToStartupPose();" in away and "mechanical zero" in away
    assert '\\"listening\\": %s' in JAVA and "hearsDashboard()" in JAVA
    assert JAVA.count("Arrays.equals(norm(c), choices_)") == 2        # the park counts in both comparisons

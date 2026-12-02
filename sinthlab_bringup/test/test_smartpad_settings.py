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
          "smartpad.nullspace_stiffness": 30.0}


def _java_array(name):
    body = re.search(name + r"\s*=\s*\{(.*?)\};", JAVA, re.S).group(1)
    body = re.sub(r"//[^\n]*", "", body)
    return re.findall(r'"([^"]*)"', body) or [float(x) for x in re.findall(r"-?\d+(?:\.\d+)?", body)]


def test_python_lists_equal_the_apps_choices():
    assert _java_array("send_periods_") == [str(v) for v in sp.SEND_PERIODS_MS]
    assert _java_array("client_names_") == sp.REMOTE_IPS
    assert _java_array("stiffness_profiles_") == list(sp.SMARTPAD_PROFILES)
    assert _java_array("damping_vals_") == sp.DAMPINGS
    assert _java_array("damping_options_") == sp.DAMPING_OPTIONS
    assert _java_array("ns_stiffness_vals_") == sp.NULLSPACE_STIFFNESSES
    assert _java_array("ns_stiffness_options_") == sp.NULLSPACE_OPTIONS
    rows = re.findall(r"\{\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+),\s*([\d.]+)\s*\}",
                      re.search(r"stiffness_vals_\s*=\s*\{(.*?)\n    \};", JAVA, re.S).group(1))
    assert [[float(v) for v in r] for r in rows] == list(sp.SMARTPAD_PROFILES.values())


def test_port_and_magic_match_the_app():
    assert f"SETTINGS_IN_PORT = {smartpad_sender.PORT};" in JAVA
    assert f'SETTINGS_MAGIC = "{smartpad_sender.MAGIC}";' in JAVA
    assert f"STATUS_PORT = {smartpad_sender.STATUS_PORT};" in JAVA


def test_the_apps_report_and_answers_are_what_the_dashboard_reads():
    for field in ("keep_alive", "state", "runs", "answered", "answer", "remote_ip", "send_period_ms",
                  "stiffness_profile", "damping", "nullspace_stiffness"):
        assert f'\\"{field}\\"' in JAVA, field
    for state in ("parking", "waiting", "asking", "running"):
        assert f'state_ = "{state}"' in JAVA, state
    for answer in ("use", "keep", "invalid"):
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
    assert sp.settings_problem(values) is None
    assert values["smartpad.stiffness_profile"] == exp.stiffness_profile
    for name, value in values.items():      # the dashboard's per-run check accepts them too
        assert live_params.check_value(name, value) is None


def test_settings_problem_names_the_bad_value():
    assert sp.settings_problem(VALUES) is None
    assert "damping" in sp.settings_problem({**VALUES, "smartpad.damping": 0.5})
    assert "remote_ip" in sp.settings_problem({**VALUES, "smartpad.remote_ip": "10.0.0.1"})
    assert "stiffness_profile" in sp.settings_problem({**VALUES, "smartpad.stiffness_profile": "Uniform 50"})
    assert "missing" in sp.settings_problem({k: v for k, v in VALUES.items() if k != "smartpad.damping"})
    assert live_params.check_value("smartpad.damping", 0.5)


def test_line_is_one_ascii_line_the_app_can_split():
    text = smartpad_sender.line("maze_gen", "Maze · generated; a=b", VALUES)
    assert text.isascii() and "\n" not in text
    head, *fields = text.split(";")
    assert head == smartpad_sender.MAGIC
    f = dict(x.split("=", 1) for x in fields)
    assert f == {"key": "maze_gen", "task": "Maze - generated- a-b", "period": "10", "ip": "172.31.1.148",
                 "profile": "Z lock 2500, X/Y 1000, rot 120", "damping": "0.7", "elbow": "30.0"}
    assert "start" not in text


def test_line_with_a_start_request_ends_with_its_id():
    text = smartpad_sender.line("maze_gen", "Maze", VALUES, start="ab12;x")
    assert text.endswith(";start=ab12-x")       # last, as the app's startOf() reads it either way
    assert smartpad_sender.line("maze_gen", "Maze", VALUES, start=None) == smartpad_sender.line("maze_gen", "Maze", VALUES)


def _report(**kw):
    """The app's report (LbrImpedanceControlServer.reportJson) holding VALUES (maze_gen's YAML), waiting for ROS."""
    r = {"app": "LbrImpedanceControlServer", "stiffness_profile": "Z lock 2500, X/Y 1000, rot 120",
         "stiffness": [1000.0, 1000.0, 2500.0, 120.0, 120.0, 120.0], "damping": 0.70, "nullspace_stiffness": 30.0,
         "nullspace_damping": 0.70, "send_period_ms": 10, "remote_ip": "172.31.1.148", "keep_alive": True,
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


@pytest.mark.parametrize("report, age, waiting, verdict, words", [
    (None, float("inf"), False, "launch", "as before"),            # no app running, or bind failed
    (_report(), 10.0, False, "launch", "as before"),               # an old report: the app has ended
    (_report(), 10.0, True, "declined", "stopped reporting"),      # ended while the Start waited (End app)
    ({**_report(), "keep_alive": None}, 0.5, False, "launch", "as before"),   # an older app
    (_report(), 0.5, False, "launch", "holds these"),
    (_report(stiffness_profile="Uniform 100"), 0.5, False, "wait", "Tap Use"),
    (_report(state="parking"), 0.5, False, "wait", "park"),
    (_report(state="running"), 0.5, False, "wait", "last run"),
    (_report(state="asking"), 0.5, True, "wait", "dialog"),
    (_report(stiffness_profile="Uniform 100", answered="tok", answer="keep"), 0.5, True, "declined", "Keep current"),
    (_report(stiffness_profile="Uniform 100", answered="tok", answer="invalid"), 0.5, True, "declined", "refused"),
    (_report(stiffness_profile="Uniform 100", answered="old", answer="keep"), 0.5, True, "wait", "Tap Use"),
    (_report(answered="tok", answer="use"), 0.5, True, "launch", "holds these"),
])
def test_start_gate(report, age, waiting, verdict, words):
    got, msg = smartpad_sender.start_gate(report, age, VALUES, "tok", waiting=waiting)
    assert got == verdict and words in msg


def test_app_status_keeps_the_latest_report():
    st = smartpad_sender.AppStatus(Mock(), port=0)
    assert st.latest() == (None, float("inf"))
    st.receive(_report(runs=3))
    report, age = st.latest()
    assert report["runs"] == 3 and 0 <= age < 1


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
    s._target, s._log, s._address, s._token = (lambda: target[0]), Mock(), rx.getsockname(), (lambda: None)
    s._sock, s._last_error, s.last_line = socket.socket(socket.AF_INET, socket.SOCK_DGRAM), None, None
    assert s.send_once() is None
    target[0] = ("apple_pluck", "Apple Pluck", {**VALUES, "smartpad.stiffness_profile": "Uniform 100"})
    sent = s.send_once()
    assert rx.recv(2048).decode() == sent and "profile=Uniform 100" in sent


def test_checklist_shows_the_tasks_values_as_the_app_names_them():
    rows = ex.BY_KEY["apple_pluck"].smartpad({**VALUES, "smartpad.damping": 0.2,
                                               "smartpad.nullspace_stiffness": 15.0})
    assert rows["Damping ratio (D0)"] == "0.2 (Light)"
    assert rows["Null-space (elbow) stiffness"] == "15 (Light)"
    assert rows["Remote IP address"] == "172.31.1.148 (this ROS computer)"
    assert ex.BY_KEY["apple_pluck"].smartpad()["Cartesian stiffness (K diagonal)"] == "Uniform 100"


@pytest.fixture
def app(tmp_path, monkeypatch):
    monkeypatch.setattr(server.ex, "DATA", tmp_path)
    monkeypatch.setattr(params, "RUNS_DIR", tmp_path / "runs")
    monkeypatch.setattr(server.install_check, "problem", lambda *_: None)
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
    post("/api/select", experiment="apple_pluck")
    key, label, values = a.smartpad_target()
    assert (key, values["smartpad.stiffness_profile"]) == ("apple_pluck", "Uniform 100")
    post("/api/subject", subject="M1")
    post("/api/params/maze_gen", name="smartpad.damping", value=0.3)       # a per-run edit is sent
    post("/api/start", experiment="maze_gen", subject="M1")
    post("/api/select", experiment="apple_pluck")           # another tab: the run's settings still go out
    key, _, values = a.smartpad_target()
    assert key == "maze_gen" and values["smartpad.damping"] == 0.3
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
    post("/api/select", experiment="apple_pluck")           # browsing while it waits: the request stays
    key, _, _ = a.smartpad_target()
    token = a._start_token()
    assert key == "maze_gen" and token
    assert smartpad_sender.line(*a.smartpad_target(), start=token).endswith(f"start={token}")
    with pytest.raises(RuntimeError, match="Cancel start"):
        post("/api/start", experiment="maze_gen", subject="M1")
    a.app_status.receive(_report(answered=token, answer="use", state="waiting"))     # Use tapped
    assert _wait_for(lambda: a.launched == ["maze_gen"])
    assert a.state()["pending_start"] is None and a._start_token() == token     # kept for the run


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
    a.bridge.status = lambda: {"experiment": "apple_pluck", "node": "terminal", "_rx": time.time()}
    a.app_status.receive(_report())                          # ready, but a run from a terminal started meanwhile
    assert _wait_for(lambda: any("outside the dashboard" in str(c) for c in a.runner.emit.call_args_list))
    assert a.launched == [] and a._pending is None


def test_a_pending_start_is_dropped_if_its_smartpad_settings_change(app):
    a, post = app
    post("/api/subject", subject="M1")
    a.app_status.receive(_report(state="parking"))
    assert post("/api/start", experiment="maze_gen", subject="M1")["pending"]
    post("/api/params/maze_gen", name="smartpad.damping", value=0.3)
    a.app_status.receive(_report())
    assert _wait_for(lambda: any("changed while it waited" in str(c) for c in a.runner.emit.call_args_list))
    assert a.launched == [] and a._pending is None

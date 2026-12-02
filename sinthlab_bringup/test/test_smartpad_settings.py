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


def test_sender_sends_the_target_and_skips_none():
    rx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    rx.bind(("127.0.0.1", 0))
    rx.settimeout(2.0)
    target = [None]
    s = smartpad_sender.SmartPadSender.__new__(smartpad_sender.SmartPadSender)   # no background thread
    s._target, s._log, s._address = (lambda: target[0]), Mock(), rx.getsockname()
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

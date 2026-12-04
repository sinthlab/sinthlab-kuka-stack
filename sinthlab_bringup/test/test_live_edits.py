"""Carry accepted live settings through the dashboard's next Start and server restart."""
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

import params
import server

REWARD = "reward_pulse.pulse_ms"
TASK = "free_move"


@pytest.fixture
def dashboard(tmp_path, monkeypatch):
    monkeypatch.setattr(server.ex, "DATA", tmp_path)
    monkeypatch.setattr(params, "RUNS_DIR", tmp_path / "runs")
    monkeypatch.setattr(server.install_check, "problem", lambda *_: None)
    monkeypatch.setattr(server.App, "_ticker", lambda *_: None)
    monkeypatch.setattr(server.App, "_live_ticker", lambda *_: None)
    monkeypatch.setattr(server.smartpad_sender, "SmartPadSender", Mock())   # nothing sent to the cabinet

    def create():
        bridge = SimpleNamespace(available=True, reason="", status=lambda: None, robot=lambda: {},
                                 set_params=Mock(return_value=(True, "accepted")))
        monkeypatch.setattr(server, "make_bridge", lambda *_: bridge)
        app = server.App(demo=False, robot_name="lbr")
        monkeypatch.setattr(app.runner, "clean_leftovers", lambda: None)
        monkeypatch.setattr(app.runner, "leftovers", lambda: [])

        def start(key, command, params_file):
            app.runner.experiment = key
            app.runner.params_file = params_file
            app.runner.state = "running"
            app.runner.proc = SimpleNamespace(poll=lambda: None)

        monkeypatch.setattr(app.runner, "start", start)
        post = server.make_handler(app)._post
        return app, lambda path, **body: post(None, path, body)

    return create


def finish(app):
    app.runner.proc = None
    app.runner.state = "idle"
    app._on_runner_state()


def start(post, subject="M1"):
    post("/api/start", experiment=TASK, subject=subject)


def test_accepted_live_edit_survives_stop_restart_and_monkey_switch(dashboard):
    app, post = dashboard()
    post("/api/subject", subject="M1")
    post("/api/profile/save", exp=TASK, values={"reward.pulse_ms": 420})
    start(post)
    post("/api/live", name=REWARD, value=350)
    app.bridge.set_params.assert_called_once_with(server.ex.BY_KEY[TASK], {REWARD: 350})
    finish(app)  # No status update or trial boundary after the accepted edit.

    row = next(r for r in app.params[TASK].describe() if r["name"] == REWARD)
    assert row["edited"] and row["saved_live"] and row["value"] == 350 and row["default"] == 420
    assert app.profile["values"]["reward.pulse_ms"] == 420
    assert REWARD not in app.params["n_choice"].edits

    app, post = dashboard()
    post("/api/subject", subject="M1")
    assert app.params[TASK].edits == {REWARD: 350}
    post("/api/subject", subject="M2")
    assert app.params[TASK].edits == {}
    post("/api/subject", subject="M1", clear_edits=True)
    start(post)
    config = yaml.safe_load(Path(app.runner.params_file).read_text())
    assert params.flatten(config["/**"]["ros__parameters"])[REWARD] == 350


@pytest.mark.parametrize("reset", ["row", "task", "profile"])
def test_clearing_a_live_override_is_persistent(dashboard, reset):
    app, post = dashboard()
    post("/api/subject", subject="M1")
    start(post)
    post("/api/live", name=REWARD, value=350)
    p = app.params[TASK]
    assert p.live_edits_path("M1").exists()
    if reset == "profile":
        post("/api/profile/save", exp=TASK, values={"reward.pulse_ms": 350})
    finish(app)
    if reset == "row":
        post(f"/api/params/{TASK}", name=REWARD, value=p.base()[REWARD])
    elif reset == "task":
        post(f"/api/params/{TASK}/reset")
    assert p.edits == {}
    assert not p.live_edits_path("M1").exists()


def test_rejection_keeps_the_last_accepted_value(dashboard):
    app, post = dashboard()
    post("/api/subject", subject="M1")
    start(post)
    post("/api/live", name=REWARD, value=350)
    app.bridge.set_params.return_value = (False, "edit refused")
    with pytest.raises(RuntimeError, match="edit refused"):
        post("/api/live", name=REWARD, value=400)

    app, post = dashboard()
    post("/api/subject", subject="M1")
    assert app.params[TASK].edits == {REWARD: 350}


def test_saved_values_are_checked_again_before_start(dashboard):
    app, _ = dashboard()
    path = app.params[TASK].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"reward_pulse.pulse_ms": 99999}')

    app, post = dashboard()
    post("/api/subject", subject="M1")
    with pytest.raises(ValueError, match="Review or reset the saved live edits"):
        start(post)
    assert not app.runner.running()
    post(f"/api/params/{TASK}/reset")
    start(post)


def test_a_saved_snatch_switch_is_dropped_with_a_warning_not_left_to_block_start(dashboard):
    """force_release.snatch, saved for a monkey before the snatch became the standard: dropped on load, with
    a warning, and Start goes ahead with the rest of the saved edits."""
    app, _ = dashboard()
    path = app.params[TASK].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"force_release.snatch": false, "force_release.snatch_after_sec": 0.8, "reward_pulse.pulse_ms": 350}')

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert app.params[TASK].live_edits == {"force_release.snatch_after_sec": 0.8, REWARD: 350}
    assert any("force_release.snatch " in text and kind == "warn" for text, kind in emitted)
    start(post)
    assert app.runner.running()


def test_a_dropped_setting_is_saved_away_so_the_warning_comes_once(dashboard):
    """The cleaned edits are written back at once; Apple Pluck's old dwell is retired too, Restricted Plane keeps it."""
    app, _ = dashboard()
    path = app.params[TASK].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"force_release.snatch": true, "reward_pulse.pulse_ms": 350}')
    dwell = "apple_pluck_impedance_control_displacement.force_release_shutdown_delay_sec"
    pluck = app.params["apple_pluck"].live_edits_path("M1")
    pluck.write_text('{"%s": 0.8}' % dwell)

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert sum(kind == "warn" and "Dropped" in text for text, kind in emitted) == 2
    assert "force_release.snatch" not in path.read_text() and REWARD in path.read_text()
    assert not pluck.exists()                                   # nothing left to save: the file goes

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert not any("Dropped" in text for text, _ in emitted)
    assert app.params[TASK].live_edits == {REWARD: 350}
    assert dwell in app.params["restricted_plane"].defaults    # not retired where it still exists

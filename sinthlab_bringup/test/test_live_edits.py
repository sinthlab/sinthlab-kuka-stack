"""Carry accepted live settings through the dashboard's next Start and server restart."""
import json
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import yaml


import params
import server

REWARD = "reward_pulse.pulse_ms"
TASK = "free_move"


@pytest.fixture
def dashboard(tmp_path, monkeypatch):
    monkeypatch.setattr(server.ex, "DATA", tmp_path)
    monkeypatch.setattr(params, "RUNS_DIR", tmp_path / "runs")
    monkeypatch.setattr(server.install_check, "problem", lambda *_: None)
    monkeypatch.setattr(server.install_check, "lbr_guard_problem", lambda: None)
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


# ---------------------------------------------------------------- N-Choice: p_min and p_max together
P_MIN, P_MAX = "n_choice.p_min", "n_choice.p_max"


def test_n_choice_range_is_checked_against_the_accepted_edit_before_the_next_trial(dashboard):
    """0.1-0.9 (the YAML), then p_max 0.2 and p_min 0.7 before the next trial: the second is refused before
    it reaches the node, and the monkey's saved edits keep the accepted p_max alone."""
    app, post = dashboard()
    post("/api/subject", subject="M1")
    post("/api/start", experiment="n_choice", subject="M1")
    p = app.params["n_choice"]
    assert (p.current()[P_MIN], p.current()[P_MAX]) == (0.1, 0.9)
    post("/api/live", name=P_MAX, value=0.2)
    with pytest.raises(ValueError, match=r"n_choice.p_min \(0.7\) must not exceed n_choice.p_max \(0.2\)"):
        post("/api/live", name=P_MIN, value=0.7)
    app.bridge.set_params.assert_called_once_with(server.ex.BY_KEY["n_choice"], {P_MAX: 0.2})
    assert json.loads(p.live_edits_path("M1").read_text()) == {P_MAX: 0.2}
    rows = {r["name"]: r for r in p.describe()}
    assert rows[P_MAX]["edited"] and rows[P_MAX]["saved_live"] and not rows[P_MIN]["edited"]
    post("/api/live", name=P_MIN, value=0.15)              # inside the new range: accepted and saved
    assert json.loads(p.live_edits_path("M1").read_text()) == {P_MAX: 0.2, P_MIN: 0.15}


def test_n_choice_range_is_checked_against_a_pending_change_the_dashboard_did_not_make(dashboard):
    """A run started in a terminal, p_max changed there: the node reports it pending; the dashboard checks
    p_min against it."""
    app, post = dashboard()
    status = {"experiment": "n_choice", "_rx": time.time(), "live": {P_MIN: 0.1, P_MAX: 0.9}, "pending": {P_MAX: 0.2}}
    app.bridge.status = lambda: status
    with pytest.raises(ValueError, match="must not exceed"):
        post("/api/live", name=P_MIN, value=0.7)
    app.bridge.set_params.assert_not_called()


def test_a_saved_inverted_n_choice_range_is_reported_and_refused_until_fixed(dashboard):
    """Edits saved before the check existed: a warning when the monkey is chosen, Start refused with the
    reason, and either value edited back into range (or a reset) lets it start."""
    app, _ = dashboard()
    path = app.params["n_choice"].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text(json.dumps({P_MAX: 0.2, P_MIN: 0.7}))

    app, post = dashboard()
    post("/api/subject", subject="M1")
    warnings = [line["text"] for line in app.runner.lines if line["level"] == "warn"]
    assert any("saved live edits for N-Choice cannot be used" in w and "must not exceed" in w for w in warnings)
    with pytest.raises(ValueError, match="Not starting: n_choice.p_min .* must not exceed .*Review or reset"):
        post("/api/start", experiment="n_choice", subject="M1")
    assert not app.runner.running()
    with pytest.raises(ValueError, match="must not exceed"):   # editing into another inverted pair: refused
        post("/api/params/n_choice", name=P_MIN, value=0.5)
    post("/api/params/n_choice", name=P_MIN, value=0.1)
    assert json.loads(path.read_text()) == {P_MAX: 0.2}       # p_min back to the YAML's: no longer an edit
    post("/api/start", experiment="n_choice", subject="M1")
    assert app.runner.running()
    config = yaml.safe_load(Path(app.runner.params_file).read_text())
    flat = params.flatten(config["/**"]["ros__parameters"])
    assert (flat[P_MIN], flat[P_MAX]) == (0.1, 0.2)


def test_a_live_edit_is_not_checked_against_the_dashboards_per_run_values(dashboard):
    """A run started in a terminal with 7 cm rails while the dashboard's next-run settings say 2 cm: an end
    tolerance of 2.5 cm fits the running node and goes to it. The per-run partner is the node gate's to check."""
    app, post = dashboard()
    p = app.params["n_choice"]
    p.session_edits["free_move.ray_length_m"] = 0.02          # the next run's, not the running node's
    assert server.ex.live_params.check_value("n_choice.end_tol_m", 0.025, p.current()) is not None
    status = {"experiment": "n_choice", "_rx": time.time(), "live": {"n_choice.end_tol_m": 0.015}, "pending": {}}
    app.bridge.status = lambda: status
    post("/api/live", name="n_choice.end_tol_m", value=0.025)
    app.bridge.set_params.assert_called_once_with(server.ex.BY_KEY["n_choice"], {"n_choice.end_tol_m": 0.025})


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


def test_a_saved_wrong_time_out_is_carried_over_to_its_new_name(dashboard):
    """centre_out.wrong_timeout_sec, saved for a monkey before it became wrong_timeout_sec (one time-out for every
    choice task): carried over on load with one line in the log, saved under the new name, and Start goes ahead
    with it. The line does not come back on the next select."""
    app, _ = dashboard()
    path = app.params["move_horizontal"].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"centre_out.wrong_timeout_sec": 3.0, "reward_pulse.pulse_ms": 350}')

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert app.params["move_horizontal"].live_edits == {"wrong_timeout_sec": 3.0, REWARD: 350}
    lines = [(text, kind) for text, kind in emitted if "wrong_timeout_sec" in text]
    assert len(lines) == 1 and lines[0][1] == "gui" and "3.0" in lines[0][0]
    assert not [text for text, kind in emitted if kind in ("warn", "err")]
    assert json.loads(path.read_text()) == {"wrong_timeout_sec": 3.0, REWARD: 350}

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert not [text for text, _ in emitted if "wrong_timeout_sec" in text]
    assert app.params["move_horizontal"].live_edits == {"wrong_timeout_sec": 3.0, REWARD: 350}
    post("/api/start", experiment="move_horizontal", subject="M1")
    assert app.runner.running()


def test_a_value_already_under_the_new_name_wins():
    assert params.renamed({"centre_out.wrong_timeout_sec": 3.0}) == {"wrong_timeout_sec": 3.0}
    assert params.renamed({"centre_out.wrong_timeout_sec": 3.0, "wrong_timeout_sec": 1.0}) == {"wrong_timeout_sec": 1.0}
    assert params.renamed({"x": 1}) == {"x": 1}


def test_a_saved_rail_quarter_is_dropped_with_a_warning_pointing_at_the_shared_map(dashboard):
    """centre_out.quarter_* and ring_cue.quarters, from before the ring's arcs (helpers/ring_map.py): dropped on load
    with a warning that names the new setting, and Start goes ahead."""
    app, _ = dashboard()
    path = app.params["move_vertical"].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"centre_out.quarter_up": 2, "ring_cue.quarters": [0, 2], "reward_pulse.pulse_ms": 350}')

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert app.params["move_vertical"].live_edits == {REWARD: 350}
    assert any("centre_out.quarter_up" in text and "ring_cue.led0_deg" in text and kind == "warn"
               for text, kind in emitted)
    assert any("ring_cue.quarters" in text and "ring_cue.lit" in text and kind == "warn" for text, kind in emitted)
    post("/api/start", experiment="move_vertical", subject="M1")
    assert app.runner.running()


def test_a_saved_reward_switch_is_dropped_with_a_warning(dashboard):
    """reward_pulse.enabled, saved for a monkey before every success always paid (false for a no-juice day, say):
    dropped on load with a warning, so nobody is surprised that he is paid, and Start goes ahead with the reward
    on and the other saved edits kept."""
    app, _ = dashboard()
    path = app.params[TASK].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"reward_pulse.enabled": false, "reward_pulse.pulse_ms": 350}')

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert "reward_pulse.enabled" not in app.params[TASK].defaults
    assert app.params[TASK].live_edits == {REWARD: 350}
    warnings = [text for text, kind in emitted if kind == "warn"]
    assert len(warnings) == 1 and "reward_pulse.enabled" in warnings[0] and "only Stop prevents a reward" in warnings[0]
    assert "reward_pulse.enabled" not in path.read_text()             # saved away: the warning comes once
    start(post)
    assert app.runner.running()


def test_a_dropped_setting_is_saved_away_so_the_warning_comes_once(dashboard):
    """The cleaned edits are written back at once, and a file left with nothing in it goes."""
    app, _ = dashboard()
    path = app.params[TASK].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"force_release.snatch": true, "reward_pulse.pulse_ms": 350}')
    other = app.params["reach_map"].live_edits_path("M1")
    other.write_text('{"force_release.snatch": false}')

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert sum(kind == "warn" and "Dropped" in text for text, kind in emitted) == 2
    assert "force_release.snatch" not in path.read_text() and REWARD in path.read_text()
    assert not other.exists()                                   # nothing left to save: the file goes

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert not any("Dropped" in text for text, _ in emitted)
    assert app.params[TASK].live_edits == {REWARD: 350}


def test_a_saved_non_standard_cue_colour_is_discarded_not_left_to_block_start(dashboard):
    """A dimmer white reward saved for a monkey before the cues were fixed: the row is hidden and the value
    would be refused, so it is dropped on load, with a warning, and Start goes ahead."""
    app, _ = dashboard()
    path = app.params[TASK].live_edits_path("M1")
    path.parent.mkdir(parents=True)
    path.write_text('{"ring_cue.colours.reward": [0, 0, 0, 120], "reward_pulse.pulse_ms": 350}')

    app, post = dashboard()
    emitted = []
    app.runner.emit = lambda text, kind="gui": emitted.append((text, kind))
    post("/api/subject", subject="M1")
    assert app.params[TASK].live_edits == {REWARD: 350}
    assert any("ring_cue.colours.reward" in text and kind == "warn" for text, kind in emitted)
    start(post)
    assert app.runner.running()

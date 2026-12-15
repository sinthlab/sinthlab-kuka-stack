"""The standalone tare calibration: the store (helpers/tare_store.py), what the dashboard shows and refuses
(experiment_ctrl_gui/tare.py, server.App.calibrate), the orchestrator's choice at Start and its save, and the
admittance using a saved one. No ROS.

    python3 -m pytest sinthlab_bringup/test/test_tare_store.py
"""
import json
import time
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest


import testkit as kit
from sinthlab_bringup.helpers import tare_store as ts
from sinthlab_bringup.helpers.stiffness_profiles import park_of

HORIZ = [1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 118.5]     # the maze start
VERT = [1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 118.5]      # 5 cm lower
ZLOCK = "Z lock 2500, X/Y 1000, rot 120"
CAL = {"ok": True, "tare_n": [0.4, -1.2, 4.8], "spread_n": 0.2, "rest_offset_mm": [0.3, -1.1, 1.9], "n": 300,
       "invalid": 0, "max_gap_s": 0.01, "why": ""}
NOW = 1_800_000_000.0


def saved(data, pose=HORIZ, profile=ZLOCK, age_h=0.5, tool="SinthLabIiwa7EE", name=None, start_id=None, key="move_horizontal"):
    rec = ts.make_record(CAL, experiment=key, start_pose_deg=pose, stiffness_profile=profile, park="elbow_pos",
                         smartpad={"stiffness_profile": profile, "tool": tool},
                         settings={"hold_sec": 4.0, "settle_sec": 1.0, "steady_n": 1.5}, start_id=start_id,
                         created=NOW - age_h * 3600)
    return ts.save(rec, ts.folder(data) / (name or f"cal_{age_h}_{profile[:4]}_{pose[1]}"))


# ---------------------------------------------------------------- the store
def test_saved_record_round_trips_and_the_newest_fitting_one_is_chosen(tmp_path):
    saved(tmp_path, age_h=3.0, name="older")
    saved(tmp_path, age_h=1.0, name="newer")
    saved(tmp_path, age_h=0.1, pose=VERT, name="other_pose")
    recs = ts.load_all(tmp_path)
    assert [r["id"] for r in recs] == ["other_pose", "newer", "older"]          # newest first
    rec, why = ts.choose(recs, HORIZ, ZLOCK, 4.0, now=NOW)
    assert rec["id"] == "newer" and why == ""
    assert rec["tare_n"] == CAL["tare_n"] and rec["rest_offset_mm"] == CAL["rest_offset_mm"]
    assert rec["park"] == "elbow_pos" and rec["tool"] == "SinthLabIiwa7EE"
    # the pose within POSE_TOL_DEG on every joint is the same pose; farther is not
    assert ts.choose(recs, [v + 0.15 for v in HORIZ], ZLOCK, 4.0, now=NOW)[0]["id"] == "newer"
    rec, why = ts.choose(recs, [v + 0.5 for v in HORIZ], ZLOCK, 4.0, now=NOW)
    assert rec is None and "no tare calibration for this start pose" in why


def test_a_calibration_belongs_to_its_profile_and_tool():
    rec = ts.make_record(CAL, experiment="move_horizontal", start_pose_deg=HORIZ, stiffness_profile=ZLOCK, park=None,
                         smartpad={"tool": "A"}, settings={}, start_id=None, created=NOW)
    assert ts.mismatch(rec, HORIZ, ZLOCK) is None
    assert "Uniform 1000" in ts.mismatch(rec, HORIZ, "Uniform 1000")    # the sag is the error over the stiffness
    assert "tool" in ts.mismatch(rec, HORIZ, ZLOCK, tool="B")
    assert ts.mismatch(rec, HORIZ, ZLOCK, tool=None) is None             # unknown tool: not compared
    assert "another start pose" in ts.mismatch(rec, VERT, ZLOCK)


def test_a_stale_calibration_is_refused_with_its_age(tmp_path):
    saved(tmp_path, age_h=5.0)
    rec, why = ts.choose(ts.load_all(tmp_path), HORIZ, ZLOCK, 4.0, now=NOW)
    assert rec is None and "5.0 h old" in why and "max_age_h 4 h" in why
    assert ts.choose(ts.load_all(tmp_path), HORIZ, ZLOCK, 6.0, now=NOW)[0] is not None


def test_only_a_passing_calibration_is_saved_and_broken_files_are_skipped(tmp_path):
    with pytest.raises(ValueError):
        ts.make_record({**CAL, "ok": False, "why": "touched"}, experiment="x", start_pose_deg=HORIZ,
                       stiffness_profile=ZLOCK, park=None, smartpad=None, settings={}, start_id=None)
    saved(tmp_path, name="good", start_id="abc123")
    bad = ts.folder(tmp_path) / "bad"
    bad.mkdir()
    (bad / ts.RECORD).write_text("{not json")
    short = ts.folder(tmp_path) / "short"
    short.mkdir()
    (short / ts.RECORD).write_text(json.dumps({"created": 1, "start_pose_deg": [0] * 6, "tare_n": [0, 0, 0]}))
    assert [r["id"] for r in ts.load_all(tmp_path)] == ["good"]
    assert ts.by_start_id(ts.load_all(tmp_path), "abc123")["id"] == "good"
    assert ts.by_start_id(ts.load_all(tmp_path), "") is None
    assert ts.load_all(tmp_path / "nowhere") == []


def test_helpers():
    assert ts.age_text(30) == "30 s" and ts.age_text(14 * 60) == "14 min" and ts.age_text(3.2 * 3600) == "3.2 h"
    assert ts.source_of(" Saved ") == "saved"
    with pytest.raises(ValueError):
        ts.source_of("always")
    rec = {"id": "x", "created": NOW - 600, "tare_n": [1, 2, 3]}
    assert ts.used(rec, now=NOW)["age_min"] == 10.0 and ts.used(rec, now=NOW)["source"] == "saved"


# ---------------------------------------------------------------- the scope, from the real YAMLs
def _task_values():
    import experiments as ex
    import params
    return {e.key: params.ExperimentParams(e).current() for e in ex.EXPERIMENTS}


def test_three_calibrations_cover_every_free_move_task_and_all_park_elbow_positive():
    """The physics claim in tare_store's doc: the tasks with a tare calibration share two start poses and two
    profiles, three keys in all, and every one parks at the elbow-positive park. A new task with a new start
    pose needs its own Calibrate; update the doc (and the PR's rig check) when this changes."""
    import tare
    vals = {k: v for k, v in _task_values().items() if tare.applies(v)}
    keys = {(tuple(v["move_to_start.target_joint_position"]), v["smartpad.stiffness_profile"]) for v in vals.values()}
    assert keys == {(tuple(HORIZ), ZLOCK), (tuple(VERT), ZLOCK), (tuple(HORIZ), "Uniform 1000")}
    assert {park_of(v["move_to_park.target_joint_position"]) for v in vals.values()} == {"elbow_pos"}
    assert all(v["tare_calibration.source"] == "saved" and v["tare_calibration.max_age_h"] == 12.0 for v in vals.values())
    # every dashboard task takes part (the archived tasks had their own tare)
    assert set(vals) == set(_task_values())


@pytest.mark.tare_check
def test_start_needs_a_saved_calibration_unless_told_otherwise(tmp_path):
    import tare
    vals = _task_values()
    v = vals["move_horizontal"]
    why = tare.start_problem(v, [], now=NOW)
    assert why.startswith("no tare calibration for this start pose under Z lock") and "press Calibrate" in why
    saved(tmp_path)
    assert tare.start_problem(v, ts.load_all(tmp_path), now=NOW) is None
    assert tare.start_problem({**v, "tare_calibration.source": "saved_or_here"}, [], now=NOW) is None
    assert tare.start_problem({**v, "tare_calibration.source": "here"}, [], now=NOW) is None
    assert tare.start_problem({**v, "tare_calibration.enabled": False}, [], now=NOW) is None
    # Free Move runs the maze start under another profile: the Cued Reaches calibration does not serve it
    assert "under Uniform 1000" in tare.start_problem(vals["free_move"], ts.load_all(tmp_path), now=NOW)


def test_the_dashboard_shows_age_and_the_tasks_that_share_it(tmp_path):
    import tare
    vals = _task_values()
    saved(tmp_path, age_h=0.25)
    st = tare.status("move_horizontal", vals["move_horizontal"], ts.load_all(tmp_path), vals, now=NOW)
    assert st["valid"] and st["record"]["age"] == "15 min" and st["record"]["by"] == "Cued Reaches · Horizontal"
    assert st["record"]["ago"] == "15 min ago"
    assert set(st["shared_with"]) == {"Color Rule", "Maze"}
    stale = tare.status("move_horizontal", vals["move_horizontal"], ts.load_all(tmp_path), vals, now=NOW + 13 * 3600)
    assert not stale["valid"] and stale["record"]["age"] == "13.2 h" and "max_age_h 12 h" in stale["why"]
    # a calibration from room set-up lasts the work day
    assert tare.status("move_horizontal", vals["move_horizontal"], ts.load_all(tmp_path), vals,
                       now=NOW + 11 * 3600)["valid"]
    none = tare.status("move_vertical", vals["move_vertical"], ts.load_all(tmp_path), vals, now=NOW)
    assert not none["valid"] and none["record"] is None and "Reach Map" in none["shared_with"]
    no_tare = {k: v for k, v in vals["move_horizontal"].items() if not k.startswith("tare_calibration.")}
    assert tare.status("move_horizontal", no_tare, [], vals) == {"applies": False}
    assert tare.start_problem(no_tare, [], now=NOW) is None


# ---------------------------------------------------------------- the orchestrator
def _node(monkeypatch, tmp_path, **over):
    import test_trial_guards as tg
    cls = tg._free_move_node_class(monkeypatch)
    monkeypatch.setenv("SINTHLAB_DATA_DIR", str(tmp_path))
    node = kit.node_of(cls)
    node._stopping = node._calibrating = node._cal_only = node._lost = False
    node._cal_rec = None
    node.experiment = "move_horizontal"
    params = {"tare_calibration.enabled": True, "tare_calibration.source": "saved", "tare_calibration.max_age_h": 4.0,
              "tare_calibration.hold_sec": 4.0, "tare_calibration.settle_sec": 1.0, "tare_calibration.steady_n": 1.5,
              "tare_calibration.wait_for_resume": True, "free_move.tare_max_n": 10.0,
              "move_to_start.target_joint_position": HORIZ, "smartpad.stiffness_profile": ZLOCK,
              "move_to_park.target_joint_position": [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7], "start_id": "s1"}
    params.update(over)
    node.has_parameter = lambda n: n in params
    node.get_parameter = lambda n: SimpleNamespace(value=params[n])
    node.control.smartpad.return_value.snapshot.return_value = {"received": True, "settings": {"tool": "SinthLabIiwa7EE"}}
    node.control.smartpad.return_value.stiffness_problem.return_value = None
    for name in ("_first_step", "_calibration_on", "_start_calibration", "_next_trial", "_calibration_parked",
                 "_save_standalone"):
        setattr(node, name, getattr(cls, name).__get__(node))
    return node


def test_a_run_with_a_saved_calibration_uses_it_and_records_which(monkeypatch, tmp_path):
    rec = json.loads(saved(tmp_path, age_h=0.0, name="cal-1").read_text())
    rec["created"] = time.time() - 120
    (ts.folder(tmp_path) / "cal-1" / ts.RECORD).write_text(json.dumps(rec))
    node = _node(monkeypatch, tmp_path)
    assert node._first_step() == node._next_trial
    node.admittance.use_calibration.assert_called_once_with(CAL["tare_n"], CAL["rest_offset_mm"])
    used = node.recorder.add_to_experiment_start.call_args.kwargs["tare_calibration"]
    assert used["source"] == "saved" and used["id"] == "cal-1" and node._cal_rec["ok"] and node._cal_rec["id"] == "cal-1"
    node.control.hold.assert_not_called()


def test_without_one_saved_refuses_before_the_first_move_and_saved_or_here_calibrates(monkeypatch, tmp_path):
    node = _node(monkeypatch, tmp_path)
    assert node._first_step() == node._next_trial
    node.control.hold.assert_called_once()
    assert "Calibrate first" in node.control.hold.call_args.args[0]
    node.admittance.use_calibration.assert_not_called()
    node = _node(monkeypatch, tmp_path, **{"tare_calibration.source": "saved_or_here"})
    assert node._first_step() == node._start_calibration
    node.control.hold.assert_not_called()
    node = _node(monkeypatch, tmp_path, **{"tare_calibration.source": "here"})
    saved(tmp_path, age_h=0.0)
    assert node._first_step() == node._start_calibration                     # here: always in this run
    node = _node(monkeypatch, tmp_path, **{"tare_calibration.enabled": False})
    assert node._first_step() == node._next_trial
    assert node.recorder.add_to_experiment_start.call_args.kwargs == {"tare_calibration": {"source": "off"}}


def test_calibration_only_saves_parks_and_ends(monkeypatch, tmp_path):
    node = _node(monkeypatch, tmp_path)
    node._cal_only = True
    assert node._first_step() == node._start_calibration
    node.recorder.run_dir = str(ts.folder(tmp_path) / "20261204_calibration_move-horizontal_140000")
    node._cal_rec = dict(CAL)
    node._calibration_parked()
    assert node.control.end_run.call_args.args[0] == "tare_saved"
    node.control.pause_at_park.assert_not_called()
    node.control.begin_trial.assert_not_called()                             # no trial follows
    rec = ts.load_all(tmp_path)[0]
    assert rec["id"] == "20261204_calibration_move-horizontal_140000" and rec["start_id"] == "s1"
    assert rec["tare_n"] == CAL["tare_n"] and rec["stiffness_profile"] == ZLOCK and rec["park"] == "elbow_pos"
    assert rec["settings"]["tare_max_n"] == 10.0


def test_calibration_only_is_not_saved_when_the_cabinet_runs_another_profile(monkeypatch, tmp_path):
    node = _node(monkeypatch, tmp_path)
    node._cal_only = True
    node.control.smartpad.return_value.stiffness_problem.return_value = "reported stiffness [1000, ...]"
    node.recorder.run_dir = str(ts.folder(tmp_path) / "x")
    node._cal_rec = dict(CAL)
    node._calibration_parked()
    assert node.control.end_run.call_args.args[0] == "tare_not_saved"
    assert ts.load_all(tmp_path) == []


def test_a_failed_calibration_only_pauses_for_a_retry_as_in_a_run(monkeypatch, tmp_path):
    node = _node(monkeypatch, tmp_path)
    node._cal_only = True
    node._cal_rec = {**CAL, "ok": False, "why": "the reading moved."}
    node._calibration_parked()
    assert node.control.pause_at_park.call_args.args[0] == "calibration_failed"
    assert node.control.begin_trial.call_args.args[0] == node._start_calibration
    node.control.end_run.assert_not_called()


# ---------------------------------------------------------------- the admittance
def test_the_admittance_uses_a_saved_tare_and_sag_as_its_own(monkeypatch):
    from test_force_validity import admittance
    adm = admittance(monkeypatch, SimpleNamespace(t=0.0))
    adm.use_calibration([0.4, -1.2, 4.8], [0.3, -1.1, 1.9])
    assert adm.calibrated() and np.allclose(adm._tare, [0.4, -1.2, 4.8])
    assert np.allclose(adm._rest_offset, [0.0003, -0.0011, 0.0019])
    with pytest.raises(ValueError):
        adm.use_calibration([float("nan"), 0, 0], [0, 0, 0])


# ---------------------------------------------------------------- the dashboard
@pytest.mark.tare_check
def test_calibrate_launches_the_task_alone_and_start_then_goes_ahead(dash, monkeypatch):
    import server
    import test_launch_identity as tli
    app = dash
    with pytest.raises(ValueError, match="press Calibrate"):
        tli.go(app, key="move_horizontal")
    assert app.launched == []
    app.post("/api/tare/calibrate", experiment="move_horizontal")
    cmd = app.launched[-1]
    assert "tare_calibration_only:=true" in cmd and "subject:=calibration" in cmd
    assert app.subject == "M1"                                     # the monkey on the dashboard is unchanged
    # the orchestrator saves the calibration and holds at park: the dashboard ends the launch
    path = saved(server.ex.DATA, age_h=0.0, name="20261204_calibration_move-horizontal_1", start_id=tli.start_id_of(cmd))
    rec = json.loads(path.read_text())
    rec["created"] = time.time()
    path.write_text(json.dumps(rec))
    stop = Mock()
    monkeypatch.setattr(app.runner, "stop", stop)
    app._on_status({"held": True, "phase": "tare_saved", "experiment": "move_horizontal"})
    stop.assert_called_once()
    tli.finish(app)
    assert any("Tare calibration saved" in e["text"] for e in app.runner.lines)
    assert app.tare_status("move_horizontal")["valid"]
    assert app.tare_status("colour_rule")["valid"]                 # same start pose and profile
    assert not app.tare_status("free_move")["valid"]               # same pose, another profile
    tli.go(app, key="move_horizontal")
    assert "tare_calibration_only:=true" not in app.launched[-1] and "subject:=M1" in app.launched[-1]


def test_calibrate_refuses_a_task_without_the_calibration(dash, monkeypatch):
    import tare
    monkeypatch.setattr(tare, "applies", lambda values: False)        # every shipped task has it today
    with pytest.raises(ValueError, match="no tare calibration"):
        dash.post("/api/tare/calibrate", experiment="move_horizontal")


# ---------------------------------------------------------------- Calibrate all
def test_calibrate_all_groups_the_tasks_by_start_pose_and_profile():
    import tare
    vals = _task_values()
    gs = tare.groups(vals, selected="move_vertical")
    assert [(g["pose"], g["profile"]) for g in gs] == [(VERT, ZLOCK), (HORIZ, ZLOCK), (HORIZ, "Uniform 1000")]
    assert gs[0]["key"] == "move_vertical"                         # the selected task measures its own group
    assert gs[1]["key"] == "move_horizontal" and gs[2]["key"] == "free_move"   # else Cued Reaches, else the first
    assert "Color Rule" in gs[1]["labels"] and "Foraging" in gs[0]["labels"]
    assert sum(len(g["labels"]) for g in gs) == len([v for v in vals.values() if tare.applies(v)])
    # Free Move selected: its group first, then the Z lock ones
    assert [g["profile"] for g in tare.groups(vals, selected="free_move")] == ["Uniform 1000", ZLOCK, ZLOCK]
    # a task that calibrates at its own Start, or not at all, needs nothing from Calibrate all
    vals["free_move"] = {**vals["free_move"], "tare_calibration.source": "here"}
    vals["move_vertical"] = {**vals["move_vertical"], "tare_calibration.enabled": False}
    gs = tare.groups(vals)
    assert len(gs) == 2 and "Cued Reaches · Vertical" not in gs[0]["labels"] + gs[1]["labels"]


def test_calibrate_all_skips_a_start_pose_measured_in_the_last_half_hour(tmp_path):
    import tare
    vals = _task_values()
    saved(tmp_path, pose=VERT, age_h=10 / 60, name="fresh")
    saved(tmp_path, pose=HORIZ, age_h=40 / 60, name="valid_but_older")
    todo = tare.plan(vals, ts.load_all(tmp_path), now=NOW)
    assert [(g["pose"], g["profile"]) for g in todo] == [(HORIZ, ZLOCK), (HORIZ, "Uniform 1000")]


def _save_for(app, launch):
    """What the orchestrator does in a calibration launch: save a record with the launch's Start id, at the
    launched task's start pose and profile, then report it saved and held at park."""
    import server
    v = app.params[launch.key].current()
    rec = ts.make_record(CAL, experiment=launch.key, start_pose_deg=v[server.ex.START_POSE],
                         stiffness_profile=v["smartpad.stiffness_profile"], park="elbow_pos", smartpad=None,
                         settings={}, start_id=launch.start_id)
    ts.save(rec, ts.folder(server.ex.DATA) / f"20261204_calibration_{launch.key}_{launch.start_id}")


def test_calibrate_all_runs_one_launch_per_start_pose_in_turn(dash, monkeypatch):
    import test_launch_identity as tli
    app = dash
    app.selected = "colour_rule"
    monkeypatch.setattr(app.runner, "stop", Mock())
    assert len(app.tare_status("colour_rule")["all"]) == 3
    app.post("/api/tare/calibrate_all")
    measured = []
    for n in range(3):
        tli.wait_until(lambda: len(app.launched) == n + 1)
        assert "tare_calibration_only:=true" in app.launched[-1]
        launch = app._run_launch
        measured.append(launch.key)
        _save_for(app, launch)
        app._on_status({"held": True, "phase": "tare_saved", "experiment": launch.key})
        tli.finish(app)
    assert measured == ["colour_rule", "move_vertical", "free_move"]
    assert app.tare_all is None and any("Calibrate all done" in e["text"] for e in app.runner.lines)
    for key in ("move_horizontal", "maze_gen", "n_choice", "reach_map", "free_move"):
        assert app.tare_status(key)["valid"], key
    assert app.tare_status("move_horizontal")["all"] == []
    msg = app.post("/api/tare/calibrate_all")["message"]                # nothing left to measure
    assert "nothing to measure" in msg and len(app.launched) == 3


def test_calibrate_all_ends_at_a_launch_that_saved_nothing_and_at_stop(dash, monkeypatch):
    import test_launch_identity as tli
    app = dash
    app.selected = "move_horizontal"
    monkeypatch.setattr(app.runner, "stop", Mock())
    app.post("/api/tare/calibrate_all")
    tli.finish(app)                                                     # ended without saving
    assert app.tare_all is None and len(app.launched) == 1
    assert any("Calibrate all stopped: 3 of 3" in e["text"] for e in app.runner.lines)
    # a second press resumes; Stop during it ends the sequence too
    app.post("/api/tare/calibrate_all")
    _save_for(app, app._run_launch)
    monkeypatch.setattr(app.bridge, "stop", Mock(return_value=(True, "stopping")), raising=False)
    app.post("/api/stop")
    assert app.tare_all is None
    tli.finish(app)
    time.sleep(0.05)
    assert len(app.launched) == 2                                       # no next launch after Stop
    with pytest.raises(RuntimeError, match="already under way"):
        app.tare_all = {"todo": [], "done": [], "total": 0}
        app.calibrate_all()



def test_stop_between_two_calibrate_all_launches_ends_it_without_an_error(dash):
    """The rig answered "nothing is running" to a Stop pressed after one launch ended and before the next began."""
    app = dash
    app.tare_all = {"todo": [{"key": "free_move"}], "done": ["colour_rule"], "total": 2}
    assert not app.runner.running() and not app._pending
    out = app.post("/api/stop")
    assert out["ok"] and "Calibrate all ended" in out["message"] and app.tare_all is None
    with pytest.raises(RuntimeError, match="nothing is running"):       # a second Stop has nothing to end
        app.stop()

def _app_report(app, key, **kw):
    """The kept-alive SmartPad app's report, holding `key`'s settings and park, waiting for ROS (#26)."""
    import smartpad_sender
    v = app.params[key].current()
    r = {"stiffness_profile": v["smartpad.stiffness_profile"], "damping": v["smartpad.damping"],
         "nullspace_stiffness": v["smartpad.nullspace_stiffness"], "send_period_ms": v["smartpad.send_period_ms"],
         "remote_ip": v["smartpad.remote_ip"], "park": "elbow_pos", "keep_alive": True, "listening": True,
         "state": "waiting", "runs": 1, "answered": "", "answer": ""}
    r.update(kw)
    assert kw or smartpad_sender.settings_difference(r, {k: v[k] for k in server_settings()}) == []
    return r


def server_settings():
    import server
    return server.stiffness_profiles.SETTINGS


def test_calibrate_all_with_the_app_kept_alive_asks_once_for_the_other_profile(dash, monkeypatch):
    """#26 x #41: the app stays alive across Calibrate all's launches. The Z-lock launches start at once; the
    Free Move one (Uniform 1000) waits for Use on the SmartPad, then starts by itself. All are elbow-positive."""
    import server
    import test_launch_identity as tli
    monkeypatch.setattr(server, "PENDING_POLL_SEC", 0.01)
    app = dash
    app.selected = "colour_rule"
    monkeypatch.setattr(app.runner, "stop", Mock())
    app.app_status.receive(_app_report(app, "colour_rule"))
    app.post("/api/tare/calibrate_all")
    for n in range(2):                                                  # colour_rule, move_vertical: Z lock
        tli.wait_until(lambda: len(app.launched) == n + 1)
        launch = app._run_launch
        _save_for(app, launch)
        app._on_status({"held": True, "phase": "tare_saved", "experiment": launch.key})
        tli.finish(app)
    tli.wait_until(lambda: app._pending is not None)                    # free_move: the app holds the Z lock
    assert len(app.launched) == 2 and app._pending["key"] == "free_move" and "Tap Use" in app._pending["message"]
    assert app.tare_all is not None
    app.post("/api/subject", subject="M2")                             # a calibration has no monkey: allowed
    token = app._start_token()
    app.app_status.receive(_app_report(app, "free_move", answered=token, answer="use"))   # Use: nothing moves
    tli.wait_until(lambda: len(app.launched) == 3)
    launch = app._run_launch
    assert launch.key == "free_move" and "tare_calibration_only:=true" in app.launched[-1]
    _save_for(app, launch)
    app._on_status({"held": True, "phase": "tare_saved", "experiment": launch.key})
    tli.finish(app)
    assert app.tare_all is None and any("Calibrate all done" in e["text"] for e in app.runner.lines)


@pytest.mark.parametrize("drop", ["keep", "cancel"])
def test_calibrate_all_ends_when_a_launch_waiting_for_the_app_is_dropped(dash, monkeypatch, drop):
    """No launch ends when one is dropped while it waits for the SmartPad app, so the sequence must end there,
    not wait forever with nothing running."""
    import server
    import test_launch_identity as tli
    monkeypatch.setattr(server, "PENDING_POLL_SEC", 0.01)
    app = dash
    app.selected = "free_move"
    app.app_status.receive(_app_report(app, "colour_rule"))            # the app holds the Z lock
    app.post("/api/tare/calibrate_all")
    tli.wait_until(lambda: app._pending is not None)
    if drop == "keep":
        token = app._start_token()
        app.app_status.receive(_app_report(app, "colour_rule", answered=token, answer="keep"))
        tli.wait_until(lambda: app.tare_all is None)
        why = "its launch was not started"
    else:
        app.post("/api/cancel_start")
        why = "its launch was cancelled"
    assert app.tare_all is None and app._pending is None and app._run_launch is None and app.launched == []
    assert any(f"Calibrate all stopped ({why}): 3 of 3" in e["text"] for e in app.runner.lines)


def test_the_top_bar_age_changes_once_a_minute():
    """Follow-up 2 (rig results 2026-12-07): the bar refreshes every 3 s; the age it shows moves by the minute."""
    import tare
    assert tare.ago(0) == tare.ago(59) == "just now"
    assert tare.ago(60) == tare.ago(119) == "1 min ago"
    assert len({tare.ago(s) for s in range(120, 180, 3)}) == 1
    assert tare.ago(14 * 60 + 50) == "14 min ago"
    assert tare.ago(3.2 * 3600) == "3.2 h ago" and tare.ago(3 * 86400) == "3 days ago"

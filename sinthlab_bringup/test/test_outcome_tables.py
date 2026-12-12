"""Behavioural outcome tables (helpers/outcome_tables.py), the recorder's part in them, the rebuild script
and the dashboard's subject check.

    python3 -m pytest sinthlab_bringup/test
"""
import csv
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

import testkit as kit
from sinthlab_bringup.helpers import outcome_tables as ot, run_stats

ROOT = Path(__file__).resolve().parents[2]

T0 = 1_795_400_000.0


def ev(name, dt, arg=None):
    return {"event": name, "arg": arg, "t_wall": T0 + dt}


def centre_out(trial, events, params=None, rewards=(), exp="move_horizontal", subject="M1"):
    return {"experiment": exp, "trial_index": trial, "session_id": "20261123_100000", "subject": subject,
            "git": {"sha": "abc1234", "dirty": False}, "partial": False,
            "params": {"centre_out.target": "left", "centre_out.end_tol_m": 0.02, "centre_out.block_other_end": True,
                       "centre_out.max_repeats": 3, "reward_pulse.pulse_ms": 500, **(params or {})},
            "events": events, "rewards": [{"output": 4, "ms": 500, "event": "reach"} for _ in rewards]}


def good_reach(trial, dt0=0.0):
    return centre_out(trial, [ev("trial_start", dt0, trial), ev("cue_go", dt0 + 4), ev("closed_end", dt0 + 4, "right"),
                              ev("target", dt0 + 4, "left"), ev("reach", dt0 + 5.2, "left"), ev("trial_end", dt0 + 5.2, trial)],
                      rewards=[1])


# ---------------------------------------------------------------- one trial's row
def test_common_and_centre_out_columns():
    row = ot.trial_row(good_reach(3), "expt_x")
    assert row["run"] == "expt_x" and row["subject"] == "M1" and row["trial"] == 3
    assert row["paradigm"] == "left"                       # the card's paradigm: centre_out.target
    assert (row["outcome"], row["success"]) == ("reach", 1)
    assert row["outcome_latency_s"] == pytest.approx(1.2)
    assert (row["n_rewards"], row["reward_ms"]) == (1, 500)
    assert (row["target"], row["closed_end"], row["chosen_end"], row["correct"]) == ("left", "right", "left", 1)
    assert list(row)[:len(ot.COMMON)] == list(ot.COMMON)


def test_wrong_end_and_aborted_trials():
    wrong = ot.trial_row(centre_out(1, [ev("trial_start", 0), ev("cue_go", 4), ev("target", 4, "left"),
                                        ev("reach_wrong", 6, "right"), ev("trial_end", 6)]))
    assert (wrong["success"], wrong["correct"], wrong["chosen_end"], wrong["n_rewards"]) == (0, 0, "right", 0)
    stopped = ot.trial_row(centre_out(2, [ev("trial_start", 0), ev("stop_requested", 2), ev("trial_end", 2)]))
    assert (stopped["outcome"], stopped["success"], stopped["correct"]) == ("stop_requested", "", "")


def test_can_correct_records_the_first_choice():
    corrected = ot.trial_row(centre_out(1, [ev("trial_start", 0), ev("cue_go", 4), ev("target", 4, "left"),
                                            ev("wrong_end", 5, "right"), ev("wrong_end", 6, "right"),
                                            ev("reach", 8, "left"), ev("trial_end", 8)],
                                        params={"centre_out.target": "retry"}, rewards=[1]))
    assert (corrected["correct"], corrected["first_correct"], corrected["n_wrong_end"]) == (1, 0, 2)
    straight = ot.trial_row(good_reach(2))
    assert (straight["first_correct"], straight["n_wrong_end"]) == (1, 0)
    wrong = ot.trial_row(centre_out(3, [ev("trial_start", 0), ev("cue_go", 4), ev("target", 4, "left"),
                                        ev("reach_wrong", 6, "right"), ev("trial_end", 6)]))
    assert (wrong["correct"], wrong["first_correct"]) == (0, 0)
    rows = [{k: str(v) for k, v in r.items()} for r in (corrected, straight, wrong)]
    sess = run_stats.session_fields(rows, "move_horizontal")
    # Only the cued tabs are scored (the can-correct trial), by its first end: wrong.
    assert (sess["n_scored"], sess["pct_right"], sess["n_completed"], sess["n_wrong_end"]) == (1, 0.0, 3, 1)


def test_an_experiment_without_its_own_tables_gets_the_common_columns():
    row = ot.trial_row({"experiment": "maze", "trial_index": 1, "events": [ev("trial_start", 0), ev("goal", 30)]})
    assert list(row) == list(ot.COMMON) and row["outcome"] == "goal" and row["success"] == 1


def test_long_moves_movements_table():
    meta = {"experiment": "free_move", "trial_index": 1,
            "params": {"long_move.reward": "each_move", "long_move.min_m": 0.1},
            "events": [ev("trial_start", 0), ev("cue_go", 3), ev("move_start", 4),
                       ev("move_end", 5, "length=0.150;straightness=0.95;duration=1.10;peak_speed=0.250"),
                       ev("long_move", 5, 0.15), ev("move_start", 7),
                       ev("move_end", 8, "length=0.040;straightness=0.80;duration=0.60;peak_speed=0.100"),
                       ev("session_end", 60), ev("trial_end", 60)]}
    row = ot.trial_row(meta)
    assert (row["n_movements"], row["n_long_moves"], row["max_length_m"]) == (2, 1, 0.15)
    mv = ot.unit_rows(meta, "r")["movements"]
    assert [m["rewarded"] for m in mv] == [1, 0] and mv[1]["length_m"] == "0.040"


# ---------------------------------------------------------------- files
def write_run(folder: Path, metas):
    folder.mkdir(parents=True)
    for m in metas:
        (folder / f"robot_trajectory_{m['trial_index']:03d}.meta.json").write_text(json.dumps(m))


def read(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def test_append_writes_the_header_once(tmp_path):
    for k in (1, 2):
        ot.append_trial(tmp_path, good_reach(k))
    rows = read(tmp_path / "trials.csv")
    assert [r["trial"] for r in rows] == ["1", "2"]


def test_a_changed_header_starts_a_new_file(tmp_path):
    (tmp_path / "trials.csv").write_text("old,columns\n1,2\n")
    ot.append_trial(tmp_path, good_reach(1))
    assert (tmp_path / "trials.csv").read_text() == "old,columns\n1,2\n"
    assert len(list(tmp_path.glob("trials_*.csv"))) == 1


def test_rebuild_and_session_row(tmp_path):
    run = tmp_path / "expt_iiwa7_pretrain_move_horizontal_20261123_100000"
    metas = [good_reach(1, 0), good_reach(2, 10),
             centre_out(3, [ev("trial_start", 20), ev("cue_go", 24), ev("target", 24, "right"),
                            ev("reach_wrong", 25, "left"), ev("trial_end", 25)],
                        params={"centre_out.target": "cued", "centre_out.block_other_end": False})]
    write_run(run, metas)
    assert ot.rebuild_run(run) == 3
    assert (run / "tables.md").exists()
    row = ot.update_sessions(run, tmp_path / "sessions.csv")
    assert (row["n_monkey_trials"], row["n_completed"], row["pct_completed"]) == (3, 3, 100.0)   # a wrong end: a response
    assert row["paradigms"] == "left | cued" and row["subject"] == "M1"
    assert (row["n_scored"], row["pct_right"]) == (1, 0.0)            # the cued trial only
    assert "centre_out.target: left -> cued" in row["changed"]
    assert "centre_out.target=left" in row["settings"]
    # Adding the same run again replaces its row; another run adds one.
    ot.update_sessions(run, tmp_path / "sessions.csv")
    other = tmp_path / "expt_iiwa7_maze_20261124_090000"
    write_run(other, [{"experiment": "maze", "trial_index": 1, "subject": "M2",
                       "events": [ev("trial_start", 86400), ev("goal", 86430), ev("trial_end", 86430)]}])
    ot.rebuild_run(other)
    ot.update_sessions(other, tmp_path / "sessions.csv")
    rows = read(tmp_path / "sessions.csv")
    assert [r["subject"] for r in rows] == ["M1", "M2"]
    assert rows[1]["pct_right"] == ""                      # nothing to get wrong in the (archived) maze


def test_rebuild_script(tmp_path, capsys):
    import outcome_tables as cli
    write_run(tmp_path / "20261123_M1_move-horizontal_100000", [good_reach(1)])
    assert cli.main(["--data-dir", str(tmp_path)]) == 0
    assert (tmp_path / "20261123_M1_move-horizontal_100000" / "trials.csv").exists()
    assert len(read(tmp_path / "sessions.csv")) == 1


def test_recording_folders_use_subject_task_and_start_time(tmp_path):
    import datetime as dt

    started = dt.datetime(2026, 11, 24, 14, 30, 52)
    first = ot.create_run_folder(tmp_path, "M_1", "colour_rule", started)
    other = ot.create_run_folder(tmp_path, "M_1", "colour_rule", started)
    different = ot.create_run_folder(tmp_path, "M_1", "restricted_move_horizontal", started)
    no_subject = ot.create_run_folder(tmp_path, None, "move_horizontal", started)
    assert first.name == "20261124_M_1_color-rule_143052"
    assert other.name == "20261124_M_1_color-rule_143052-02"
    assert set(ot.run_folders(tmp_path, "colour_rule", "M_1")) == {first, other}
    assert ot.run_folders(tmp_path, "move_horizontal") == [no_subject]
    assert different.name == "20261124_M_1_restricted-move-horizontal_143052"
    assert no_subject.name == "20261124_unknown_move-horizontal_143052"


HELPER = Path("sinthlab_bringup", "sinthlab_bringup", "helpers", "outcome_tables.py")
INSTALLED = Path("install", "sinthlab_bringup", "lib", "python3.12", "site-packages", "sinthlab_bringup", "helpers",
                 "outcome_tables.py")


def test_data_dir_follows_the_environment(monkeypatch, tmp_path):
    monkeypatch.setenv(ot.DATA_DIR_ENV, str(tmp_path))
    assert ot.data_dir() == tmp_path
    assert ot.data_dir(Path("/anywhere") / HELPER) == tmp_path


@pytest.fixture
def rig_home(monkeypatch, tmp_path):
    """A home with production's workspace (~/lbr-stack), a test workspace and a plain checkout, and no
    SINTHLAB_DATA_DIR: what a terminal `ros2 launch` sees."""
    monkeypatch.delenv(ot.DATA_DIR_ENV, raising=False)
    monkeypatch.delenv(ot.PRODUCTION_WS_ENV, raising=False)
    monkeypatch.setenv("HOME", str(tmp_path))
    for ws in ("lbr-stack", "lbr-test-full"):
        (tmp_path / ws / "src" / "sinthlab-kuka-stack").mkdir(parents=True)
    (tmp_path / "Developer" / "sinthlab-kuka-stack").mkdir(parents=True)
    return tmp_path


def test_without_the_variable_production_records_into_its_own_analysis_folder(rig_home):
    repo = rig_home / "lbr-stack" / "src" / "sinthlab-kuka-stack"
    assert ot.data_dir(repo / HELPER) == repo / "analysis"                       # the dashboard: the source
    assert ot.data_dir(rig_home / "lbr-stack" / INSTALLED) == repo / "analysis"   # the node: the installed copy


def test_without_the_variable_a_test_workspace_never_records_into_production(rig_home):
    """Review B9: a terminal launch in ~/lbr-test-full used to record into ~/lbr-stack's analysis folder. It now
    records where kuka test's dashboard looks."""
    ws = rig_home / "lbr-test-full"
    assert ot.data_dir(ws / "src" / "sinthlab-kuka-stack" / HELPER) == ws / "test-recordings"
    assert ot.data_dir(ws / INSTALLED) == ws / "test-recordings"


def test_an_installed_symlink_into_production_source_is_still_its_own_workspace(rig_home):
    """Installed from another workspace as a symlink into production's source: the workspace it runs from wins."""
    ws = rig_home / "lbr-test-full"
    link = ws / INSTALLED
    link.parent.mkdir(parents=True)
    link.symlink_to(rig_home / "lbr-stack" / "src" / "sinthlab-kuka-stack" / HELPER)
    assert ot.data_dir(link) == ws / "test-recordings"


def test_production_moved_with_kuka_main_ws_is_still_production(rig_home, monkeypatch):
    """kuka.sh honours KUKA_MAIN_WS; a terminal launch in that workspace must record where kuka main looks,
    and ~/lbr-stack is then just another workspace."""
    moved = rig_home / "data" / "lbr"
    (moved / "src" / "sinthlab-kuka-stack").mkdir(parents=True)
    monkeypatch.setenv(ot.PRODUCTION_WS_ENV, str(moved))
    assert ot.data_dir(moved / INSTALLED) == moved / "src" / "sinthlab-kuka-stack" / "analysis"
    assert ot.data_dir(rig_home / "lbr-stack" / INSTALLED) == rig_home / "lbr-stack" / "test-recordings"


def test_without_the_variable_a_plain_checkout_uses_its_own_analysis_folder(rig_home):
    repo = rig_home / "Developer" / "sinthlab-kuka-stack"
    assert ot.data_dir(repo / HELPER) == repo / "analysis"


# ---------------------------------------------------------------- the recorder
class _Clock:
    def now(self):
        class T:
            nanoseconds = 0
        return T()


def test_recorder_keeps_the_commanded_reward_and_writes_trials_csv(tmp_path):
    from sinthlab_bringup.actions.trial_recorder import TrialRecorder
    rec = TrialRecorder.__new__(TrialRecorder)       # no ROS: only mark() and stop_and_save()
    node = kit.FakeNode({})
    node.get_clock = lambda: _Clock()
    rec._node, rec._experiment, rec._save_dir = node, "move_horizontal", str(tmp_path)
    rec._on_event = lambda tok, arg: {"output": 4, "ms": 350} if tok == "reach" else None
    rec._active, rec._t0, rec._rows, rec._pending, rec._events = True, None, 0, [], []
    rec._last_msg, rec._fh, rec._writer, rec._docs_written = None, None, None, False
    rec._path = str(tmp_path / "robot_trajectory_1.csv")
    rec._sidecar = {"experiment": "move_horizontal", "trial_index": 1, "clock_sync": {"start": None, "end": None},
                    "params": {"centre_out.target": "either"}}
    rec._clock_triple = lambda: None
    for tok, arg in (("trial_start", 1), ("cue_go", None), ("target", "either"), ("reach", "left"), ("trial_end", 1)):
        rec.mark(tok, arg)
    rec.stop_and_save()
    side = json.loads((tmp_path / "robot_trajectory_1.meta.json").read_text())
    assert side["rewards"][0]["ms"] == 350 and side["rewards"][0]["event"] == "reach"
    row = read(tmp_path / "trials.csv")[0]
    assert (row["outcome"], row["n_rewards"], row["reward_ms"], row["chosen_end"]) == ("reach", "1", "350", "left")
    assert (tmp_path / "tables.md").exists()


# ---------------------------------------------------------------- the dashboard's subject check
def test_subject_ids():
    server = pytest.importorskip("server")
    assert server.check_subject(" M1 ") == "M1"
    assert server.check_subject("test") == "test"
    for bad in ("", "  ", "M 1", "-M1", "x" * 40, "M1;rm"):
        with pytest.raises(ValueError):
            server.check_subject(bad)


# ---------------------------------------------------------------- today vs recent sessions (dashboard view E)
def test_summarize_takes_typed_rows_as_the_demo_builds_them():
    rows = [ot.trial_row(good_reach(1)), ot.trial_row(good_reach(2, 10))]        # ints, not CSV strings
    row = ot.summarize("demo_run", rows, {"reward_pulse.pulse_ms": 500, "centre_out.target": "left"},
                       {"reward_pulse.pulse_ms": 350, "centre_out.target": "left"})
    assert (row["n_monkey_trials"], row["n_completed"], row["pct_completed"], row["n_rewards"]) == (2, 2, 100.0, 2)
    assert "reward_pulse.pulse_ms=500" in row["settings"]
    assert row["changed"] == "reward_pulse.pulse_ms: 500 -> 350"
    assert ot.summarize("empty", [], {}, {}) is None


def test_settings_for_adds_the_common_ones_once():
    s = ot.settings_for("colour_rule")
    assert s[0] == "free_move.rail_axis" and "quiet_window_sec" in s and s.count("reward_pulse.pulse_ms") == 1
    assert "reward_pulse.pulse_ms" in ot.settings_for("maze")                    # no class of its own


def test_parse_settings_round_trips():
    row = ot.summarize("r", [ot.trial_row(good_reach(1))],
                       {"centre_out.target": "left", "reward_pulse.pulse_ms": 500, "quiet_window_sec": 2.0}, {})
    assert ot.parse_settings(row["settings"]) == {"centre_out.target": "left", "reward_pulse.pulse_ms": "500",
                                                  "quiet_window_sec": "2.0"}
    assert ot.parse_settings("") == {}


def test_history_filters_by_experiment_and_subject_oldest_first(tmp_path):
    path = tmp_path / "sessions.csv"
    for k, (subj, exp, ms) in enumerate([("M1", "colour_rule", 400), ("M2", "colour_rule", 300),
                                         ("M1", "n_choice", 200), ("M1", "colour_rule", 450),
                                         ("M1", "colour_rule", 500), ("M1", "colour_rule", 550)]):
        ot.upsert_session({"run": f"r{k}", "date": f"2026-11-{10 + k}", "start": "09:00", "subject": subj,
                           "experiment": exp, "settings": f"reward_pulse.pulse_ms={ms}"}, path)
    h = ot.history("colour_rule", "M1", 3, path)
    assert [x["run"] for x in h] == ["r3", "r4", "r5"]
    assert [x["settings_dict"]["reward_pulse.pulse_ms"] for x in h] == ["450", "500", "550"]
    assert len(ot.history("colour_rule", "", 0, path)) == 5                    # every subject, every session
    assert ot.history("maze", "M1", 3, path) == []


def test_dashboard_history_discovers_copied_runs_read_only(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "experiment_ctrl_gui"))
    server = pytest.importorskip("server")
    app = server.App.__new__(server.App)
    app.params = {"move_horizontal": server.ExperimentParams(server.ex.BY_KEY["move_horizontal"])}
    app.sessions = server.SessionHistory(tmp_path)
    app.runner = SimpleNamespace(state="idle")
    monkeypatch.setattr(app, "running_experiment", lambda: None)

    index = tmp_path / ot.SESSIONS_CSV
    ot.upsert_session({"run": "existing", "date": "2020-01-01", "subject": "M1", "experiment": "move_horizontal"}, index)
    original_index = index.read_bytes()
    run = tmp_path / "20261123_M1_move-horizontal_100000"
    legacy = tmp_path / "expt_iiwa7_pretrain_move_horizontal_20261123_100000"
    write_run(run, [good_reach(1)])
    write_run(legacy, [{**good_reach(1), "subject": "M2"}])
    write_run(tmp_path / "archive" / "20261123_M3_move-horizontal_100000", [{**good_reach(1), "subject": "M3"}])

    history = app.history("move_horizontal", "M1")
    assert [row["run"] for row in history["sessions"]] == ["existing", run.name]
    assert set(history["subjects"]) == {"M1", "M2"}
    assert next(s for s in history["settings"] if s["name"] == "reward_pulse.pulse_ms")["history"] == ["", "500"]
    assert [row["run"] for row in app.history("move_horizontal", "M2")["sessions"]] == [legacy.name]
    assert index.read_bytes() == original_index
    assert sorted(p.name for p in run.iterdir()) == ["robot_trajectory_001.meta.json"]

    ot.upsert_session({"run": run.name, "subject": "M1", "experiment": "move_horizontal", "n_trials": 42}, index)
    assert [row["n_trials"] for row in app.history("move_horizontal", "M1")["sessions"] if row["run"] == run.name] == ["42"]


def test_dashboard_history_reads_a_renamed_setting_under_its_new_name(tmp_path, monkeypatch):
    """A session recorded before centre_out.wrong_timeout_sec became wrong_timeout_sec: "Use last session's
    settings" (the history's values) finds its time-out under the new name."""
    monkeypatch.syspath_prepend(str(ROOT / "experiment_ctrl_gui"))
    server = pytest.importorskip("server")
    app = server.App.__new__(server.App)
    app.params = {"move_horizontal": server.ExperimentParams(server.ex.BY_KEY["move_horizontal"])}
    app.sessions = server.SessionHistory(tmp_path)
    app.runner = SimpleNamespace(state="idle")
    monkeypatch.setattr(app, "running_experiment", lambda: None)
    index = tmp_path / ot.SESSIONS_CSV
    ot.upsert_session({"run": "old", "date": "2026-12-01", "subject": "M1", "experiment": "move_horizontal",
                       "settings": "centre_out.wrong_timeout_sec=3.0; reward_pulse.pulse_ms=500"}, index)
    ot.upsert_session({"run": "new", "date": "2026-12-12", "subject": "M1", "experiment": "move_horizontal",
                       "settings": "wrong_timeout_sec=1.5; reward_pulse.pulse_ms=500"}, index)
    history = app.history("move_horizontal", "M1")
    assert next(s for s in history["settings"] if s["name"] == "wrong_timeout_sec")["history"] == ["3.0", "1.5"]


def test_copied_recording_is_retried_as_sidecars_finish_copying(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "experiment_ctrl_gui"))
    server = pytest.importorskip("server")
    history = server.SessionHistory(tmp_path)
    run = tmp_path / "20261123_M1_move-horizontal_100000"
    run.mkdir()
    sidecar = run / "robot_trajectory_001.meta.json"
    sidecar.write_text('{"trial_index":')
    assert history.read(discover=True) == []
    sidecar.write_text(json.dumps({**good_reach(1), "partial": True}))
    assert history.read(discover=True) == []
    sidecar.write_text(json.dumps(good_reach(1)))
    assert history.read(discover=False) == []
    assert [row["run"] for row in history.read(discover=True)] == [run.name]


def test_validate_recording_knows_every_experiment():
    """The dashboard's Validate recording checks each experiment's columns: none may be unknown."""
    import validate_recording as vr
    experiments = pytest.importorskip("experiments")
    for key in experiments.BY_KEY:
        assert key in vr.EXTRA, f"validate_recording.py has no column layout for {key}"
    assert vr.EXTRA["n_choice"] == ["eq_dx", "eq_dy", "eq_dz", "f_adm_x", "f_adm_y", "f_adm_z"]

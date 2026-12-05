"""Rebuilding the outcome tables never loses a row, sessions.csv keeps every writer's row, and older expt_*
recordings are found wherever runs are listed (helpers/outcome_tables.py, analysis/outcome_tables.py,
Session History, the Post-processing picker).

    python3 -m pytest sinthlab_bringup/test
"""
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from sinthlab_bringup.helpers import outcome_tables as ot  # noqa: E402
from test_outcome_tables import centre_out, ev, good_reach, read, write_run  # noqa: E402


def snapshot(folder: Path) -> dict:
    """Every file in the folder (staging folders included) and its bytes."""
    return {str(p.relative_to(folder)): p.read_bytes() if p.is_file() else None for p in sorted(folder.rglob("*"))}


def recorded(folder: Path, metas) -> Path:
    """A run as the recorder leaves it: one sidecar per trial and the live trials.csv."""
    write_run(folder, metas)
    for m in metas:
        ot.append_trial(folder, m)
    ot.write_column_docs(folder, metas[0]["experiment"])
    return folder


def run_dir(tmp_path, name="20261123_M1_move-horizontal_100000"):
    return tmp_path / name


# ---------------------------------------------------------------- the rebuild refuses rather than lose rows
def test_a_truncated_sidecar_leaves_the_tables_whole(tmp_path):
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    (run / "robot_trajectory_002.meta.json").write_text('{"experiment": "move_horizontal", "trial_')
    before = snapshot(run)
    with pytest.raises(ot.RebuildRefused, match=r"trials.csv has trial\(s\) 2 with no readable sidecar "
                                                r"\(robot_trajectory_002.meta.json \(JSONDecodeError\) cannot be read"):
        ot.rebuild_run(run)
    assert snapshot(run) == before                       # both rows, tables.md, and no staging folder left
    assert [r["trial"] for r in read(run / "trials.csv")] == ["1", "2"]


def test_a_trial_cut_off_mid_write_is_left_out_and_noted(tmp_path, capsys):
    # Stop lands while the recorder rewrites the last sidecar: it is truncated and was never added to trials.csv.
    sys.path.insert(0, str(ROOT / "analysis"))
    import outcome_tables as cli
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    cut = run / "robot_trajectory_003.meta.json"
    cut.write_text(json.dumps(good_reach(3, 20))[:40])
    (run / "robot_trajectory_003.csv").write_text("t_wall\n1\n")
    trials_before = (run / "trials.csv").read_bytes()
    assert ot.rebuild_run(run) == 2
    assert (run / "trials.csv").read_bytes() == trials_before and cut.read_text().startswith("{")
    assert ot.unreadable_sidecars(run) == ["robot_trajectory_003.meta.json (JSONDecodeError)"]
    assert cli.main([str(run), "--data-dir", str(tmp_path)]) == 0
    out = capsys.readouterr().out
    assert "2 trials -> trials.csv" in out and "1 sidecar(s) that cannot be read are not in the tables" in out
    assert [r["n_monkey_trials"] for r in read(tmp_path / "sessions.csv")] == ["2"]
    assert not list(run.glob(".rebuild-*"))


def test_macos_appledouble_files_are_not_sidecars(tmp_path):
    # A copy through an exFAT stick or an SMB share from a Mac leaves ._<name> beside every file.
    junk = b"\x00\x05\x16\x07\x00\x02\x00\x00Mac OS X        "
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    for name in ["robot_trajectory_001.meta.json", "robot_trajectory_002.csv", "trials.csv"]:
        (run / f"._{name}").write_bytes(junk)
    assert ot.unreadable_sidecars(run) == [] and ot.orphan_recordings(run) == []
    assert [p.name for p in ot.sidecar_paths(run)] == ["robot_trajectory_001.meta.json",
                                                        "robot_trajectory_002.meta.json"]
    assert ot.rebuild_run(run) == 2
    assert [r["trial"] for r in read(run / "trials.csv")] == ["1", "2"]
    assert (run / "._trials.csv").read_bytes() == junk

    only_appledouble = tmp_path / "expt_move_horizontal_20261120_100000"
    only_appledouble.mkdir()
    (only_appledouble / "._robot_trajectory_001.meta.json").write_bytes(junk)
    assert not ot.is_legacy_run_folder(only_appledouble)
    assert ot.recording_folders(tmp_path) == [run]
    assert ot.rebuild_run(only_appledouble) == 0


def test_no_readable_sidecar_keeps_a_table_that_holds_trials(tmp_path):
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    for p in run.glob("*.meta.json"):
        p.unlink()
    before = snapshot(run)
    with pytest.raises(ot.RebuildRefused, match="no readable sidecars, but trials.csv holds trials"):
        ot.rebuild_run(run)
    assert snapshot(run) == before
    (run / "robot_trajectory_001.meta.json").write_text("")        # created by a copy, not yet written
    with pytest.raises(ot.RebuildRefused, match="cannot be read"):
        ot.rebuild_run(run)
    assert len(read(run / "trials.csv")) == 2


def test_nothing_to_rebuild_writes_nothing(tmp_path):
    empty = run_dir(tmp_path)
    empty.mkdir()
    assert ot.rebuild_run(empty) == 0 and snapshot(empty) == {}
    (empty / "trials.csv").write_text(",".join(ot.trial_columns("move_horizontal")) + "\n")   # header only
    before = snapshot(empty)
    assert ot.rebuild_run(empty) == 0 and snapshot(empty) == before


def test_a_trial_in_the_table_without_its_sidecar_is_refused(tmp_path):
    # A copy that has brought trials.csv and the first sidecar, but not yet the second.
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    (run / "robot_trajectory_002.meta.json").unlink()
    before = snapshot(run)
    with pytest.raises(ot.RebuildRefused, match=r"trials.csv has trial\(s\) 2 with no readable sidecar"):
        ot.rebuild_run(run)
    assert snapshot(run) == before


def test_mixed_sources_are_refused(tmp_path):
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    before = snapshot(run)
    # Another session's trial 2 copied over this one's sidecar: same trial, a different session.
    other = {**good_reach(2, 10), "session_id": "20261124_090000"}
    (run / "robot_trajectory_002.meta.json").write_text(json.dumps(other))
    with pytest.raises(ot.RebuildRefused, match="mix session_ids"):
        ot.rebuild_run(run)
    # Two sidecars claiming the same trial.
    (run / "robot_trajectory_002.meta.json").write_text(json.dumps(good_reach(2, 10)))
    (run / "robot_trajectory_003.meta.json").write_text(json.dumps(good_reach(2, 20)))
    with pytest.raises(ot.RebuildRefused, match="are both trial 2"):
        ot.rebuild_run(run)
    (run / "robot_trajectory_003.meta.json").unlink()
    # A different experiment's sidecar dropped in.
    (run / "robot_trajectory_003.meta.json").write_text(json.dumps({**good_reach(3, 20), "experiment": "maze"}))
    with pytest.raises(ot.RebuildRefused, match="mix experiments"):
        ot.rebuild_run(run)
    (run / "robot_trajectory_003.meta.json").unlink()
    assert snapshot(run) == before


def test_a_table_from_another_session_is_refused(tmp_path):
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    for k in (1, 2):      # the sidecars replaced by a different session's, trial numbers alike
        (run / f"robot_trajectory_{k:03d}.meta.json").write_text(
            json.dumps({**good_reach(k, 10 * k), "session_id": "20261124_090000"}))
    before = snapshot(run)
    with pytest.raises(ot.RebuildRefused, match="session_id 20261123_100000 in trials.csv but 20261124_090000"):
        ot.rebuild_run(run)
    assert snapshot(run) == before


@pytest.mark.parametrize("bad", ['"two"', "1.5", "true", "[1]"])
def test_a_sidecar_without_a_usable_trial_number_is_refused(tmp_path, bad):
    run = recorded(run_dir(tmp_path), [good_reach(1)])
    text = json.dumps(good_reach(2, 10)).replace('"trial_index": 2', f'"trial_index": {bad}')
    (run / "robot_trajectory_002.meta.json").write_text(text)
    with pytest.raises(ot.RebuildRefused):
        ot.rebuild_run(run)
    assert len(read(run / "trials.csv")) == 1


def test_sidecars_changing_mid_rebuild_are_refused_then_a_retry_succeeds(tmp_path, monkeypatch):
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    before = snapshot(run)
    docs = ot.write_column_docs

    def copy_lands(folder, exp):      # while the new tables are staged, the copy finishes a third sidecar
        docs(folder, exp)
        (run / "robot_trajectory_003.meta.json").write_text(json.dumps(good_reach(3, 20)))
    monkeypatch.setattr(ot, "write_column_docs", copy_lands)
    with pytest.raises(ot.RebuildRefused, match="changed while rebuilding"):
        ot.rebuild_run(run)
    assert {k: v for k, v in snapshot(run).items() if k != "robot_trajectory_003.meta.json"} == before
    monkeypatch.setattr(ot, "write_column_docs", docs)
    assert ot.rebuild_run(run) == 3
    assert [r["trial"] for r in read(run / "trials.csv")] == ["1", "2", "3"]


def test_an_error_while_replacing_keeps_the_original(tmp_path, monkeypatch):
    run = recorded(run_dir(tmp_path), [good_reach(1), good_reach(2, 10)])
    (run / "robot_trajectory_003.meta.json").write_text(json.dumps(good_reach(3, 20)))
    before = snapshot(run)

    def full_disk(src, dst):
        raise OSError(28, "No space left on device")
    monkeypatch.setattr(ot.os, "replace", full_disk)
    with pytest.raises(OSError):
        ot.rebuild_run(run)
    assert snapshot(run) == before                        # the old table, and the staging folder removed


# ---------------------------------------------------------------- legitimate rebuilds still happen
def test_a_complete_rebuild_replaces_stale_and_short_tables(tmp_path):
    run = run_dir(tmp_path)
    metas = [good_reach(1, 0), good_reach(2, 10),
             centre_out(3, [ev("trial_start", 20), ev("cue_go", 24), ev("target", 24, "right"),
                            ev("reach_wrong", 25, "left"), ev("trial_end", 25)], params={"centre_out.target": "cued"})]
    write_run(run, metas)
    ot.append_trial(run, metas[0])                        # a trials.csv copied before the run had finished
    assert ot.rebuild_run(run) == 3
    rows = read(run / "trials.csv")
    assert [(r["trial"], r["paradigm"], r["correct"]) for r in rows] == [("1", "left", "1"), ("2", "left", "1"),
                                                                         ("3", "cued", "0")]
    assert (run / "tables.md").exists() and not list(run.glob(".rebuild-*"))
    assert ot.rebuild_run(run) == 3 and len(read(run / "trials.csv")) == 3       # again: the same tables

    # A table written by another code version (other columns) is replaced too, rows checked by trial number.
    (run / "trials.csv").write_text("run,trial,outcome\nx,1,reach\nx,2,reach\nx,3,reach_wrong\n")
    assert ot.rebuild_run(run) == 3
    assert list(read(run / "trials.csv")[0]) == ot.trial_columns("move_horizontal")


def test_older_sidecars_without_trial_numbers(tmp_path):
    run = tmp_path / "expt_iiwa7_pretrain_move_horizontal_20260901_100000"
    old = [{**good_reach(1, 0), "trial_index": 0}, {**good_reach(1, 10), "trial_index": 0}]
    run.mkdir()
    for k, m in enumerate(old):
        (run / f"robot_trajectory_2026090110000{k}.meta.json").write_text(json.dumps(m))
    assert ot.rebuild_run(run) == 2
    for p in run.glob("*.meta.json"):
        p.unlink()
        break
    with pytest.raises(ot.RebuildRefused, match="2 rows without a trial number but only 1"):
        ot.rebuild_run(run)
    assert len(read(run / "trials.csv")) == 2


def long_move_trial(trial, n_moves, t0=0.0):
    events = [ev("trial_start", t0, trial)]
    for k in range(n_moves):
        events += [ev("move_start", t0 + 2 * k + 1), ev("move_end", t0 + 2 * k + 2, "length=0.12;straightness=0.9"),
                   ev("long_move", t0 + 2 * k + 2)]
    events.append(ev("trial_end", t0 + 2 * n_moves + 2, trial))
    return {"experiment": "free_move", "trial_index": trial, "session_id": "20261123_100000", "subject": "M1",
            "params": {"long_move.reward": "each_move", "long_move.min_m": 0.1}, "events": events, "partial": False}


def test_unit_tables_are_checked_and_replaced_with_the_trials(tmp_path):
    run = recorded(tmp_path / "20261123_M1_free-move_100000", [long_move_trial(1, 2), long_move_trial(2, 1, 100)])
    assert [r["trial"] for r in read(run / "movements.csv")] == ["1", "1", "2"]
    # trials.csv lost in the copy, the second sidecar not there yet: movements.csv still names trial 2.
    (run / "trials.csv").unlink()
    (run / "robot_trajectory_002.meta.json").unlink()
    before = snapshot(run)
    with pytest.raises(ot.RebuildRefused, match=r"movements.csv has trial\(s\) 2 with no readable sidecar"):
        ot.rebuild_run(run)
    assert snapshot(run) == before
    # Complete again: both tables rebuilt; a unit table with nothing left in it is removed.
    write_run_file = run / "robot_trajectory_002.meta.json"
    write_run_file.write_text(json.dumps(long_move_trial(2, 1, 100)))
    assert ot.rebuild_run(run) == 2
    assert [r["trial"] for r in read(run / "movements.csv")] == ["1", "1", "2"]
    for k in (1, 2):
        (run / f"robot_trajectory_{k:03d}.meta.json").write_text(json.dumps(long_move_trial(k, 0, 100 * k)))
    assert ot.rebuild_run(run) == 2 and not (run / "movements.csv").exists()


# ---------------------------------------------------------------- the bulk command
def test_bulk_command_rebuilds_what_it_can_and_reports_the_rest(tmp_path, capsys):
    sys.path.insert(0, str(ROOT / "analysis"))
    import outcome_tables as cli
    good = recorded(tmp_path / "20261123_M1_move-horizontal_100000", [good_reach(1), good_reach(2, 10)])
    copying = recorded(tmp_path / "20261124_M1_move-horizontal_090000",
                       [good_reach(1, 86400), good_reach(2, 86410)])
    (copying / "robot_trajectory_002.meta.json").write_text("{")
    legacy = tmp_path / "expt_iiwa7_pretrain_move_horizontal_20261120_100000"
    write_run(legacy, [{**good_reach(1, -86400), "subject": "M2"}])
    (tmp_path / "expt_notes").mkdir()                         # expt_ with no sidecars: not a recording
    write_run(tmp_path / "archive" / "20261101_M3_move-horizontal_100000", [good_reach(1)])
    copying_before = snapshot(copying)

    assert cli.main(["--data-dir", str(tmp_path)]) == 1
    out = capsys.readouterr().out
    assert f"{copying.name}: NOT rebuilt" in out and "expt_notes" not in out and "archive" not in out
    assert snapshot(copying) == copying_before
    assert sorted(r["run"] for r in read(tmp_path / "sessions.csv")) == sorted([good.name, legacy.name])
    assert read(legacy / "trials.csv")[0]["subject"] == "M2"

    # Explicit paths still work, each folder once however it is written.
    (good / "trials.csv").unlink()
    assert cli.main(["--data-dir", str(tmp_path), str(good), str(good) + "/", str(tmp_path / "." / good.name)]) == 0
    assert capsys.readouterr().out.count(good.name + ":") == 1
    assert len(read(good / "trials.csv")) == 2


@pytest.mark.skipif(not hasattr(os, "geteuid") or os.geteuid() == 0, reason="root can write a read-only folder")
def test_bulk_command_reports_a_read_only_copy_and_goes_on(tmp_path, capsys):
    sys.path.insert(0, str(ROOT / "analysis"))
    import outcome_tables as cli
    locked = tmp_path / "expt_move_horizontal_20261120_100000"
    write_run(locked, [good_reach(1, -86400)])
    good = recorded(tmp_path / "20261123_M1_move-horizontal_100000", [good_reach(1), good_reach(2, 10)])
    locked.chmod(0o555)
    try:
        assert cli.main(["--data-dir", str(tmp_path)]) == 1
    finally:
        locked.chmod(0o755)
    out = capsys.readouterr().out
    assert f"{locked.name}: NOT rebuilt (PermissionError" in out and "1 run(s) not rebuilt" in out
    assert f"{good.name}: 2 trials -> trials.csv" in out
    assert sorted(p.name for p in locked.iterdir()) == ["robot_trajectory_001.meta.json"]
    assert [r["run"] for r in read(tmp_path / "sessions.csv")] == [good.name]


def test_bulk_command_notes_recordings_without_sidecars(tmp_path, capsys):
    sys.path.insert(0, str(ROOT / "analysis"))
    import outcome_tables as cli
    run = recorded(run_dir(tmp_path), [good_reach(1)])
    (run / "robot_trajectory_002.csv").write_text("t_wall\n1\n")
    assert cli.main([str(run), "--data-dir", str(tmp_path)]) == 0
    assert "1 trajectory CSV(s) without a sidecar" in capsys.readouterr().out


# ---------------------------------------------------------------- sessions.csv: concurrent writers
def test_a_second_writer_waits_for_the_first(tmp_path, monkeypatch):
    index = tmp_path / ot.SESSIONS_CSV
    ot.upsert_session({"run": "zero"}, index)
    holding, release = threading.Event(), threading.Event()
    order = ot.session_order

    def slow_order(row):                 # writer "one" pauses after reading the index, before replacing it
        if row.get("run") == "one" and not release.is_set():
            holding.set()
            release.wait(5)
        return order(row)
    monkeypatch.setattr(ot, "session_order", slow_order)
    first = threading.Thread(target=ot.upsert_session, args=({"run": "one"}, index))
    second = threading.Thread(target=ot.upsert_session, args=({"run": "two"}, index))
    first.start()
    assert holding.wait(5)
    second.start()
    time.sleep(0.3)
    assert second.is_alive()             # it waits for the lock instead of reading the old index
    release.set()
    first.join(5), second.join(5)
    assert sorted(r["run"] for r in ot.read_sessions(index)) == ["one", "two", "zero"]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["sessions.csv", "sessions.csv.lock"]


WRITER = """
import sys
sys.path.insert(0, sys.argv[1])
from sinthlab_bringup.helpers import outcome_tables as ot
for k in range(int(sys.argv[4])):
    ot.upsert_session({"run": f"{sys.argv[3]}-{k:02d}", "date": "2026-12-03", "start": "09:00"}, sys.argv[2])
"""


def test_competing_processes_keep_every_row(tmp_path):
    index = tmp_path / ot.SESSIONS_CSV
    procs = [subprocess.Popen([sys.executable, "-c", WRITER, str(ROOT / "sinthlab_bringup"), str(index), f"p{n}", "25"],
                              stderr=subprocess.PIPE) for n in range(4)]
    errors = [p.communicate(timeout=60)[1].decode() for p in procs]
    assert all(p.returncode == 0 for p in procs), errors
    runs = [r["run"] for r in ot.read_sessions(index)]
    assert len(runs) == 100 and len(set(runs)) == 100
    assert not list(tmp_path.glob("*.tmp"))


# ---------------------------------------------------------------- older expt_* folders, wherever runs are listed
def test_legacy_copies_are_found_by_history_post_processing_and_the_bulk_command(tmp_path, monkeypatch):
    monkeypatch.syspath_prepend(str(ROOT / "experiment_ctrl_gui"))
    ex = pytest.importorskip("experiments")
    postprocess = pytest.importorskip("postprocess")
    session_history = pytest.importorskip("session_history")
    monkeypatch.setattr(ex, "DATA", tmp_path)
    legacy = tmp_path / "expt_move_horizontal_20261123_090000"
    write_run(legacy, [good_reach(1)])
    modern_empty = tmp_path / "20261124_M1_move-horizontal_090000"
    modern_empty.mkdir()                                   # a run just started: no sidecar yet
    (tmp_path / "expt_scratch").mkdir()
    write_run(tmp_path / "archive" / "expt_move_horizontal_20261101_090000", [good_reach(1)])

    assert set(ot.recording_folders(tmp_path)) == {legacy, modern_empty}
    assert {r["name"] for r in postprocess.PostProcessor.runs()} == {legacy.name, modern_empty.name}
    history = session_history.SessionHistory(tmp_path).read(discover=True)
    assert [r["run"] for r in history] == [legacy.name]
    assert sorted(p.name for p in tmp_path.iterdir()) == ["20261124_M1_move-horizontal_090000", "archive",
                                                          "expt_move_horizontal_20261123_090000", "expt_scratch"]
    assert sorted(p.name for p in legacy.iterdir()) == ["robot_trajectory_001.meta.json"]   # history stays read-only
    # The run's own lookups (current names, by task and subject) are unchanged.
    assert ot.run_folders(tmp_path, "move_horizontal", "M1") == [modern_empty]


# ---------------------------------------------------------------- the paradigm, as trials.csv and NWB give it
def test_trial_paradigm_reads_the_task_setting_then_an_older_top_level_value():
    cued = centre_out(1, [ev("trial_start", 0)], params={"centre_out.target": "cued"})
    assert ot.trial_paradigm(cued) == "cued" == ot.trial_row(cued)["paradigm"]
    pluck = {"experiment": "apple_pluck", "trial_index": 1, "paradigm": "perturb", "params": {}}
    assert ot.trial_paradigm(pluck) == "perturb"
    old_rule = {"experiment": "colour_rule", "paradigm": "rail", "params": {}}       # its own lookup is blank
    assert ot.trial_paradigm(old_rule) == "rail"
    assert ot.trial_paradigm({"experiment": "colour_rule", "params": {"free_move.rail_axis": "frontal"}}) == "no rail"
    assert ot.trial_paradigm({}) == ""

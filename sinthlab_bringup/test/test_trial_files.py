"""Trial files are never overwritten or left unreadable (review B5), and the NWB export keeps a column that one
trial left blank (B6). The real TrialRecorder with ROS stand-ins; the loaders without pynwb or neo.

    python3 -m pytest sinthlab_bringup/test/test_trial_files.py
"""
import json
import math
import sys
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

import testkit as kit
import nwb_export
from sinthlab_bringup.helpers import outcome_tables as ot

ADMITTANCE = ["eq_dx", "eq_dy", "eq_dz", "f_adm_x", "f_adm_y", "f_adm_z"]


@pytest.fixture
def recorder(tmp_path, monkeypatch):
    """(recorder, node): a real TrialRecorder writing into tmp_path, with a fixed pose and blank FSR columns."""
    monkeypatch.setitem(sys.modules, "optas", types.ModuleType("optas"))
    T = np.eye(4)
    T[:3, 3] = [0.6, 0.0, 1.25]
    sys.modules["optas"].RobotModel = lambda **_: SimpleNamespace(get_link_transform_function=lambda **_: (lambda q: T))
    from sinthlab_bringup.actions import trial_recorder as tr
    from sinthlab_bringup.helpers import end_effector
    monkeypatch.setattr(end_effector, "record_columns", lambda node: (list(end_effector.RECORD_HEADER),
                                                                      lambda: [math.nan] * 4))
    monkeypatch.setattr(tr.SmartPadLink, "get", classmethod(lambda cls, log: SimpleNamespace(write_to=lambda d: None)))
    node = kit.FakeNode({"subject": "M1", "robot_description": "", "experiment": "move_horizontal"})
    node.get_clock = lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=0))
    node._parameters = {}
    state = {"blank_admittance": False}
    rec = tr.TrialRecorder(node, experiment="move_horizontal", save_dir=str(tmp_path), extra_header=ADMITTANCE,
                           extra_fn=lambda T: ["nan"] * 6 if state["blank_admittance"] else [0.01] * 6)
    rec.state = state
    return rec, node


def msg(i):
    return SimpleNamespace(time_stamp_sec=1000 + i // 100, time_stamp_nano_sec=(i % 100) * 10_000_000,
                           measured_joint_position=[0.1] * 7, commanded_joint_position=[0.1] * 7,
                           external_torque=[0.0] * 7, tracking_performance=1.0, session_state=4,
                           connection_quality=3, safety_state=0, drive_state=2, control_mode=1, sample_time=0.01)


def trial(rec, node, k, n=30):
    rec.start(trial_index=k)
    for i in range(n):
        if i == 0:
            rec.mark("trial_start", k)
        if i == n - 1:
            rec.mark("trial_end", k)
        node.subs["lbr_state"](msg(i))
    return rec.stop_and_save()


def test_two_trials_in_one_second_keep_two_files(recorder, monkeypatch):
    """Pause at park then Resume within the same second: before, the second trial's file had the first one's name
    and replaced it."""
    from sinthlab_bringup.actions import trial_recorder as tr
    monkeypatch.setattr(tr.time, "strftime", lambda fmt, *a: "20261211_101500")
    rec, node = recorder
    p1, p2 = trial(rec, node, 1), trial(rec, node, 2)
    assert Path(p1).name == "robot_trajectory_20261211_101500_001.csv"
    assert Path(p2).name == "robot_trajectory_20261211_101500_002.csv"
    run = Path(rec.run_dir)
    assert [json.loads(p.read_text())["trial_index"] for p in ot.sidecar_paths(run)] == [1, 2]
    assert ot.rebuild_run(run) == 2


def test_the_same_trial_started_twice_in_one_second_replaces_nothing(recorder, monkeypatch):
    from sinthlab_bringup.actions import trial_recorder as tr
    monkeypatch.setattr(tr.time, "strftime", lambda fmt, *a: "20261211_101500")
    rec, node = recorder
    first = Path(trial(rec, node, 3))
    text = first.read_text()
    second = Path(trial(rec, node, 3))
    assert second.name == "robot_trajectory_20261211_101500_003_2.csv"
    assert first.read_text() == text
    assert Path(str(second)[:-4] + ".meta.json").exists()
    folder = first.parent        # every consumer sorts by name: the restart must list after the original
    assert sorted(p.name for p in folder.glob("robot_trajectory_*.csv"))[-2:] == [first.name, second.name]
    assert sorted(p.name for p in folder.glob("robot_trajectory_*.meta.json"))[-2:] == [
        first.name[:-4] + ".meta.json", second.name[:-4] + ".meta.json"]


def test_a_kill_mid_sidecar_write_leaves_the_previous_sidecar_whole(recorder, monkeypatch):
    rec, node = recorder
    rec.start(trial_index=1)
    rec.mark("trial_start", 1)
    side = Path(rec._path[:-4] + ".meta.json")
    before = json.loads(side.read_text())

    def dies_halfway(obj, f, **kw):
        f.write('{"schema_version": 1, "experi')
        raise KeyboardInterrupt                      # the process killed mid-write
    monkeypatch.setattr(json, "dump", dies_halfway)
    with pytest.raises(KeyboardInterrupt):
        from sinthlab_bringup.actions.trial_recorder import write_json
        write_json(str(side), {"anything": 1})
    assert json.loads(side.read_text()) == before
    assert [p.name for p in side.parent.iterdir() if p.name.endswith(".tmp")] == []


def test_the_export_skips_a_last_row_cut_short(recorder):
    rec, node = recorder
    path = Path(trial(rec, node, 1, n=40))
    text = path.read_text()
    path.write_text(text[:-40])                      # killed mid-row: no line end, fewer cells
    columns, rows = nwb_export.read_trial_csv(str(path))
    assert len(rows) == 39 and all(None not in r.values() for r in rows)
    session = nwb_export.load_robot(rec.run_dir)
    assert len(session.trials[0].numeric["t_wall"]) == 39


def test_the_export_reads_a_trial_whose_sidecar_was_cut_short(recorder):
    """A sidecar half-written by an older recorder: the trial is kept, marked partial, its events from the CSV."""
    rec, node = recorder
    trial(rec, node, 1)
    path = Path(trial(rec, node, 2))
    Path(str(path)[:-4] + ".meta.json").write_text('{"schema_version": 1, "experi')
    session = nwb_export.load_robot(rec.run_dir)
    assert len(session.trials) == 2
    broken = session.trials[1]
    assert broken.meta["partial"] is True and "unreadable" in broken.meta["sidecar_problem"]
    assert [tok for _, tok, _ in broken.events] == ["trial_start", "trial_end"]


def test_a_trial_blank_in_the_admittance_columns_does_not_drop_them(recorder):
    """B6: a trial stopped at park before the admittance anchored has eq_* and f_adm_* all blank; the export used
    to write only the columns present in every trial, so those columns went for the whole session."""
    rec, node = recorder
    rec.state["blank_admittance"] = True
    trial(rec, node, 1, n=20)
    rec.state["blank_admittance"] = False
    trial(rec, node, 2, n=30)
    session = nwb_export.load_robot(rec.run_dir)
    cols = session.columns()
    assert all(c in cols for c in ADMITTANCE)
    eq = session.column("eq_dx")
    assert len(eq) == 50 and np.all(np.isnan(eq[:20])) and np.all(eq[20:] == 0.01)
    assert not any(c.startswith("fsr") for c in cols)     # blank in every trial: still left out


def test_a_text_column_is_not_archived_as_numbers(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    (run / "robot_trajectory_1.csv").write_text("t_wall,x,phase,event,event_arg\n1.0,0.1,reach,,\n2.0,0.2,,,\n")
    session = nwb_export.load_robot(str(run))
    assert "phase" not in session.trials[0].numeric and "x" in session.columns()


def test_an_events_time_is_read_before_on_event_sends_the_pulse(recorder):
    """on_event sends the sync pulse and schedules the reward (delay_ms counts from there): the event's and the
    reward's t_wall are read just before it, not after it returns, so a slow on_event cannot make them late."""
    import time
    rec, node = recorder
    seen = {}

    def on_event(event, arg):
        seen[event] = time.time()
        time.sleep(0.05)                      # a slow hook: the times must not include it
        return {"output": 4, "ms": 350, "delay_ms": 0} if event == "reach" else None

    rec._on_event = on_event
    rec.start(trial_index=1)
    reward = rec.mark("reach", 1)
    event = rec._events[-1]
    assert reward["t_wall"] == event["t_wall"] <= seen["reach"] < event["t_wall"] + 0.01

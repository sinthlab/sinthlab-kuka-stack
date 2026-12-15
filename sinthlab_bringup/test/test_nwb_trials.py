"""The NWB trials table (analysis/nwb_export.py) gives each trial the paradigm, outcome, target and rewards
trials.csv gives it, and keeps the sidecar as written; the NSP's online spikes stay out unless asked for. A real
write, read back and validated; skipped where pynwb is not installed.

    python3 -m pytest sinthlab_bringup/test
"""
import datetime as dt
import json
from pathlib import Path

import numpy as np
import pytest


pynwb = pytest.importorskip("pynwb")
nx = pytest.importorskip("nwb_export")
from sinthlab_bringup.helpers import outcome_tables as ot  # noqa: E402

T0 = 1_796_100_000


def record(folder: Path, k: int, meta: dict) -> None:
    """One trial: a trajectory CSV and its sidecar, as the recorder writes them."""
    t = T0 + 10 * k
    meta = {**meta, "trial_index": k,
            "events": [{"event": e, "t_wall": t + dt, "arg": a}
                       for e, dt, a in [("trial_start", 0, k), ("cue_go", 1, None), ("reach", 2, "right"),
                                        ("trial_end", 3, k)]]}
    stem = folder / f"robot_trajectory_{k:03d}"
    stem.with_suffix(".csv").write_text("t_wall,x,y,z\n" + "".join(f"{t + i},0,0,1\n" for i in range(4)))
    stem.with_suffix(".meta.json").write_text(json.dumps(meta))


@pytest.mark.parametrize("folder_name, metas, expected", [
    # Cued Reaches today: the mode is a parameter under params, nothing at the top level.
    ("20261202_M1_move-horizontal_090000",
     [{"experiment": "move_horizontal", "subject": "M1",
       "params": {"centre_out.target": "cued", "free_move.rail_axis": "y"}}] * 2,
     ["cued", "cued"]),
    # An older expt_* copy: Apple Pluck writes its paradigm at the top level of the sidecar.
    ("expt_iiwa7_apple_pluck_impedance_control_20260923_160523",
     [{"experiment": "apple_pluck", "subject": "M1", "paradigm": "perturb", "params": {}},
      {"experiment": "apple_pluck", "subject": "M1", "paradigm": "random_start", "params": {}}],
     ["perturb", "random_start"]),
])
def test_nwb_paradigm_matches_trials_csv(tmp_path, folder_name, metas, expected):
    from pynwb import NWBHDF5IO, validate
    run = tmp_path / folder_name
    run.mkdir()
    for k, m in enumerate(metas, start=1):
        record(run, k, m)
    assert ot.rebuild_run(run) == len(metas)
    in_csv = [r["paradigm"] for r in ot.read_trials(run)]
    assert in_csv == expected

    out = tmp_path / "session.nwb"
    nx.export(str(run), str(out), nx.Metadata(subject_id="M1"))
    with NWBHDF5IO(str(out), "r") as io:
        trials = io.read().trials.to_dataframe()
        assert list(trials["paradigm"]) == in_csv
        for k, raw in enumerate(trials["sidecar_json"], start=1):       # the sidecar kept as written
            assert raw and json.loads(raw) == json.loads((run / f"robot_trajectory_{k:03d}.meta.json").read_text())
    assert validate(path=str(out)) == []


# ------------------------------------------------------- how each trial went, and the online spikes
def cued(*events, **meta) -> dict:
    """A Cued Reaches trial's sidecar: (event, seconds after trial_start, arg), ..."""
    return {"experiment": "move_horizontal", "subject": "M1", "params": {"centre_out.target": "cued"},
            "events": events, **meta}


# A rewarded reach, a wrong end, an early touch before the go, and a Stop after it.
TRIALS = [
    cued(("trial_start", 0, 1), ("target", 3.5, "left"), ("cue_go", 3.8654321, None), ("reach", 5, "left"),
         ("trial_end", 5, 1), rewards=[{"output": 4, "ms": 500, "count": 2, "gap_ms": 300, "event": "reach"}]),
    cued(("trial_start", 0, 2), ("target", 3.5, "right"), ("cue_go", 3.9, None), ("reach_wrong", 5.5, "left"),
         ("trial_end", 5.5, 2)),
    cued(("trial_start", 0, 3), ("early_touch", 3.2, "the apple moved 4.0 cm"), ("trial_end", 3.2, 3)),
    cued(("trial_start", 0, 4), ("target", 3.5, "left"), ("cue_go", 3.8, None), ("stop_requested", 4.5, None),
         ("trial_end", 4.5, 4)),
]
STARTS = [T0, T0 + 11.0, T0 + 23.5, T0 + 33.0]        # uneven, as real trials are


def write_run(folder: Path) -> Path:
    folder.mkdir()
    for k, (t, m) in enumerate(zip(STARTS, TRIALS), start=1):
        stem = folder / f"robot_trajectory_{k:03d}"
        stem.with_suffix(".csv").write_text("t_wall,x,y,z\n" + "".join(f"{t + i},0,0,1\n" for i in range(7)))
        stem.with_suffix(".meta.json").write_text(json.dumps(
            {**m, "trial_index": k, "events": [{"event": e, "t_wall": t + dt, "arg": a} for e, dt, a in m["events"]]}))
    return folder


def exported(run: Path, **kw):
    """(trials table, the file's units table or None, acquisition names) of an export, valid against the schema."""
    from pynwb import NWBHDF5IO, validate
    out = run.parent / "session.nwb"
    nx.export(str(run), str(out), nx.Metadata(subject_id="M1"), **kw)
    assert validate(path=str(out)) == []
    with NWBHDF5IO(str(out), "r") as io:
        f = io.read()
        return f.trials.to_dataframe(), None if f.units is None else f.units.to_dataframe(), set(f.acquisition)


def check_outcomes(trials, start):
    """The outcome columns of TRIALS, with the run's first trial_start at `start` on the file's clock."""
    at = [start + t - T0 for t in STARTS]
    nan = float("nan")
    assert list(trials["go_time"]) == pytest.approx([at[0] + 3.8654321, at[1] + 3.9, nan, at[3] + 3.8], abs=1e-5, nan_ok=True)
    assert list(trials["outcome_time"]) == pytest.approx([at[0] + 5, at[1] + 5.5, at[2] + 3.2, at[3] + 4.5], abs=1e-5)
    assert list(trials["outcome"]) == ["reach", "reach_wrong", "early_touch", "stop_requested"]
    assert list(trials["success"]) == pytest.approx([1, 0, 0, nan], nan_ok=True)
    assert list(trials["target"]) == ["left", "right", "", "left"]
    assert list(trials["n_rewards"]) == [1, 0, 0, 0]
    assert list(trials["reward_ms"]) == [1000, 0, 0, 0]


def test_trials_table_says_how_each_trial_went(tmp_path):
    check_outcomes(exported(write_run(tmp_path / "run"))[0], start=0.0)


def test_outcome_comes_from_the_csv_when_the_sidecar_is_unreadable(tmp_path):
    run = tmp_path / "run"
    run.mkdir()
    (run / "robot_trajectory_001.meta.json").write_text('{"experiment": "move_hor')
    (run / "robot_trajectory_001.csv").write_text(
        "t_wall,x,y,z,event,event_arg\n" + "".join(f"{T0 + i},0,0,1,{e},\n" for i, e in enumerate(
            ["trial_start", "", "cue_go", "reach", "trial_end"])))
    trial = exported(run)[0].iloc[0]
    assert (trial["go_time"], trial["outcome_time"], trial["outcome"], trial["success"]) == (2.0, 3.0, "reach", 1.0)
    assert np.isnan(trial["n_rewards"]) and np.isnan(trial["reward_ms"])        # not known, so not 0


class FakeNsp:
    """What nwb_export reads of neo's BlackrockRawIO: one 1 kHz stream with a neural channel and the two sync
    inputs, and one online unit. The run's first trial_start is LEAD seconds into the recording."""
    LEAD, RATE, N = 2.0, 1000.0, 45_000
    filename = "fake.ns2"
    raw_annotations = {"blocks": [{"rec_datetime": dt.datetime(2026, 12, 1, tzinfo=dt.timezone.utc)}]}

    def __init__(self):
        channels = [("chan1", "1", "uV"), ("ainp2", "258", "V"), ("ainp3", "259", "V")]
        self.header = {
            "nb_segment": [1], "signal_streams": [{"id": "2", "name": "nsx2"}], "event_channels": [],
            "spike_channels": [{"name": "ch1#0"}],
            "signal_channels": [{"name": n, "id": i, "units": u, "stream_id": "2", "sampling_rate": self.RATE,
                                 "gain": 1.0, "offset": 0.0} for n, i, u in channels]}
        self.x = np.zeros((self.N, 3), dtype=np.int16)
        for t, m in zip(STARTS, TRIALS):
            for line, token in ((1, "trial_start"), (2, "trial_end")):
                at = next(s for e, s, _ in m["events"] if e == token)
                i = round((self.LEAD + t - T0 + at) * self.RATE)
                self.x[i:i + 500, line] = 5

    def get_signal_t_start(self, block, seg, stream):
        return 0.0

    def get_signal_size(self, block, seg, stream):
        return self.N

    def get_analogsignal_chunk(self, block, seg, i0, i1, stream, channel_indexes):
        return self.x[i0:i1][:, channel_indexes]

    def get_spike_timestamps(self, block, seg, unit, t0, t1):
        return np.array([1000, 2000])

    def rescale_spike_timestamp(self, stamps, dtype):
        return stamps.astype(dtype) / self.RATE


@pytest.mark.parametrize("asked, n_units", [({}, 0), ({"include_spikes": True}, 1)])
def test_nsp_export_puts_outcomes_on_its_clock_and_leaves_online_spikes_out(tmp_path, monkeypatch, asked, n_units):
    monkeypatch.setattr(nx, "open_nsp", lambda path: FakeNsp())
    nsp = tmp_path / "fake.ns2"
    nsp.touch()
    trials, units, acquisition = exported(write_run(tmp_path / "run"), nsp_path=str(nsp), **asked)
    check_outcomes(trials, start=FakeNsp.LEAD)
    assert acquisition == {"ElectricalSeries_nsx2", "AnalogInputs_nsx2"}       # the continuous data, either way
    assert (0 if units is None else len(units)) == n_units

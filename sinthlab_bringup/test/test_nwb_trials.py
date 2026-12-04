"""The NWB trials table (analysis/nwb_export.py) gives each trial the paradigm trials.csv gives it, and keeps
the sidecar as written. A real write, read back and validated; skipped where pynwb is not installed (CI).

    python3 -m pytest sinthlab_bringup/test
"""
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(ROOT / "analysis"))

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

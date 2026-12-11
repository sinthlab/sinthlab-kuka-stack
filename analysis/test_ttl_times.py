"""Tests for ttl_times.py's robot side (the sidecars), without neo or a recording.

    python3 -m pytest analysis/test_ttl_times.py
"""
import json
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))


def _stand_in(package, *modules, **names):
    """Stand-ins for what the robot side does not use (CI installs neither neo nor matplotlib)."""
    try:
        for m in modules:
            __import__(m)
    except ImportError:
        sys.modules[package] = types.ModuleType(package)
        for m in modules:
            sys.modules[m] = types.SimpleNamespace(**names)


_stand_in("neo", "neo.rawio", BlackrockRawIO=None)            # the NSP reader
_stand_in("matplotlib", "matplotlib.dates", "matplotlib.pyplot")   # the plot
import ttl_times  # noqa: E402


def test_a_reward_stop_cancelled_before_its_first_pulse_is_not_a_reward_time(tmp_path):
    side = {"events": [{"event": "trial_start", "t_wall": 1.0}, {"event": "trial_end", "t_wall": 9.0}],
            "rewards": [{"t_wall": 2.0, "count": 3},                                   # whole burst
                        {"t_wall": 3.0, "count": 3, "issued": 1, "cancelled": 2},      # cut after one
                        {"t_wall": 4.0, "count": 2, "issued": 0, "cancelled": 2},      # queued, never sent
                        {"t_wall": 5.0, "ms": 500}]}                                   # before bursts existed
    (tmp_path / "robot_trajectory_1.meta.json").write_text(json.dumps(side))
    got = ttl_times.robot_pulses(str(tmp_path))
    assert list(got["reward"]) == [2.0, 3.0, 5.0]
    assert list(got["trial_start"]) == [1.0] and list(got["trial_end"]) == [9.0]


def test_a_sidecar_cut_short_falls_back_to_the_csv_and_a_cut_last_row_is_skipped(tmp_path, capsys):
    """Review B5: one half-written sidecar used to stop the whole listing (json.load raised)."""
    good = {"events": [{"event": "trial_start", "t_wall": 1.0}, {"event": "trial_end", "t_wall": 9.0}]}
    (tmp_path / "robot_trajectory_1.meta.json").write_text(json.dumps(good))
    (tmp_path / "robot_trajectory_2.meta.json").write_text('{"events": [{"event": "trial_st')
    (tmp_path / "robot_trajectory_2.csv").write_text(
        "t_wall,x,event,event_arg\n11.0,0,trial_start,2\n12.0,0,,\n19.0,0,trial_end,2\n19.01,0")
    got = ttl_times.robot_pulses(str(tmp_path))
    assert list(got["trial_start"]) == [1.0, 11.0] and list(got["trial_end"]) == [9.0, 19.0]
    assert "robot_trajectory_2.meta.json unreadable" in capsys.readouterr().out


def test_a_queued_reward_is_listed_at_its_pulse_not_at_its_mark(tmp_path):
    """Review B11: a reward a sequenced queue held back (delay_ms) was listed when it was earned."""
    side = {"events": [{"event": "trial_start", "t_wall": 1.0}, {"event": "trial_end", "t_wall": 9.0}],
            "rewards": [{"t_wall": 2.0, "count": 1},
                        {"t_wall": 2.5, "count": 1, "delay_ms": 800.0},                    # queued behind the first
                        {"t_wall": 3.0, "count": 2, "delay_ms": 1300.0, "issued": 1, "cancelled": 1}]}
    (tmp_path / "robot_trajectory_1.meta.json").write_text(json.dumps(side))
    assert list(ttl_times.robot_pulses(str(tmp_path))["reward"]) == [2.0, 3.3, 4.3]

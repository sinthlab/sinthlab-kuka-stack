"""Tests for ttl_times.py's robot side (the sidecars), without neo or a recording.

    python3 -m pytest analysis/test_ttl_times.py
"""
import json
import sys
import types
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
if "neo" not in sys.modules:                                   # only the NSP reader needs it
    try:
        import neo.rawio  # noqa: F401
    except ImportError:
        sys.modules["neo"] = types.ModuleType("neo")
        sys.modules["neo.rawio"] = types.SimpleNamespace(BlackrockRawIO=None)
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

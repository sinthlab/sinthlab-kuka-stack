"""helpers/reward_timing.py: the dashboard's warning for a reward that ends close to, or after, the next go cue.

    python3 -m pytest sinthlab_bringup/test/test_reward_timing.py
"""
import json
import shutil
import subprocess
from pathlib import Path

import pytest

from orchestrator_harness import Run
from sinthlab_bringup.helpers import reward_timing as rt
from sinthlab_bringup.helpers import tasks
from test_launch_identity import dash, go  # noqa: F401  (dash: the dashboard, its launches faked)

params = pytest.importorskip("params")
ex = pytest.importorskip("experiments")
PARAMS_JS = Path(__file__).resolve().parents[2] / "experiment_ctrl_gui" / "static" / "params.js"
LONG = {"reward_pulse.count": 3, "reward_pulse.pulse_ms": 500, "reward_pulse.gap_ms": 2000}   # the rig, 2026-12-15

# Cued Reaches Horizontal's poses on main that day, so a pose changed since in its YAML does not change these times.
# The tests that take a task's own poses use a reward far longer than any of its moves (VERY_LONG).
START, PARK = [1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 2.0], [-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]
POSES = {"move_to_start.target_joint_position": START, "move_to_park.target_joint_position": PARK}
VERY_LONG = {**LONG, "reward_pulse.count": 10}      # 23 s


def values(key, **changes):
    poses = POSES if key == "move_horizontal" else {}
    return {**params.ExperimentParams(ex.BY_KEY[key]).defaults, **poses, **changes}


def test_a_burst_lasts_from_the_first_opening_to_the_last_closing():
    assert rt.burst_sec(LONG) == pytest.approx(5.5)
    assert rt.burst_sec({**LONG, "reward_pulse.count": 1}) == pytest.approx(0.5)      # one pulse: no gap


@pytest.mark.parametrize("move, start, end, scale, ruckig", [
    # Ruckig's own durations for Cued Reaches Horizontal's moves (ruckig 0.19.4; it is not installed here).
    ("move_to_park", START, PARK, 1.25, 0.98), ("move_to_start", PARK, START, 0.7, 2.70)])
def test_a_move_takes_what_ruckig_plans(move, start, end, scale, ruckig):
    assert rt.move_sec(values("move_horizontal"), move, start, end, scale) == pytest.approx(ruckig, abs=0.01)


def test_a_joint_move_by_hand():
    assert rt.joint_sec(0.0, 1.0, 1.0, 1.0) == 0.0
    assert rt.joint_sec(10.0, 1.0, 1.0, 1.0) == pytest.approx(12.0)        # ramps of 2 s, each covering 1; 8 at speed 1
    assert rt.joint_sec(0.25, 1.0, 10.0, 1.0) == pytest.approx(2.0)        # never reaches v: 4 jerk phases of 0.5 s
    assert rt.joint_sec(-10.0, 1.0, 1.0, 1.0) == rt.joint_sec(10.0, 1.0, 1.0, 1.0)


def test_the_rigs_long_reward_is_warned_about_and_the_usual_ones_are_not():
    text = rt.warning("move_horizontal", values("move_horizontal", **LONG))
    assert "ends close to the next go cue" in text and "5.5 s" in text and "about 6.7 s" in text
    for t in tasks.TASKS:
        assert rt.warning(t.key, values(t.key)) == "", t.key
        assert rt.warning(t.key, values(t.key, **{"reward_pulse.count": 3})) == "", t.key       # 3 x 500 ms, 300 ms gaps


def test_a_reward_past_the_go_cue_says_so():
    assert "would still be going at the next go cue" in rt.warning(
        "move_horizontal", values("move_horizontal", **{**LONG, "reward_pulse.count": 5}))


def test_it_follows_the_settings_between_the_reward_and_the_go_cue():
    for name in ("move_to_park.hold_sec", "quiet_window_sec", "force_release.snatch_after_sec"):
        v = values("move_horizontal", **LONG)
        assert rt.warning("move_horizontal", {**v, name: v[name] + 2.0}) == "", name
    assert "would still be going at" in rt.warning("move_horizontal", values("move_horizontal", **LONG,
                                                                             **{"move_to_park.hold_sec": 0.0}))


def test_none_where_no_go_cue_follows():
    assert rt.warning("forage", values("forage", **VERY_LONG)) == ""        # it waits for them
    assert rt.warning("free_move", values("free_move", **VERY_LONG, session_sec=0.0)) == ""        # until Stop
    assert rt.warning("free_move", values("free_move", **VERY_LONG, session_sec=60.0))
    for key, mode in (("free_move", "each_move"), ("reach_map", "each_move"), ("reach_map", "new_best")):
        v = values(key, **VERY_LONG, **{"session_sec": 60.0, "long_move.reward": mode})
        assert rt.warning(key, v) == "", (key, mode)                        # queued: the next session waits


@pytest.mark.parametrize("key", [t.key for t in tasks.TASKS])
def test_queued_is_what_the_tasks_runner_does(key, monkeypatch):
    assert rt.queued(key, values(key)) is Run(monkeypatch, key).node.task.reward_events()[1]


@pytest.mark.parametrize("mode", ["session", "each_move"])
def test_free_moves_rewards_are_queued_only_for_movements(mode, monkeypatch):
    run = Run(monkeypatch, "free_move", {"long_move.reward": mode})
    assert rt.queued("free_move", {"long_move.reward": mode}) is run.node.task.reward_events()[1] is (mode != "session")


def test_the_dashboard_warns_from_the_values_waiting_for_the_next_trial(dash):  # noqa: F811
    assert dash.state()["reward_warning"] == ""                                    # nothing runs
    go(dash, key="move_horizontal")
    live = {"reward_pulse.count": 1, "reward_pulse.pulse_ms": 500, "reward_pulse.gap_ms": 2000}
    status = {"experiment": "move_horizontal", "_rx": 4e9, "live": live, "pending": {}}
    dash.status_box["value"] = status
    assert dash.state()["reward_warning"] == ""
    dash.status_box["value"] = {**status, "pending": {"reward_pulse.count": 10}}    # before the next trial starts
    assert "23.0 s" in dash.state()["reward_warning"]


@pytest.mark.skipif(shutil.which("node") is None, reason="Node is not installed")
@pytest.mark.parametrize("status, shown", [
    (None, 1), ({"live": {"reward_pulse.count": 2}, "pending": {}}, 2),
    ({"live": {"reward_pulse.count": 1}, "pending": {"reward_pulse.count": 3}}, 3),      # raised: the gap shows at once
    ({"live": {"reward_pulse.count": 3}, "pending": {"reward_pulse.count": 1}}, 1)])
def test_the_page_takes_the_pulses_waiting_for_the_next_trial(status, shown):
    script = f"""
const src = require("fs").readFileSync({json.dumps(str(PARAMS_JS))}, "utf8");
const nextValue = new Function(src.match(/function nextValue[\\s\\S]*?\\n}}/)[0] + "; return nextValue;")();
console.log(nextValue({{ name: "reward_pulse.count", value: 1 }}, {json.dumps(status)}));
"""
    out = subprocess.run(["node", "-e", script], check=True, capture_output=True, text=True).stdout
    assert int(out) == shown

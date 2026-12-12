"""The robot-to-NSP clock fit (nwb_export.align), on synthetic sync edges: no pynwb, neo or recording needed.

The fit must either be right to the millisecond or refuse: a fit off by whole trials still looks clean (every
edge matched, sub-millisecond residuals), so nothing downstream would catch it.

    python3 -m pytest analysis/test_nwb_align.py
"""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import nwb_export as nx  # noqa: E402

T0 = 1.7e9                       # the run's first trial_start, wall clock
OFFSET = -T0 + 5.0               # t_nsp = t_wall + OFFSET: the NSP started recording 5 s before the run


def run(n=60, period=75.0, period_jitter=2.0, seed=0):
    """A run's trial_start / trial_end times (wall clock)."""
    rng = np.random.default_rng(seed)
    starts = T0 + np.cumsum(np.r_[0, period + rng.normal(0, period_jitter, n - 1)])
    ends = starts + 0.9 * period + rng.normal(0, period_jitter, n)
    return {"trial_start": starts, "trial_end": ends}


def edges(robot, first=0, last=None, drift_ppm=0.0, seed=1):
    """The NSP's rising edges for trials first..last-1 of the run: the same moments on the NSP clock, plus a
    couple of ms of pulse latency with its jitter."""
    rng = np.random.default_rng(seed)
    out = {}
    for line, t in robot.items():
        t = t[first:last]
        out[line] = (1 + drift_ppm * 1e-6) * t + OFFSET + rng.normal(0.002, 0.0005, len(t))
    return out


def error_ms(sync, robot):
    """How far the fit puts the run's trial starts from where they truly are on the NSP clock [ms], worst."""
    truth = edges(robot)["trial_start"]
    return float(np.max(np.abs(sync.nsp_time(robot["trial_start"]) - truth)) * 1e3)


def test_a_whole_run_aligns_to_the_millisecond():
    robot = run()
    sync = nx.align(robot, edges(robot))
    assert sync.summary()["matched"] == {"trial_start": 60, "trial_end": 60}
    assert sync.rms_ms < 1.0 and error_ms(sync, robot) < 3.0


def test_clock_drift_is_fitted():
    robot = run(n=100)
    sync = nx.align(robot, edges(robot, drift_ppm=40.0))
    assert sync.summary()["drift_ppm"] == pytest.approx(40.0, abs=1.0)


@pytest.mark.parametrize("jitter", [0.02, 0.3])
def test_nsp_started_late_on_regular_trials_is_not_shifted_by_whole_trials(jitter):
    """The reviewer's case (B1): Central started after trial 25 and trials are nearly equal in length. The old
    search tried only the run's first 20 events, none of which the NSP has, and settled 18 trials off."""
    robot = run(period_jitter=jitter)
    sync = nx.align(robot, edges(robot, first=25))
    assert sync.summary()["matched"] == {"trial_start": 35, "trial_end": 35}
    assert error_ms(sync, robot) < 3.0
    assert sync.unmatched_robot == {"trial_start": 25, "trial_end": 25}      # before the recording: allowed


def test_nsp_stopped_early_aligns_and_leaves_the_rest_unmatched():
    robot = run()
    sync = nx.align(robot, edges(robot, last=40))
    assert error_ms(sync, robot) < 3.0 and sync.unmatched_robot == {"trial_start": 20, "trial_end": 20}


def test_another_runs_pulses_in_the_same_recording_are_ignored():
    """Central left recording across several runs: the other runs' edges are outside this run's span."""
    robot = run(n=30)
    nsp = edges(robot)
    other_before, other_after = run(n=10, seed=5), run(n=10, seed=6)
    for line in nsp:
        nsp[line] = np.sort(np.r_[other_before[line] - 1500 + OFFSET, nsp[line],
                                  other_after[line] + 3000 + OFFSET])
    sync = nx.align(robot, nsp)
    assert sync.summary()["matched"] == {"trial_start": 30, "trial_end": 30} and error_ms(sync, robot) < 3.0


def test_trials_too_regular_to_place_are_refused():
    """Trial lengths equal to within the pulses' own jitter, and the recording lacks the first trials: the run
    shifted by one trial lines up as well as the truth, so the export refuses rather than guess."""
    robot = run(period_jitter=0.0005)
    with pytest.raises(nx.ExportError, match="two alignments"):
        nx.align(robot, edges(robot, first=25))


def test_regular_trials_recorded_whole_pair_one_to_one_and_stand():
    """The same regular trials with the whole run recorded: only the true alignment pairs every robot event with
    every edge, so it stands."""
    robot = run(period_jitter=0.0005)
    sync = nx.align(robot, edges(robot))
    assert sync.summary()["matched"] == {"trial_start": 60, "trial_end": 60} and error_ms(sync, robot) < 3.0
    assert sync.runner_up and sync.runner_up["matched"] < 120


def test_a_wall_clock_step_mid_run_is_refused():
    """The host clock stepped 0.4 s (NTP) after trial 80: the old fit matched the first 80 trials, left the
    rest unmatched without a word, and put them 0.4 s off."""
    robot = run(n=100, period=12.0)
    nsp = edges(robot)
    for line in robot:
        robot[line] = robot[line] + np.where(np.arange(100) >= 80, 0.4, 0.0)
    with pytest.raises(nx.ExportError, match=r"no sync edge .* in a row from 9\d\d\.\d s, which looks like the "
                                             r"robot's wall clock stepping.*use it only if"):
        nx.align(robot, nsp)


def test_a_lost_pulse_is_refused_by_default_and_named_as_isolated():
    robot = run()
    nsp = edges(robot)
    nsp["trial_end"] = np.delete(nsp["trial_end"], 30)
    with pytest.raises(nx.ExportError, match=r"1 robot event.*each one isolated, which looks like lost pulses.*--allow-missing 1 writes"):
        nx.align(robot, nsp)


def test_allow_missing_lets_lost_pulses_through_and_lists_them():
    robot = run()
    nsp = edges(robot)
    nsp["trial_end"] = np.delete(nsp["trial_end"], 30)
    nsp["trial_start"] = np.delete(nsp["trial_start"], 45)
    with pytest.raises(nx.ExportError, match="2 robot event"):
        nx.align(robot, nsp, allow_missing=1)
    sync = nx.align(robot, nsp, allow_missing=2)
    assert error_ms(sync, robot) < 3.0
    missing = sync.summary()["missing_robot_events"]
    assert [(e["line"], e["t_wall"]) for e in missing] == [("trial_end", robot["trial_end"][30]),
                                                           ("trial_start", robot["trial_start"][45])]
    assert missing[0]["s_from_start"] == pytest.approx(robot["trial_end"][30] - T0, abs=1e-3)


def test_a_clean_run_lists_nothing_missing():
    robot = run()
    assert nx.align(robot, edges(robot), allow_missing=5).summary()["missing_robot_events"] == []


def test_a_recording_from_another_run_is_refused():
    robot = run()
    with pytest.raises(nx.ExportError):
        nx.align(robot, edges(run(seed=9)))


def test_no_edges_is_refused():
    with pytest.raises(nx.ExportError, match="no sync edges"):
        nx.align(run(), {"trial_start": np.array([]), "trial_end": np.array([])})


def test_a_long_run_is_quick():
    """Two thousand trials a line against two thousand edges: the offset search is vectorised."""
    import time
    robot = run(n=2000, period=5.0, period_jitter=0.5)
    t = time.perf_counter()
    sync = nx.align(robot, edges(robot, first=100))
    assert time.perf_counter() - t < 5.0 and error_ms(sync, robot) < 3.0

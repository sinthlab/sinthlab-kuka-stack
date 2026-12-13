"""Rewards of several pulses (reward_pulse.count / gap_ms): helpers/experiment_control.py sends them, and
trials.csv counts them.

    python3 -m pytest sinthlab_bringup/test
"""
import json
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from sinthlab_bringup.helpers import live_params, outcome_tables as ot
from sinthlab_bringup.helpers.experiment_control import ExperimentControl

ROOT = Path(__file__).resolve().parents[2]


class FakePulser:
    def __init__(self):
        self.sent = []

    def pulse(self, output, ms, token):
        self.sent.append((time.monotonic(), output, ms, token))


class Log:
    def info(self, *a, **k):
        pass

    warn = error = info


def control(reward):
    c = ExperimentControl.__new__(ExperimentControl)     # no ROS: only on_event
    c._nsp, c._nsp_enabled, c._log = FakePulser(), False, Log()
    c._reward, c._reward_events, c._trial = reward, ("reach",), 0
    c._sequence_rewards = False
    c._init_rewards()
    c._set_phase = lambda phase, arg=None: None
    return c


def test_a_single_pulse_reward():
    c = control((4, 120, 1, 300))
    assert c.on_event("reach", "left") == {"output": 4, "ms": 120, "count": 1, "gap_ms": 300, "burst": 1}
    assert [s[1:3] for s in c._nsp.sent] == [(4, 120)]
    assert c.on_event("reach_wrong", "left") is None


def test_a_burst_is_spaced_by_width_plus_gap():
    c = control((4, 50, 3, 100))
    t0 = time.monotonic()
    r = c.on_event("reach", "left")
    assert r == {"output": 4, "ms": 50, "count": 3, "gap_ms": 100, "burst": 1}
    time.sleep(0.45)
    times = [s[0] - t0 for s in c._nsp.sent]
    assert len(times) == 3 and all(s[2] == 50 for s in c._nsp.sent)
    assert times[1] == pytest.approx(0.15, abs=0.04) and times[2] == pytest.approx(0.30, abs=0.04)


def test_checkpoint_and_goal_pulses_do_not_overlap(monkeypatch):
    c = control((4, 500, 1, 300))
    c.set_reward_events(("checkpoint", "goal"), sequence=True)
    now = [10.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    scheduled = []

    class Timer:
        def __init__(self, delay, callback, args):
            self.delay, self.callback, self.args = delay, callback, args

        def start(self):
            scheduled.append(self)

        def is_alive(self):
            return True

    monkeypatch.setattr("threading.Timer", Timer)
    c.on_event("checkpoint", 0)
    now[0] += 0.2
    second = c.on_event("checkpoint", 1)
    goal = c.on_event("goal")
    assert [s[-1] for s in c._nsp.sent] == ["reward on checkpoint"]
    assert second["delay_ms"] == 600.0
    assert goal["delay_ms"] == 1400.0
    assert [timer.delay for timer in scheduled] == pytest.approx([0.6, 1.4])
    for timer in scheduled:
        timer.callback(*timer.args)
    assert [s[-1] for s in c._nsp.sent] == [
        "reward on checkpoint", "reward on checkpoint", "reward on goal",
    ]


def test_trials_csv_counts_every_pulse():
    meta = {"experiment": "move_horizontal", "trial_index": 1,
            "events": [{"event": "reach", "arg": "left", "t_wall": 1.0}],
            "rewards": [{"output": 4, "ms": 50, "count": 3, "gap_ms": 300}]}
    row = ot.trial_row(meta)
    assert (row["n_rewards"], row["reward_pulses"], row["reward_ms"]) == (1, 3, 150)
    old = dict(meta, rewards=[{"output": 4, "ms": 500}])                    # recorded before bursts existed
    assert (ot.trial_row(old)["reward_pulses"], ot.trial_row(old)["reward_ms"]) == (1, 500)


def test_burst_settings_are_live_with_limits():
    assert live_params.is_live("colour_rule", "reward_pulse.count")
    assert live_params.is_live("maze_gen", "reward_pulse.gap_ms")
    assert live_params.check_value("reward_pulse.count", 3) is None
    assert live_params.check_value("reward_pulse.count", 0) is not None
    assert live_params.check_value("reward_pulse.gap_ms", 50) is not None


def test_every_config_has_the_burst_settings():
    import yaml
    for f in sorted((ROOT / "sinthlab_bringup" / "config").glob("*.yaml")):
        doc = yaml.safe_load(f.read_text()) or {}
        for node in doc.values():
            rp = ((node or {}).get("ros__parameters") or {}).get("reward_pulse")
            if rp is not None:
                assert rp.get("count") == 1 and rp.get("gap_ms") == 300, f.name


# ---------------------------------------------------------------- Stop and Pause cut bursts short
class Timers:
    """threading.Timer under the test's control: nothing fires until fire() says so. fire(cancelled=True) also
    runs timers Stop cancelled, as when a timer thread was already past its wait when Stop arrived."""

    def __init__(self, monkeypatch):
        self.made = []
        timers = self

        class Timer:
            def __init__(self, delay, callback, args):
                self.delay, self.callback, self.args, self.cancelled = delay, callback, args, False

            def start(self):
                timers.made.append(self)

            def cancel(self):
                self.cancelled = True

        monkeypatch.setattr("threading.Timer", Timer)

    def fire(self, n=None, cancelled=False):
        due = [t for t in self.made if cancelled or not t.cancelled][:n]
        for t in due:
            self.made.remove(t)
            t.callback(*t.args)


def stoppable(reward, monkeypatch):
    """A control whose Stop and Pause work without ROS: a stop hook that just records it ran, and the
    cancelled bursts as the recorder would receive them."""
    c = control(reward)
    c._stopped = c._held = c._paused = False
    c._stop_hooks, c._reward_wait, c._resume_fn, c._pause_note = [], None, None, None
    c._publish = lambda: None
    hooks, cut = [], []
    c.on_stop_request(lambda: hooks.append(c.stop_token()))
    c.on_rewards_cancelled(cut.extend)
    return c, Timers(monkeypatch), hooks, cut


def call(fn):
    return fn(None, SimpleNamespace(success=None, message=""))


def test_stop_cancels_the_rest_of_an_ordinary_burst(monkeypatch):
    """A three-pulse reach: the first pulse goes at once; Stop is accepted before the other two."""
    c, timers, hooks, cut = stoppable((4, 100, 3, 100), monkeypatch)
    assert c.on_event("reach", "left")["count"] == 3
    assert len(c._nsp.sent) == 1 and [t.delay for t in timers.made] == pytest.approx([0.2, 0.4])
    assert call(c._on_stop).success and hooks == ["stop_requested"]
    assert all(t.cancelled for t in timers.made)
    timers.fire(cancelled=True)                           # a timer that lost the race to Stop
    assert len(c._nsp.sent) == 1
    assert cut == [{"burst": 1, "event": "reach", "count": 3, "issued": 1, "cancelled": 2}]


def test_a_pulse_commanded_before_stop_counts_and_repeated_stops_change_nothing(monkeypatch):
    c, timers, hooks, cut = stoppable((4, 100, 3, 100), monkeypatch)
    c.on_event("reach", "left")
    timers.fire(1)                                        # pulse 2 won the race: commanded before Stop
    call(c._on_stop)
    call(c._on_stop)                                      # again: nothing left to cancel, nothing reported twice
    timers.fire(cancelled=True)
    assert [s[-1] for s in c._nsp.sent] == ["reward on reach", "reward 2/3 on reach"]
    assert cut == [{"burst": 1, "event": "reach", "count": 3, "issued": 2, "cancelled": 1}]
    assert not c.pays("reach") and c.on_event("reach", "right") is None and len(c._nsp.sent) == 2


def test_a_completed_burst_is_not_reported_at_stop(monkeypatch):
    c, timers, hooks, cut = stoppable((4, 100, 3, 100), monkeypatch)
    c.on_event("reach", "left")
    timers.fire()
    call(c._on_stop)
    assert len(c._nsp.sent) == 3 and cut == [] and c._bursts == {}


def test_stop_cancels_a_sequenced_queue_and_keeps_its_spacing_until_then(monkeypatch):
    c, timers, hooks, cut = stoppable((4, 500, 2, 300), monkeypatch)
    c.set_reward_events(("zone",), sequence=True)
    now = [10.0]
    monkeypatch.setattr(time, "monotonic", lambda: now[0])
    first, second = c.on_event("zone", 0), c.on_event("zone", 1)
    assert "delay_ms" not in first and second["delay_ms"] == 1600.0
    assert [t.delay for t in timers.made] == pytest.approx([0.8, 1.6, 2.4])      # never overlapping
    timers.fire(1)
    now[0] += 1.0
    call(c._on_stop)
    timers.fire(cancelled=True)
    assert len(c._nsp.sent) == 2 and c._reward_ready_at == 11.0
    assert cut == [{"burst": 2, "event": "zone", "count": 2, "issued": 0, "cancelled": 2}]


def test_pause_lets_an_earned_burst_finish_and_stop_while_paused_cuts_it(monkeypatch):
    c, timers, hooks, cut = stoppable((4, 100, 3, 100), monkeypatch)
    c.on_event("reach", "left")
    assert call(c._on_pause).success and hooks == ["paused"]
    assert not any(t.cancelled for t in timers.made)
    timers.fire(1)
    assert len(c._nsp.sent) == 2 and cut == []
    call(c._on_stop)                                      # Stop during the pause ends the run
    timers.fire(cancelled=True)
    assert len(c._nsp.sent) == 2 and cut[0]["issued"] == 2 and cut[0]["cancelled"] == 1


def parkable(reward, monkeypatch):
    """stoppable() with Park now's hooks too (the orchestrator's _park_now), recorded as `park_now`."""
    c, timers, hooks, cut = stoppable(reward, monkeypatch)
    c._park_hooks = []
    c.on_park_now(lambda: hooks.append("park_now"))
    return c, timers, hooks, cut


def test_park_now_cuts_the_rest_of_a_burst_but_pays_after_resume(monkeypatch):
    """Zach (2026-12-13): Park now stops the reward in progress; unlike Stop it refuses nothing after Resume."""
    c, timers, hooks, cut = parkable((4, 100, 3, 100), monkeypatch)
    c.on_event("reach", "left")
    res = call(c._on_park_now)
    assert res.success and hooks == ["park_now"] and "(2 reward pulse(s) cut)" in res.message
    assert c._paused and all(t.cancelled for t in timers.made)
    timers.fire(cancelled=True)                           # a timer that lost the race to Park now
    assert len(c._nsp.sent) == 1
    assert cut == [{"burst": 1, "event": "reach", "count": 3, "issued": 1, "cancelled": 2}]
    c._held = True                                        # parked; Resume, and the next trial's reward is paid
    c.begin_trial = lambda fn: None
    c._resume_fn = lambda: None
    assert call(c._on_resume).success and not c._paused
    assert c.pays("reach") and c.on_event("reach", "right")["count"] == 3 and len(c._nsp.sent) == 2


def test_park_now_while_paused_at_park_still_cuts_the_burst(monkeypatch):
    """Pause let the burst run on; Park now at park stops it there, with nothing else to do."""
    c, timers, hooks, cut = parkable((4, 100, 3, 100), monkeypatch)
    c.on_event("reach", "left")
    call(c._on_pause)
    c._held = True
    timers.fire(1)
    res = call(c._on_park_now)
    assert res.message == "already holding at park (1 reward pulse(s) cut)" and hooks == ["paused"]
    timers.fire(cancelled=True)
    assert len(c._nsp.sent) == 2 and cut[0]["issued"] == 2 and cut[0]["cancelled"] == 1


def test_park_now_with_no_reward_running_cuts_nothing(monkeypatch):
    c, timers, hooks, cut = parkable((4, 100, 3, 100), monkeypatch)
    res = call(c._on_park_now)
    assert res.message == "parking now; then holding at park until Resume" and cut == []


def test_park_now_drops_the_wait_for_queued_rewards_and_holds(monkeypatch):
    """Between trials, the next one waiting for a sequenced queue: Park now cuts the queue and holds at once."""
    c, timers, hooks, cut = parkable((4, 500, 2, 300), monkeypatch)
    c.set_reward_events(("zone",), sequence=True)
    c.on_event("zone", 0)
    dropped = []
    c._node = SimpleNamespace(destroy_timer=dropped.append)
    c._reward_wait, c._reward_wait_fn = "wait", (lambda: None)
    res = call(c._on_park_now)
    assert dropped == ["wait"] and c._held and hooks == []
    assert res.message.startswith("holding at park until Resume") and cut[0]["cancelled"] == 1


def test_the_lock_orders_a_real_timer_against_stop():
    """A real timer thread whose wait is over but which has not yet taken the lock: Stop wins, nothing sent."""
    import threading
    c = control((4, 10, 2, 100))
    c._stopped = c._held = c._paused = False
    c._reward_lock.acquire()
    try:
        burst = {"id": 99, "event": "reach", "count": 2, "issued": 1}
        c._bursts[99] = burst
        t = threading.Thread(target=c._fire_pulse, args=(burst, c._reward_epoch, 4, 10, "reward 2/2 on reach"))
        t.start()
        time.sleep(0.05)                                   # the timer thread now waits on the lock
        c._reward_epoch += 1                               # what Stop does under the lock
    finally:
        c._reward_lock.release()
    t.join(1.0)
    assert c._nsp.sent == [] and burst["issued"] == 1


def test_stop_is_read_under_the_lock_a_reward_waits_for():
    """A reward event on another thread, held at the lock while Stop is accepted: it schedules nothing."""
    import threading
    c = control((4, 10, 3, 100))
    got = []
    c._reward_lock.acquire()
    try:
        t = threading.Thread(target=lambda: got.append(c.on_event("reach", "left")))
        t.start()
        time.sleep(0.05)                                   # the event now waits on the lock
        c._rewards_stopped = True                          # what Stop does under the lock
    finally:
        c._reward_lock.release()
    t.join(1.0)
    assert got == [None] and c._nsp.sent == [] and c._bursts == {}


# ---------------------------------------------------------------- the recording: scheduled vs commanded
class _Clock:
    def now(self):
        return SimpleNamespace(nanoseconds=0)


def recorder(tmp_path, on_event):
    """TrialRecorder without ROS: mark(), stop_and_save() and note_rewards_cancelled()."""
    import testkit as kit
    from sinthlab_bringup.actions.trial_recorder import TrialRecorder
    rec = TrialRecorder.__new__(TrialRecorder)
    node = kit.FakeNode({})
    node.get_clock = lambda: _Clock()
    rec._node, rec._experiment, rec._save_dir, rec._on_event = node, "move_horizontal", str(tmp_path), on_event
    rec._last_msg, rec._fh, rec._writer, rec._docs_written = None, None, None, False
    rec._clock_triple = lambda: None
    return rec


def begin(rec, tmp_path, trial):
    rec._active, rec._t0, rec._rows, rec._pending, rec._events = True, None, 0, [], []
    rec._path = str(tmp_path / f"robot_trajectory_{trial}.csv")
    rec._sidecar = {"experiment": "move_horizontal", "trial_index": trial, "session_id": "s1",
                    "clock_sync": {"start": None, "end": None}, "params": {"centre_out.target": "either"}}
    rec.mark("trial_start", trial)


def rows(tmp_path):
    import csv
    with (tmp_path / "trials.csv").open(newline="") as f:
        return list(csv.DictReader(f))


def test_stop_mid_trial_records_the_burst_as_cut_in_its_trial(tmp_path, monkeypatch):
    c, timers, hooks, cut = stoppable((4, 100, 3, 300), monkeypatch)
    rec = recorder(tmp_path, c.on_event)
    c.on_rewards_cancelled(rec.note_rewards_cancelled)
    begin(rec, tmp_path, 1)
    got = rec.mark("reach", "left")
    assert got["burst"] == 1 and got["count"] == 3
    call(c._on_stop)
    rec.mark("trial_end", 1)
    rec.stop_and_save()
    side = json.loads((tmp_path / "robot_trajectory_1.meta.json").read_text())
    assert {k: side["rewards"][0][k] for k in ("count", "issued", "cancelled")} == {"count": 3, "issued": 1, "cancelled": 2}
    row = rows(tmp_path)[0]
    assert (row["n_rewards"], row["reward_pulses"], row["reward_ms"], row["reward_bursts"], row["reward_gap_ms"]) == \
        ("1", "1", "100", "1/3", "300")


def test_a_burst_that_outlives_its_trial_is_corrected_there_once(tmp_path, monkeypatch):
    """The reward's trial is saved (trials.csv row: 3 pulses scheduled) and the next has begun when Stop cuts
    the burst: trial 1's sidecar and row are corrected; trial 2 gets none of it."""
    c, timers, hooks, cut = stoppable((4, 100, 3, 300), monkeypatch)
    rec = recorder(tmp_path, c.on_event)
    c.on_rewards_cancelled(rec.note_rewards_cancelled)
    begin(rec, tmp_path, 1)
    rec.mark("reach", "left")
    rec.mark("trial_end", 1)
    rec.stop_and_save()
    assert rows(tmp_path)[0]["reward_pulses"] == "3"
    begin(rec, tmp_path, 2)
    timers.fire(1)                                        # pulse 2 during trial 2's wait at park
    call(c._on_stop)
    rec.mark("stop_requested")
    rec.mark("trial_end", 2)
    rec.stop_and_save()
    one = json.loads((tmp_path / "robot_trajectory_1.meta.json").read_text())
    two = json.loads((tmp_path / "robot_trajectory_2.meta.json").read_text())
    assert (one["rewards"][0]["issued"], one["rewards"][0]["cancelled"]) == (2, 1) and "rewards" not in two
    got = rows(tmp_path)
    assert [r["trial"] for r in got] == ["1", "2"]
    assert [(r["reward_pulses"], r["reward_bursts"], r["reward_ms"]) for r in got] == [("2", "2/3", "200"), ("0", "", "0")]


def test_a_failed_rewrite_of_a_saved_sidecar_keeps_the_old_one(tmp_path, monkeypatch):
    """The saved sidecar is written to a temporary file and swapped in: a write that dies halfway leaves the
    trial's record as it was (and the warning says to rebuild), never a truncated file."""
    from sinthlab_bringup.actions import trial_recorder
    c, timers, hooks, cut = stoppable((4, 100, 3, 300), monkeypatch)
    rec = recorder(tmp_path, c.on_event)
    c.on_rewards_cancelled(rec.note_rewards_cancelled)
    begin(rec, tmp_path, 1)
    rec.mark("reach", "left")
    rec.mark("trial_end", 1)
    rec.stop_and_save()
    side = tmp_path / "robot_trajectory_1.meta.json"
    before = side.read_text()
    begin(rec, tmp_path, 2)

    def dies(obj, f, **kw):
        f.write('{"trial_index": ')
        raise OSError("disk full")

    monkeypatch.setattr(trial_recorder.json, "dump", dies)
    call(c._on_stop)
    monkeypatch.undo()
    assert side.read_text() == before and json.loads(before)["rewards"][0].get("issued") is None
    assert not list(tmp_path.glob("*.tmp"))


def test_older_sidecars_count_every_scheduled_pulse():
    base = {"experiment": "move_horizontal", "trial_index": 1, "events": []}
    burst = ot.trial_row(dict(base, rewards=[{"output": 4, "ms": 50, "count": 3, "gap_ms": 300}]))
    assert (burst["reward_pulses"], burst["reward_bursts"], burst["reward_gap_ms"]) == (3, "3/3", 300)
    single = ot.trial_row(dict(base, rewards=[{"output": 4, "ms": 500}]))       # before bursts existed
    assert (single["n_rewards"], single["reward_pulses"], single["reward_bursts"], single["reward_gap_ms"]) == (1, 1, "1/1", "")
    none = ot.trial_row(dict(base, rewards=[{"output": 4, "ms": 50, "count": 2, "gap_ms": 300, "issued": 0, "cancelled": 2}]))
    assert (none["n_rewards"], none["reward_pulses"], none["reward_ms"], none["reward_bursts"]) == (0, 0, 0, "0/2")


def test_replace_trial_refuses_what_it_cannot_match(tmp_path):
    meta = {"experiment": "move_horizontal", "trial_index": 1, "session_id": "s1", "events": [],
            "rewards": [{"output": 4, "ms": 50, "count": 3, "gap_ms": 300}]}
    assert not ot.replace_trial(tmp_path, meta)                                  # no table
    ot.append_trial(tmp_path, meta)
    assert not ot.replace_trial(tmp_path, dict(meta, session_id="other"))        # another run's trial 1
    meta["rewards"][0].update(issued=1, cancelled=2)
    assert ot.replace_trial(tmp_path, meta) and rows(tmp_path)[0]["reward_bursts"] == "1/3"
    assert not list(tmp_path.glob(".*.tmp"))


def test_replace_trial_finds_the_row_in_a_table_started_beside_an_older_one(tmp_path):
    """trials.csv was written by another code version, so this run's rows went to trials_<time>.csv."""
    import csv
    (tmp_path / "trials.csv").write_text("trial,session_id,n_rewards\n1,s0,1\n")
    meta = {"experiment": "move_horizontal", "trial_index": 1, "session_id": "s1", "events": [],
            "rewards": [{"output": 4, "ms": 50, "count": 3, "gap_ms": 300}]}
    ot.append_trial(tmp_path, meta)
    [new] = list(tmp_path.glob("trials_*.csv"))
    meta["rewards"][0].update(issued=1, cancelled=2)
    assert ot.replace_trial(tmp_path, meta)
    with new.open(newline="") as f:
        assert [r["reward_bursts"] for r in csv.DictReader(f)] == ["1/3"]
    assert (tmp_path / "trials.csv").read_text() == "trial,session_id,n_rewards\n1,s0,1\n"

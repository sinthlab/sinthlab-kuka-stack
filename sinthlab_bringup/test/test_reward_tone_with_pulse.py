"""The reward tone starts with the reward's pulse (helpers/experiment_control.py, "The reward tone goes with the
pulse"): queued just before each reward's first pulse is commanded, in the same locked step, in every task. The
exception is a reward a sequenced queue delays (a Foraging zone): its tone comes when it is earned.

Zach, 2026-12-04, after Cued Reaches: the valve clicked, then the tone came. The tone was started after the
outcome's mark (which sent the pulse), its sidecar write, trial_end's mark and sidecar write and the monitors
stopping; a paid session end played it only as the arm left, 0.5 s later.

    python3 -m pytest sinthlab_bringup/test/test_reward_tone_with_pulse.py
"""
import re
import time
from pathlib import Path
from unittest.mock import Mock

import pytest

import test_reward_burst as rb  # (a real ExperimentControl without ROS; imported before any test
import test_forage as tf  #      mocks the module out)
import test_trial_guards as guards
from sinthlab_bringup.helpers.experiment_control import REWARD_EVENTS

ROOT = Path(__file__).resolve().parents[2]

OUT = ROOT / "sinthlab_bringup/orchestrators"


class Timeline:
    """One list for the tone, the pulses and the marks, each with its time, so a test reads their order."""

    def __init__(self):
        self.items = []

    def add(self, *item):
        self.items.append((time.monotonic(), *item))

    def names(self):
        return [i[1] if i[1] != "mark" else f"mark {i[2]}" for i in self.items]

    def at(self, name):
        return next(i[0] for i in self.items if i[1] == name)


class Pulser:
    def __init__(self, timeline):
        self.timeline, self.sent = timeline, []

    def pulse(self, output, ms, token):
        self.sent.append((time.monotonic(), output, ms, token))
        self.timeline.add("pulse", token)


class Tone:
    """The reward AudioCue: start() only queues (actions/audio_cue.py); on_started is the player's START."""

    def __init__(self, timeline):
        self.timeline, self.started = timeline, []

    def start(self, *, on_started=None):
        self.timeline.add("tone")
        self.started.append(on_started)


class Log:
    def __init__(self):
        self.lines = []

    def info(self, msg, **k):
        self.lines.append(msg)

    warn = error = info


def wired(reward=(4, 120, 1, 300), events=("reach",), sequence=False):
    """A real ExperimentControl with the reward tone set, as every orchestrator's constructor does."""
    tl = Timeline()
    c = rb.control(reward)
    c._nsp, c._log = Pulser(tl), Log()
    c.set_reward_events(events, sequence=sequence)
    tone = Tone(tl)
    c.set_reward_tone(tone)
    return c, tone, tl


def free_move(monkeypatch, node, control, tone, tl):
    """A Free Move node (test_trial_guards' stand-ins) whose marks go through the real control."""
    node.control = control
    node.reward_cue = tone

    def mark(event, arg=None):
        tl.add("mark", event)
        return control.on_event(event, arg)
    node.recorder.mark = Mock(side_effect=mark)
    return node


def assert_tone_then_pulse(tl, label):
    names = tl.names()
    i = names.index("tone")
    assert names[i + 1] == "pulse" and tl.items[i + 1][2] == label      # nothing between the two
    assert names.count("tone") == 1
    assert tl.items[i + 1][0] - tl.items[i][0] < 0.005                   # well under a ms, in practice


# ---------------------------------------------------------------- the cases Zach listed
def test_a_reach_starts_the_tone_just_before_its_pulse(monkeypatch):
    """Cued Reaches: the tone is queued in the outcome's mark, just before the pulse, before trial_end and its
    sidecar write, the monitors stopping and the ring."""
    node = guards._trial_node(monkeypatch, mode="either")
    c, tone, tl = wired()
    free_move(monkeypatch, node, c, tone, tl)
    guards.reach(node, "right", True)
    assert tl.names() == ["mark reach", "tone", "pulse", "mark trial_end", "mark snatch_wait"]
    assert_tone_then_pulse(tl, "reward on reach")
    node.ring.reward.assert_called_once()
    node.wrong_cue.start.assert_not_called()


def test_a_wrong_reach_plays_the_wrong_tone_and_no_reward_tone(monkeypatch):
    node = guards._trial_node(monkeypatch, mode="either")
    c, tone, tl = wired()
    free_move(monkeypatch, node, c, tone, tl)
    guards.reach(node, "left", False)
    assert "tone" not in tl.names() and c._nsp.sent == []
    node.wrong_cue.start.assert_called_once()


@pytest.mark.parametrize("paid", [True, False])
def test_a_paid_session_end_plays_the_tone_with_its_pulse_not_as_the_arm_leaves(monkeypatch, paid):
    """Free Move with session_sec: the tone comes with the pulse at the outcome, during the
    0.5 s hold, no longer once the arm leaves. An unpaid end (Long moves, or the reward pulse off) is silent."""
    node = guards._trial_node(monkeypatch, "free_move.yaml", task="none")
    c, tone, tl = wired(None if not paid else (4, 120, 1, 300), REWARD_EVENTS)
    free_move(monkeypatch, node, c, tone, tl)
    node.on_session_over()
    if paid:
        assert tl.names()[:3] == ["mark session_end", "tone", "pulse"]
        assert_tone_then_pulse(tl, "reward on session_end")
    else:
        assert "tone" not in tl.names()
    node.on_snatch()
    node.on_switched_to_joint()                           # the arm leaves: no tone here any more
    assert tl.names().count("tone") == int(paid)
    node.wrong_cue.start.assert_not_called()


def test_an_n_choice_paid_choice_starts_the_tone_with_its_pulse(monkeypatch):
    cls = guards._free_move_node_class(monkeypatch)
    node = guards._outcome_node(cls, n_choice=True, paid=True)
    c, tone, tl = wired(events=("choice",))
    free_move(monkeypatch, node, c, tone, tl)
    guards.choose(node, "left", True)
    assert tl.names()[:3] == ["mark choice", "tone", "pulse"]
    assert_tone_then_pulse(tl, "reward on choice")
    node.wrong_cue.start.assert_not_called()
    node2 = guards._outcome_node(cls, n_choice=True, paid=False)  # a ray that did not pay: the wrong tone only
    c2, tone2, tl2 = wired(events=("choice",))
    free_move(monkeypatch, node2, c2, tone2, tl2)
    guards.choose(node2, "right", False)
    assert "tone" not in tl2.names() and c2._nsp.sent == []
    node2.wrong_cue.start.assert_called_once()


def test_a_queued_forage_zone_gets_its_tone_at_once_and_its_pulse_later(monkeypatch):
    """Two zones found close together: the second zone's pulse waits for the first reward (sequenced), but its
    tone sounds at the zone, with its white ring; the valve catches up (Zach, 2026-12-14, after the rig)."""
    timers = rb.Timers(monkeypatch)
    node, arm, ring, mon, marks, clock = tf.monitor(monkeypatch, **{"forage.n_zones": 2,
                                                                   "forage.zone_radius_m": 0.02})
    c = node.control
    tl = Timeline()
    c._nsp = Pulser(tl)
    tone = Tone(tl)
    c.set_reward_tone(tone)
    mon.pick(1)
    mon.start(lambda i: None, lambda why: None)
    z0, z1 = mon.zones
    arm.pos = z0.copy()
    tf.tick(node)
    assert tl.names() == ["tone", "pulse"]                 # zone 0: at once, together
    arm.pos = z1.copy()
    tf.tick(node)
    assert ("zone", 1) in marks and tl.names() == ["tone", "pulse", "tone"]   # zone 1: its tone now ...
    assert ring.state() == "reward"                                            # ... with its white ring
    assert [t.delay for t in timers.made] == pytest.approx([0.42], abs=0.01)   # its pulse behind zone 0's
    timers.fire()
    assert tl.names() == ["tone", "pulse", "tone", "pulse"]                    # one tone each, no second one
    assert tl.items[-1][2] == "reward on zone"


def test_a_burst_plays_one_tone_with_its_first_pulse(monkeypatch):
    timers = rb.Timers(monkeypatch)
    c, tone, tl = wired((4, 100, 3, 100))
    assert c.on_event("reach", "left")["count"] == 3
    assert tl.names() == ["tone", "pulse"]
    timers.fire()
    assert tl.names() == ["tone", "pulse", "pulse", "pulse"]
    assert [i[2] for i in tl.items[1:]] == ["reward on reach", "reward 2/3 on reach", "reward 3/3 on reach"]


# ---------------------------------------------------------------- a reward not given plays no tone
def test_no_reward_no_tone():
    c, tone, tl = wired(None)                              # a node with no reward_pulse block (an archived task)
    assert c.on_event("reach", "left") is None and tl.names() == []


def test_after_stop_no_reward_and_no_tone():
    c, tone, tl = wired()
    c._cancel_rewards("STOP")                              # what Stop does to the rewards, under their lock
    assert not c.pays("reach") and c.on_event("reach", "left") is None and tl.names() == []


def test_stop_cancels_a_delayed_reward_whose_tone_has_played(monkeypatch):
    """A second zone queued behind the first: its tone plays when it is earned, and Stop before its pulse goes
    cancels the pulse (the tone cannot be taken back)."""
    timers = rb.Timers(monkeypatch)
    c, tone, tl = wired((4, 500, 1, 300), ("zone",), sequence=True)
    c.on_event("zone", 0)
    c.on_event("zone", 1)
    assert tl.names() == ["tone", "pulse", "tone"] and len(timers.made) == 1
    c._cancel_rewards("STOP")
    timers.fire(cancelled=True)                            # a timer that lost the race to Stop
    assert tl.names() == ["tone", "pulse", "tone"]         # no pulse for the second zone


def test_a_failing_tone_never_holds_back_the_pulse():
    c, tone, tl = wired()

    def broken(*, on_started=None):
        raise OSError("no audio")
    tone.start = broken
    assert c.on_event("reach", "left")["count"] == 1
    assert tl.names() == ["pulse"] and any("did not start" in line for line in c._log.lines)


def test_the_log_gives_the_gap_between_pulse_and_tone():
    """The player's START (actions/audio_cue.py, on its thread) logs how long after the pulse the sound began, for
    checking the gap on the rig."""
    c, tone, tl = wired()
    c.on_event("reach", "left")
    time.sleep(0.02)
    tone.started[0]()
    line = next(line for line in c._log.lines if line.startswith("Reward tone on reach"))
    ms = float(re.search(r"started (\d+) ms after its pulse", line).group(1))
    assert 15 <= ms < 500


# ---------------------------------------------------------------- one place, in every task
@pytest.mark.parametrize("name, cue", [("free_move", "reward_cue")])      # the one orchestrator left
def test_every_task_that_pays_hands_its_reward_tone_to_the_reward(name, cue):
    """Each orchestrator gives its reward tone to ExperimentControl once, after both exist, and starts it nowhere
    else: the tone can then only play with a pulse that is actually commanded."""
    src = (OUT / f"{name}_orchestrator.py").read_text()
    assert src.count(f"self.control.set_reward_tone(self.{cue})") == 1
    assert f"self.{cue}.start(" not in src
    assert src.index(f"self.{cue} = AudioCue(") < src.index("set_reward_tone(")
    assert src.index("self.control = ExperimentControl(") < src.index("set_reward_tone(")

"""Verify the light preview, audio release and early-touch cancellation."""

from types import SimpleNamespace
from unittest.mock import Mock

from testkit import FakeNode

from sinthlab_bringup.actions import go_cue
from sinthlab_bringup.actions.ring_state_cue import RingStateCue
from sinthlab_bringup.actions.visual_cue import VisualCue


def make_gate(monkeypatch, *, audio_enabled=True, visual_enabled=True):
    clock = [0.0]
    monkeypatch.setattr(go_cue.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(go_cue.AudioCue, "warmup", Mock())
    monkeypatch.setattr(VisualCue, "_result_sink", None)
    commands, events = [], []
    board = SimpleNamespace(show=lambda path, label: commands.append((path, label)))
    monkeypatch.setattr(VisualCue, "sender", staticmethod(lambda node: board))
    node = FakeNode({
        "visual_cue.enabled": visual_enabled,
        "visual_cue.colours.play": [0, 255, 0, 0],
        "ring_cue.lit": ["all"],
        "ring_cue.led0_deg": 135.0, "ring_cue.clockwise": True, "ring_cue.arc_deg": 90.0,
        "ring_cue.colours.rule_red": [128, 0, 0, 0],
    })
    audio, quiet, ready = Mock(), Mock(), Mock()
    audio.enabled.return_value = audio_enabled
    recorder = SimpleNamespace(mark=lambda *args: events.append(args))
    gate = go_cue.GoCue(node, recorder, quiet, audio, ready)
    return node, gate, audio, quiet, ready, clock, commands, events


def test_go_waits_for_preview_then_waits_for_darkness_and_audio(monkeypatch):
    node, gate, audio, quiet, ready, clock, commands, events = make_gate(monkeypatch)
    ring = RingStateCue(node)
    gate.start(lambda label: ring.show("rule_red", label=label), visual_enabled=True)
    path, preview_label = commands[-1]
    assert path == "/arcs?arcs=0,60,128,0,0,0"
    quiet.continue_until_go.assert_called_once()
    audio.start.assert_not_called()

    clock[0] = 0.10
    gate._visual_result(preview_label, True, 2.0)
    gate._poll()
    clock[0] = 0.399
    gate._poll()
    audio.start.assert_not_called()
    clock[0] = 0.40
    gate._poll()
    path, release_label = commands[-1]
    assert path == "/off"
    assert release_label != preview_label

    audio.start.call_args.kwargs["on_started"]()
    gate._visual_result(preview_label, True, 2.0)  # duplicate reply cannot release movement
    gate._poll()
    ready.assert_not_called()
    gate._visual_result(release_label, True, 2.0)
    gate._poll()
    ready.assert_called_once()
    quiet.stop.assert_called_once()
    assert [event[0] for event in events] == [
        "cue_preview", "cue_visual_ack", "cue_go", "cue_audio_start", "cue_visual_off",
    ]


def test_early_touch_cancels_preview_and_plays_distinct_warning(monkeypatch):
    node, gate, audio, quiet, ready, clock, commands, _ = make_gate(monkeypatch)
    warning = Mock()
    monkeypatch.setattr(go_cue.AudioCue, "play_early_touch", warning)
    gate.start(VisualCue(node, label="play", on_complete=None).preview, visual_enabled=True)
    path, preview_label = commands[-1]
    assert path == "/segments?factor=1&colors=0,255,0,0"
    gate._visual_result(preview_label, True, 2.0)
    gate._poll()
    gate.cancel()
    gate.warn_early_touch()
    clock[0] = 0.31
    gate._poll()
    assert commands[-1] == ("/off", "ring_off")
    warning.assert_called_once_with(node)
    audio.start.assert_not_called()
    ready.assert_not_called()
    quiet.stop.assert_called_once()


def test_missing_preview_does_not_play_go(monkeypatch):
    node, gate, audio, _, ready, clock, commands, events = make_gate(monkeypatch)
    gate.start(VisualCue(node, label="play", on_complete=None).preview, visual_enabled=True)
    clock[0] = 0.26
    gate._poll()
    assert events[-1][0] == "go_cue_failed"
    assert events[-1][1].startswith("the ring did not confirm the preview within 250 ms: check the cue board's link")
    assert node.log.text("error") == f"Go cue not confirmed: {events[-1][1]}. The arm is staying at the start. Press Stop to end the run."
    assert commands[-1] == ("/off", "ring_off")
    audio.start.assert_not_called()
    ready.assert_not_called()


def test_go_with_both_channels_off_arms_without_waiting(monkeypatch):
    _, gate, _, quiet, ready, _, commands, _ = make_gate(monkeypatch, audio_enabled=False, visual_enabled=False)
    gate.start(Mock(), visual_enabled=False)
    assert commands == []
    ready.assert_called_once()
    quiet.stop.assert_called_once()


def test_keep_lit_releases_on_the_tone_and_leaves_the_light_on(monkeypatch):
    """ring_cue.off_at move / end: the go is the tone alone; the cue stays lit for the orchestrator to put out."""
    node, gate, audio, quiet, ready, clock, commands, events = make_gate(monkeypatch)
    ring = RingStateCue(node)
    gate.start(lambda label: ring.show("rule_red", label=label), visual_enabled=True, keep_lit=True)
    path, preview_label = commands[-1]
    clock[0] = 0.10
    gate._visual_result(preview_label, True, 2.0)
    gate._poll()
    clock[0] = 0.40
    gate._poll()
    assert commands[-1] == (path, preview_label)          # no /off at the go
    audio.start.call_args.kwargs["on_started"]()
    gate._poll()
    ready.assert_called_once()                            # the tone alone releases movement
    assert [event[0] for event in events] == ["cue_preview", "cue_visual_ack", "cue_go", "cue_audio_start"]


def _fake_beeper(monkeypatch, ac):
    """Windows audio stood in for: every tone starts and finishes at once; returns the tones sent."""
    sent = []

    class Proc:
        def __init__(self, *a, **k):
            self.stdin = SimpleNamespace(write=lambda b: sent.append(b.decode().strip()), flush=lambda: None)
            replies = iter([b"START\n", b"OK\n"] * 100)
            self.stdout = SimpleNamespace(readline=lambda: next(replies))

        def poll(self):
            return None

    monkeypatch.setattr(ac.subprocess, "Popen", Proc)
    monkeypatch.setattr(ac.select, "select", lambda r, w, x, t: (r, [], []))
    return sent


def test_two_reward_tones_close_together_both_play_but_a_late_go_tone_is_dropped(monkeypatch):
    """Two rewards 0.1 s apart (two Foraging zones, a maze fork then the goal): the second waits ~0.25 s for
    the first 800 ms reward tone to finish. The reward player plays it anyway; the go player drops a tone that late."""
    import time
    from sinthlab_bringup.actions import audio_cue as ac
    sent = _fake_beeper(monkeypatch, ac)
    monkeypatch.setattr(ac.AudioCue, "_players", {})
    log = Mock()
    for channel in ("audio_cue_reward", "audio_cue_play"):
        ac.AudioCue.warmup(channel)
        now = time.monotonic()
        player = ac.AudioCue._players[channel]
        player.jobs.put((now, 800, 800, None, None, log))           # the first reward
        player.jobs.put((now - 0.25, 801, 800, None, None, log))    # the second, 0.1 s later, 0.25 s in the queue
    deadline = time.monotonic() + 2.0
    while len(sent) < 3 and time.monotonic() < deadline:
        time.sleep(0.01)
    time.sleep(0.05)
    assert sorted(sent) == ["800 800", "800 800", "801 800"]       # both rewards; the late go tone dropped
    log.warn.assert_called_once_with("Audio cue skipped because playback was delayed.")

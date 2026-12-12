"""A failed go cue says which part and which stage (helpers/cue_failures.py, actions/go_cue.py), and the end-effector
link counts the warnings it holds back instead of dropping them (actions/visual_cue_serial.py).

    python3 -m pytest sinthlab_bringup/test/test_cue_failures.py
"""
import test_go_flash as gf
import test_haptic_level as hl
from sinthlab_bringup.helpers import cue_failures as cf


# ---------------------------------------------------------------- the reason
def test_each_missing_part_and_stage_has_its_own_reason_and_hint():
    assert cf.go_cue_reason("preview", {"visual"}, 250) == (
        "the ring did not confirm the preview within 250 ms: " + cf.HINTS["visual"])
    assert cf.go_cue_reason("release", {"visual"}, 250).startswith("the ring did not confirm going dark at the go")
    assert cf.go_cue_reason("release", {"audio"}, 250) == (
        "the go tone did not start within 250 ms: " + cf.HINTS["audio"])
    both = cf.go_cue_reason("release", {"audio", "visual"}, 250)
    assert both.startswith("the ring did not confirm going dark at the go within 250 ms and the go tone did not start")
    assert cf.HINTS["visual"] in both and cf.HINTS["audio"] in both
    assert "checked them later than 250 ms" in cf.go_cue_reason("release", set(), 250)
    assert cf.go_cue_message("x") == "Go cue not confirmed: x. The arm is staying at the start. Press Stop to end the run."


def test_no_reason_contains_the_csv_event_joiner():
    """The trial CSV joins the args of events at the same sample with "|", so a reason must never contain one."""
    for stage in ("preview", "release"):
        for missing in (set(), {"visual"}, {"audio"}, {"audio", "visual"}):
            assert "|" not in cf.go_cue_reason(stage, missing, 250)
    assert not any("|" in hint for hint in cf.HINTS.values())


def test_the_first_colon_splits_what_failed_from_the_hint():
    """The dashboard shows the part before the first ": " as the phase, and the rest as the hint: what failed never
    contains a colon, and every reason has a hint after it."""
    for stage in ("preview", "release"):
        for missing in (set(), {"visual"}, {"audio"}, {"audio", "visual"}):
            what, sep, hint = cf.go_cue_reason(stage, missing, 250).partition(": ")
            assert sep and ":" not in what
            assert "within 250 ms" in what or "later than 250 ms" in what
            assert hint and all(h in cf.HINTS.values() for h in hint.split("; "))


def test_a_silent_tone_at_the_go_is_named(monkeypatch):
    node, gate, audio, quiet, ready, clock, commands, events = gf.make_gate(monkeypatch)
    gate.start(lambda label: None, visual_enabled=True, keep_lit=True)
    gate._visual_result(gate._label, True, 2.0)                  # the preview lit
    gate._poll()
    clock[0] = 0.31
    gate._poll()                                                 # the go: the tone is asked for, and never starts
    audio.start.assert_called_once()
    clock[0] = 0.57
    gate._poll()
    assert events[-1] == ("go_cue_failed", cf.go_cue_reason("release", {"audio"}, 250))
    assert "the go tone did not start within 250 ms" in node.log.text("error")
    ready.assert_not_called()


def test_confirmations_seen_too_late_say_the_node_was_busy(monkeypatch):
    node, gate, audio, quiet, ready, clock, commands, events = gf.make_gate(monkeypatch, audio_enabled=False)
    gate.start(lambda label: None, visual_enabled=True)
    gate._visual_result(gate._label, True, 2.0)
    gate._poll()
    clock[0] = 0.31
    gate._poll()                                                 # the go: the ring goes dark
    gate._visual_result(gate._label, True, 2.0)                  # confirmed in time ...
    clock[0] = 0.60                                              # ... but the node polls late
    gate._poll()
    assert events[-1][0] == "go_cue_failed" and "later than 250 ms" in events[-1][1]


# ---------------------------------------------------------------- warnings held back are counted
def test_a_burst_is_one_line_now_and_a_count_later():
    t = [0.0]
    w = cf.WarnLimiter(5.0, clock=lambda: t[0])
    assert w.allow("reply HAP", "HAP NOT confirmed") == "HAP NOT confirmed"
    for i in range(49):
        t[0] = 0.02 * (i + 1)
        assert w.allow("reply HAP", "HAP NOT confirmed") is None
    assert w.allow("reply SEG", "ring_off NOT confirmed") == "ring_off NOT confirmed"     # another kind: its own
    assert w.flush() == []                                       # not yet: the period is not over
    t[0] = 5.0
    assert w.flush() == ["HAP NOT confirmed (and 49 more like it in the last 5 s)"]
    assert w.flush() == []                                       # counted once
    t[0] = 5.5
    assert w.allow("reply HAP", "HAP NOT confirmed") is None     # still within the period of that summary
    t[0] = 10.6
    assert w.allow("reply HAP", "HAP NOT confirmed") == "HAP NOT confirmed (and 1 more like it in the 5.6 s before it)"


def test_no_key_is_never_held_back():
    w = cf.WarnLimiter(5.0, clock=lambda: 0.0)
    assert [w.allow(None, "go") for _ in range(3)] == ["go", "go", "go"]


class _RefusingBoard(hl._Board):
    """Refuses every ring command at once (a reply, so no 0.5 s wait): OFF and SEG answer ERR."""

    def write(self, data):
        cmd = data.decode().strip()
        self.written.append(cmd)
        self._out.put("ERR busy" if cmd.split()[0] in ("OFF", "SEG") else "PONG")


def test_the_go_cues_own_failure_is_never_hidden_behind_another_warning(monkeypatch):
    from sinthlab_bringup.actions import visual_cue_serial as vcs
    monkeypatch.setattr(vcs, "WARN_EVERY_SEC", 0.4)
    board = _RefusingBoard("")
    link, node = hl._link(monkeypatch, board)
    for _ in range(5):
        link.show("/off", "ring_off")
    link.show("/segments?factor=4&colors=0,255,0,0.0,255,0,0.0,255,0,0.0,255,0,0", "go_1_preview")
    assert hl._wait(lambda: len(board.written) >= 6)
    warns = lambda: [m for lvl, m in node.log.lines if lvl == "warn"]     # noqa: E731
    assert hl._wait(lambda: any("go_1_preview" in m for m in warns()))
    ring_off = [m for m in warns() if "'ring_off'" in m]
    assert len(ring_off) == 1                                     # the rest held back, not lost:
    assert hl._wait(lambda: any("'ring_off'" in m and "(and 4 more like it in the last 0.4 s)" in m
                                for m in warns()), sec=2.0)

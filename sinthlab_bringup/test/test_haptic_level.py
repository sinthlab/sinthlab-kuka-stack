"""The haptic motor is optional: without it, or on firmware without HAP, the serial link must stay free for
the cues (helpers/haptic_level.py). 2026-12-11: the board's old firmware answered ERR to HAP 0, the writer
re-sent it every 20 ms, the board went silent on serial, and every go cue waited behind HAP time-outs."""
import importlib
import queue
import threading
import sys
import time
import types

from sinthlab_bringup.helpers.haptic_level import REFRESH_SEC, RETRY_SEC, HapticLevel


def test_nothing_sent_while_off():
    h = HapticLevel()
    assert h.due(0.0) is None
    assert h.due(100.0) is None


def test_level_sent_on_change_and_refreshed_while_on():
    h = HapticLevel()
    h.set(40)
    assert h.due(0.0) == 40
    h.confirmed(40, 0.0)
    assert h.due(REFRESH_SEC / 2) is None
    assert h.due(REFRESH_SEC) == 40
    h.set(0)
    assert h.due(REFRESH_SEC) == 0          # the change to off is sent once
    h.confirmed(0, REFRESH_SEC)
    assert h.due(10.0) is None


def test_clamped():
    h = HapticLevel()
    h.set(250)
    assert h.want == 100
    h.set(-5)
    assert h.want == 0


def test_no_driver_stops_haptics_with_one_note():
    for reply in ("ERR HAP: no haptic driver (DRV2605L not found)", "ERR unknown command: HAP"):
        h = HapticLevel()
        h.set(30)
        assert h.due(0.0) == 30
        note = h.failed(reply, 0.0)
        assert note and "silent" in note
        assert h.due(0.0) is None and h.due(60.0) is None
        assert h.failed(reply, 1.0) is None  # said once only


def test_other_failure_waits_before_retrying():
    h = HapticLevel()
    h.set(30)
    assert h.failed("", 5.0) is None        # no reply
    assert h.due(5.0 + RETRY_SEC / 2) is None
    assert h.due(5.0 + RETRY_SEC) == 30


def test_reopen_forgets_unsupported_and_resends_a_held_level():
    h = HapticLevel()
    h.set(30)
    h.failed("ERR unknown command: HAP", 0.0)
    h.reopened()
    assert h.due(0.0) == 30
    h.set(0)
    h.reopened()
    assert h.due(0.0) is None               # the board restarts at 0: nothing to send


# ---- the writer, against a fake board that has no haptic driver -----------------------------------------

class _Log:
    def __init__(self):
        self.lines = []

    def info(self, msg, **_):
        self.lines.append(("info", msg))

    def warn(self, msg, **_):
        self.lines.append(("warn", msg))


class _Node:
    def __init__(self):
        self.log = _Log()

    def get_logger(self):
        return self.log


class _Board:
    """A pyserial stand-in: answers like firmware whose HAP finds no driver (or that has no HAP at all)."""

    def __init__(self, hap_reply):
        self.hap_reply = hap_reply
        self.written = []
        self._out = queue.SimpleQueue()

    def reset_input_buffer(self):
        pass

    def write(self, data):
        cmd = data.decode().strip()
        self.written.append(cmd)
        word = cmd.split()[0]
        self._out.put({"HAP": self.hap_reply, "PING": "PONG", "CUE": "ACK CUE 1",
                       "OFF": "ACK OFF", "SEG": "ACK SEG"}.get(word, "ERR unknown command: " + word))

    def readline(self):
        try:
            return (self._out.get(timeout=0.05) + "\n").encode()
        except queue.Empty:
            return b""

    def close(self):
        pass


def _link(monkeypatch, board):
    if "rclpy" not in sys.modules:
        try:
            importlib.import_module("rclpy")
        except ImportError:
            sys.modules["rclpy"] = types.ModuleType("rclpy")
            node_mod = types.ModuleType("rclpy.node")
            node_mod.Node = object
            sys.modules["rclpy.node"] = node_mod
    fake_serial = types.ModuleType("serial")
    fake_serial.Serial = lambda *a, **k: board
    monkeypatch.setitem(sys.modules, "serial", fake_serial)
    from sinthlab_bringup.actions import visual_cue_serial as vcs
    monkeypatch.setattr(vcs.SerialCueTrigger, "_check_latency_timer", lambda self: None)
    node = _Node()
    return vcs.SerialCueTrigger(node, "/dev/fake", on_result=lambda *a: None), node


def _wait(pred, sec=2.0):
    end = time.monotonic() + sec
    while time.monotonic() < end:
        if pred():
            return True
        time.sleep(0.01)
    return False


def test_writer_sends_no_hap_while_off_and_cues_go_through(monkeypatch):
    board = _Board("ERR unknown command: HAP")
    link, node = _link(monkeypatch, board)
    link.check()
    assert _wait(lambda: "PING" in board.written)
    time.sleep(0.3)                          # about 15 writer ticks
    assert not [c for c in board.written if c.startswith("HAP")]
    link.fire("go_1", None)
    assert _wait(lambda: "CUE" in board.written)
    assert not [lvl for lvl, _ in node.log.lines if lvl == "warn"]


def test_writer_stops_hap_after_no_driver(monkeypatch):
    board = _Board("ERR HAP: no haptic driver (DRV2605L not found)")
    link, node = _link(monkeypatch, board)
    link.check()
    assert _wait(lambda: "PING" in board.written)
    link.set_haptic(50)
    assert _wait(lambda: any(c.startswith("HAP") for c in board.written))
    time.sleep(0.5)                          # two refresh periods: nothing more is sent
    assert len([c for c in board.written if c.startswith("HAP")]) == 1
    notes = [m for lvl, m in node.log.lines if lvl == "info" and m.startswith("Haptics off")]
    assert len(notes) == 1
    assert not [lvl for lvl, _ in node.log.lines if lvl == "warn"]


def test_writer_stops_asking_for_a_stream_the_board_cannot_send(monkeypatch):
    board = _Board("ACK HAP 0")              # answers FSR with "ERR unknown command: FSR"
    link, node = _link(monkeypatch, board)
    from sinthlab_bringup.actions import visual_cue_serial as vcs
    monkeypatch.setattr(vcs, "STREAM_RESTART_SEC", 0.05)
    link.set_stream(100)
    assert _wait(lambda: any(c.startswith("FSR") for c in board.written))
    time.sleep(0.3)                          # six restart periods
    assert len([c for c in board.written if c.startswith("FSR")]) == 1
    assert [m for lvl, m in node.log.lines if lvl == "info" and m.startswith("Force sensor off")]
    assert not [lvl for lvl, _ in node.log.lines if lvl == "warn"]


# ---- late replies (2026-12-11: a slow board's late FSR error was taken as the go cue's reply) ------------

def test_reply_owner():
    from sinthlab_bringup.actions.visual_cue_serial import reply_owner
    assert reply_owner("ACK SEG") == "SEG"
    assert reply_owner("ACK CUE 3") == "CUE"
    assert reply_owner("ACK OFF") == "OFF"
    assert reply_owner("PONG") == "PING"
    assert reply_owner("OK brightness=0.1") == "GET"
    assert reply_owner("ERR unknown command: FSR") == "FSR"
    assert reply_owner("ERR HAP: no haptic driver (x)") == "HAP"
    assert reply_owner("ERR SEG factor must be an integer") == "SEG"
    assert reply_owner("ERR GET: no route /x (routes: /status)") == "GET"
    assert reply_owner("ERR colour values must be 0-255") is None
    assert reply_owner("ERR not text") is None


class _SlowFsrBoard(_Board):
    """Old firmware whose FSR error arrives late, after the next command was written."""

    def write(self, data):
        cmd = data.decode().strip()
        if cmd.startswith("FSR"):
            self.written.append(cmd)
            self.late = "ERR unknown command: FSR"
            return
        if getattr(self, "late", None):
            self._out.put(self.late)
            self.late = None
        super().write(data)


def test_a_late_reply_is_not_taken_for_the_next_commands(monkeypatch):
    board = _SlowFsrBoard("ERR unknown command: HAP")
    link, node = _link(monkeypatch, board)
    from sinthlab_bringup.actions import visual_cue_serial as vcs
    monkeypatch.setattr(vcs, "REPLY_TIMEOUT_SEC", 0.1)
    acks = []
    link._on_result = lambda label, ok, ms: acks.append(label)
    link.set_stream(100)
    assert _wait(lambda: any(c.startswith("FSR") for c in board.written))
    time.sleep(0.2)                          # the FSR gives up waiting
    link.show("/segments?factor=1&colors=0,255,0,0", "go_1_preview")
    assert _wait(lambda: "go_1_preview" in acks)
    assert [m for lvl, m in node.log.lines if lvl == "info" and m.startswith("Force sensor off")]
    assert not [m for lvl, m in node.log.lines if lvl == "warn" and "go_1" in m]


class _IdleLateFsrBoard(_Board):
    """Old firmware whose FSR error arrives after the FSR gave up waiting, while the writer is idle."""

    def write(self, data):
        cmd = data.decode().strip()
        if cmd.startswith("FSR"):
            self.written.append(cmd)
            threading.Timer(0.15, self._out.put, args=("ERR unknown command: FSR",)).start()
            return
        super().write(data)


def test_a_late_refusal_read_while_idle_still_stops_the_stream(monkeypatch):
    board = _IdleLateFsrBoard("ERR unknown command: HAP")
    link, node = _link(monkeypatch, board)
    from sinthlab_bringup.actions import visual_cue_serial as vcs
    monkeypatch.setattr(vcs, "REPLY_TIMEOUT_SEC", 0.1)
    monkeypatch.setattr(vcs, "STREAM_RESTART_SEC", 0.3)
    acks = []
    link._on_result = lambda label, ok, ms: acks.append(label)
    link.set_stream(100)
    assert _wait(lambda: any(c.startswith("FSR") for c in board.written))
    time.sleep(0.25)                         # the refusal lands in the queue with the writer idle
    link.show("/segments?factor=1&colors=0,255,0,0", "go_1_preview")
    assert _wait(lambda: "go_1_preview" in acks)
    time.sleep(0.8)                          # well past STREAM_RESTART_SEC: FSR is not asked again
    assert len([c for c in board.written if c.startswith("FSR")]) == 1
    assert [m for lvl, m in node.log.lines if lvl == "info" and m.startswith("Force sensor off")]

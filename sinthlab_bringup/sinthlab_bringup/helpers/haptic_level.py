"""When the serial writer sends the haptic strength (HAP <pct>), and when it stops trying.

The haptic motor is optional: a board without the DRV2605L answers `ERR HAP: no haptic driver (...)`, and
older firmware answers `ERR unknown command: HAP`. Neither may cost the cues anything, so:

    * Nothing is sent while the strength wanted is 0 and the board is already at 0. The board boots at 0,
      and its watchdog drops the motor to 0 when a HAP is not refreshed within 0.5 s, so "off" needs no
      command.
    * A board that cannot drive the motor (UNSUPPORTED replies) gets no more HAP commands until the port is
      reopened, and the link says so once, at info level: haptics are silent until the motor is fitted.
    * Any other failure (no reply, another ERR) waits RETRY_SEC before the next try, instead of retrying at
      every writer tick, so a silent board cannot keep a cue queued behind HAP commands.

Pure logic with no ROS, used by actions/visual_cue_serial.SerialCueTrigger and tested in
test/test_haptic_level.py.
"""
from __future__ import annotations

from typing import Optional

REFRESH_SEC = 0.2       # re-send a held strength this often (the board's watchdog is 0.5 s)
RETRY_SEC = 1.0         # after a failed HAP, wait this long before the next
UNSUPPORTED = ("ERR unknown command: HAP", "ERR HAP: no haptic driver")


class HapticLevel:
    """The strength wanted, what the board was last told, and whether to send now (due())."""

    def __init__(self) -> None:
        self.want = 0
        self.sent: Optional[int] = 0      # the board starts at 0; None = unknown, send the next level
        self.sent_at = 0.0
        self.unsupported = False          # the board cannot drive the motor: send nothing more
        self._retry_at = 0.0

    def set(self, pct: int) -> None:
        self.want = max(0, min(100, int(pct)))

    def due(self, now: float) -> Optional[int]:
        """The strength to send now, or None."""
        if self.unsupported or now < self._retry_at:
            return None
        if self.want != self.sent or (self.want > 0 and now - self.sent_at >= REFRESH_SEC):
            return self.want
        return None

    def confirmed(self, pct: int, now: float) -> None:
        self.sent, self.sent_at = pct, now

    def failed(self, reply: str, now: float) -> Optional[str]:
        """A HAP was not confirmed (reply is "" for no reply). Returns the one line to log when this reply
        means the board has no haptic driver, else None (try again after RETRY_SEC, silently)."""
        if reply.startswith(UNSUPPORTED):
            first = not self.unsupported
            self.unsupported = True
            return (f"Haptics off: the end-effector board answered {reply!r}. Haptic guidance stays silent "
                    "until the motor and its driver are fitted (and the firmware has HAP).") if first else None
        self.sent = None
        self._retry_at = now + RETRY_SEC
        return None

    def reopened(self) -> None:
        """The port was (re)opened: the board may have been reflashed or power-cycled (it is then at 0)."""
        self.unsupported = False
        self._retry_at = 0.0
        self.sent = 0 if self.want == 0 else None

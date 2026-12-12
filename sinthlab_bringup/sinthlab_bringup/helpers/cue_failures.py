"""Why a cue failed, in words, and warnings that say how many like them were held back. No ROS, unit-tested.

GO CUE FAILURES (actions/go_cue.py). The go cue waits for confirmations: the ring's ACK of the preview, then at the
go the ring's ACK of going dark (unless the light stays on) and the tone's START, each within GoCue.WAIT_SEC. When
one does not come, the trial ends as `go_cue_failed`, the arm stays at the start, and go_cue_reason() says which
part was missing at which stage, with a one-line hint. The same sentence goes into the log, into the trial's
`go_cue_failed` mark, and into the node's status (phase_arg), so the dashboard can show it.

WARNINGS HELD BACK (actions/visual_cue_serial.py). A failing link can warn dozens of times a second. WarnLimiter
lets one warning per kind through every period, counts the ones it holds back, and reports the count -- with the
next warning of that kind, or on its own once the period is over -- so a burst is never hidden as one line.
"""
from __future__ import annotations

import time
from typing import Callable, Dict, Iterable, List, Optional, Tuple

# The part each confirmation comes from, and what to check when it does not come.
HINTS = {
    "visual": "check the cue board's link (visual_cue.trigger: the serial cable to the end-effector board, or "
              "its Wi-Fi) and that the board is powered",
    "audio": "check the Windows audio player (the PowerShell process kept ready for each tone) and the speaker",
    "late": "the node was busy and checked too late, so look for a slow or overloaded computer",
}


def go_cue_reason(stage: str, missing: Iterable[str], wait_ms: float) -> str:
    """Which part of the go cue was not confirmed, at which stage, and what to check: one sentence.

    stage    "preview" (the cue lighting before the go) or "release" (the go itself: the light going out and
             the tone starting)
    missing  the parts not confirmed in time: "visual", "audio"; none at the release means both came but the
             node checked too late (it was busy)"""
    ms = f"{wait_ms:.0f} ms"
    missing = sorted(set(missing))
    parts = []
    if "visual" in missing:
        parts.append(f"the ring did not confirm the preview within {ms}" if stage == "preview"
                     else f"the ring did not confirm going dark at the go within {ms}")
    if "audio" in missing:
        parts.append(f"the go tone did not start within {ms}")
    if not parts:
        return f"the ring and the tone were confirmed, but the node checked them later than {ms}: {HINTS['late']}"
    hints = [HINTS[m] for m in missing if m in HINTS]
    return " and ".join(parts) + ": " + "; ".join(hints)


def go_cue_message(reason: str) -> str:
    """The log line of a failed go cue."""
    return f"Go cue not confirmed: {reason}. The arm is staying at the start. Press Stop to end the run."


class WarnLimiter:
    """At most one warning per kind (key) every period_sec; the rest are counted, not dropped silently.

    allow(key, text) -> the text to log now (with how many were held back since the last one), or None to hold
    it back. flush() -> the summaries due for kinds whose period is over with warnings still held back. A key of
    None is never held back."""

    def __init__(self, period_sec: float, clock: Callable[[], float] = time.monotonic) -> None:
        self._period = float(period_sec)
        self._clock = clock
        self._last: Dict[str, float] = {}               # key -> when its last warning was logged
        self._held: Dict[str, Tuple[int, str]] = {}     # key -> (how many held back, the latest of them)

    def allow(self, key: Optional[str], text: str) -> Optional[str]:
        if key is None:
            return text
        now = self._clock()
        last = self._last.get(key)
        if last is not None and now - last < self._period:
            n, _ = self._held.get(key, (0, ""))
            self._held[key] = (n + 1, text)
            return None
        self._last[key] = now
        n, _ = self._held.pop(key, (0, ""))
        if n and last is not None:
            return f"{text} ({self._more(n)} in the {round(now - last, 1):g} s before it)"
        return text

    def flush(self) -> List[str]:
        """Summaries of warnings held back whose period is over: "... and N more like it in the last 5 s"."""
        now = self._clock()
        out = []
        for key in [k for k, (n, _) in self._held.items() if n and now - self._last[k] >= self._period]:
            n, latest = self._held.pop(key)
            self._last[key] = now
            out.append(f"{latest} ({self._more(n)} in the last {self._period:g} s)")
        return out

    @staticmethod
    def _more(n: int) -> str:
        return f"and {n} more like it"

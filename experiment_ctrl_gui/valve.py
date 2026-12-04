"""One user of the juice valve at a time, across the dashboard: a run or a reward-calibration job.

A run claims the valve when Start is pressed, BEFORE its checks (cleaning up an earlier run's processes,
the install check, the saved edits ...), and keeps it until its launch has ended. A calibration job
(prime, check, sweep batch) claims it before its first pulse and gives it back once the last drop has
drained. A Diagnostics TTL pulse holds it for its one command. Whoever claims second is refused with the
holder's name, so a calibration pulse can never reach the animal's line or the run's NSP recording, and
a run can never start while a calibration job dispenses.

The claim is taken and checked under one lock, but nothing slow runs under it: the holder keeps a Claim
object, not the lock. Release is idempotent, and releasing an old claim never frees a newer one.

    claim = valve.claim("run", "Start Free Move")   # ValveBusy (a RuntimeError) if someone holds it
    try:
        ...                                          # slow work, outside any lock
    except BaseException:
        claim.release()
        raise
"""
from __future__ import annotations

import threading
from typing import Optional


class ValveBusy(RuntimeError):
    """The valve is claimed by someone else (`holder`)."""

    def __init__(self, holder: "Claim") -> None:
        super().__init__(f"{holder.label} is using the valve")
        self.holder = holder


class Claim:
    def __init__(self, owner: "ValveOwner", kind: str, label: str) -> None:
        self._owner, self.kind, self.label = owner, kind, label

    @property
    def held(self) -> bool:
        return self._owner.holder() is self

    def release(self) -> None:
        self._owner._release(self)

    def __enter__(self) -> "Claim":
        return self

    def __exit__(self, *exc) -> None:
        self.release()

    def __repr__(self) -> str:
        return f"Claim({self.kind!r}, {self.label!r}, held={self.held})"


class ValveOwner:
    KINDS = ("run", "calibration", "diagnostics")

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._claim: Optional[Claim] = None

    def claim(self, kind: str, label: str) -> Claim:
        if kind not in self.KINDS:
            raise ValueError(f"unknown valve user {kind!r}")
        with self._lock:
            if self._claim is not None:
                raise ValveBusy(self._claim)
            self._claim = Claim(self, kind, label)
            return self._claim

    def holder(self) -> Optional[Claim]:
        return self._claim

    def _release(self, claim: Claim) -> None:
        with self._lock:
            if self._claim is claim:
                self._claim = None

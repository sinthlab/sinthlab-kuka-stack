#!/usr/bin/env python3
"""What the SmartPad app (LbrImpedanceControlServer) is actually running with -- reported by the app.

FRI carries robot state only, not the app's own settings, so the app sends them itself: once its
set-up dialogs are answered it sends one JSON line over UDP to this computer, port SETTINGS_PORT, once
a second until it ends:

    {"app": "LbrImpedanceControlServer", "stiffness_profile": "Uniform 100",
     "stiffness": [100, 100, 100, 300, 300, 300], "damping": 0.7, "nullspace_stiffness": 30,
     "nullspace_damping": 0.7, "send_period_ms": 10, "remote_ip": "172.31.1.148", "tool": "SinthLabIiwa7EE",
     "startup": "park", "park": "elbow_neg", "source": "dashboard", "task": "Apple Pluck", "keep_alive": true,
     "listening": true, "state": "running", "mode": "AUT", "paused": false, "runs": 2, "answered": "", "answer": "",
     "off_path": false, "can_release": true, "released": ""}

`park` is the park the app moved the arm to, in position control, before ROS took over (elbow_neg or
elbow_pos, helpers/stiffness_profiles.py PARKS); an app from before the per-task park sends none. It is
recorded and shown, not trusted: the run's first move is checked against the MEASURED elbow
(first_move_check), and the report only goes into that check's log line (describe_report).

The app stays alive across runs (started once per session on the SmartPad), so the report also says what
it is doing (`state`: starting / parking / waiting / asking / running / ending; `starting` until its set-up is
done, `waiting` only while an FRI session is open and no dialog or move is under way, `ending` once it has
decided to end, or for its last 3 s at the 30-min idle limit, where a dashboard Start still keeps it), the
operating mode (`mode`: T1, T2, AUT, CRR, or unknown), whether one of its own moves stands still waiting for
Start on the SmartPad (`paused`), or the arm is off its path between runs (`off_path`, which also sets `paused`:
hold Start until the arm stops, then press it again), whether it can end a run's hold when the dashboard asks
(`can_release`) and the last Start whose hold it ended (`released`, its id), whether it hears the dashboard's settings line (`listening`), how many runs
it has served (`runs`; the run in progress is that number) and its answer to the dashboard's last start request (`answered`, `answer`:
use / keep / invalid / cancelled: Use tapped after that Start was cancelled on the dashboard). Between runs it holds the park the run ended at, never crossing to the other without
a person; `park` changes when the run ended at the other park, or when Use, or Move to park after a run that
ended away from park, takes the arm there. The dashboard reads the same line on its
own port (experiment_ctrl_gui/smartpad_sender.py, STATUS_PORT). An older app sends none of these fields.

SmartPadLink listens in a background thread and keeps the latest report -- what the app last said it
runs with. The selections can change only between runs (a new launch, so a new SmartPadLink), so the report
does not go out of date during a run: only `state` changes, and only once the run has ended. It is
repeated so it gets through (UDP can drop a packet).

It is written ONCE PER RUN to `smartpad_params.json` in the run's folder (write_to: TrialRecorder
names the folder) -- rewritten when a report arrives, so it holds the report however late in the run
it came; until then it says `received: false` and why. The experiment status carries it too (the
dashboard shows it). Best effort: if nothing arrives (an old app, the network, a firewall), everything
runs as before.

One listener per process (the port can only be bound once): use SmartPadLink.get(logger).
"""
from __future__ import annotations

import json
import os
import time
import socket
import threading
from typing import Optional, Tuple

# Must equal SETTINGS_PORT in sunrise_controller_code/LbrImpedanceControlServer.java.
SETTINGS_PORT = 30001
RESTART_HINT = "Press Stop, restart the SmartPad app with this task selected on the dashboard, then Start again"
# |A4| below this [deg] counts as a straight elbow: no first move from there under impedance. Start poses are
# refused below 12 deg on max(|A2|, |A4|, |A6|); the parks have |A4| = 95.
STRAIGHT_ELBOW_DEG = 10.0


def describe_report(snapshot: dict, age_sec: Optional[float]) -> str:
    """One phrase on what the SmartPad app reports, for the first move's log line (never the authority)."""
    if not snapshot.get("received"):
        return f"no SmartPad report ({snapshot.get('reason', 'none yet')})"
    settings = snapshot.get("settings") or {}
    park = settings.get("park")
    age = f", {age_sec:.1f} s ago" if age_sec is not None else ""
    said = f"park {park}" if park else "no park (an app from before the per-task park)"
    return f"the SmartPad report from {snapshot.get('from', '?')}{age} says {said}"


def first_move_check(a4_deg: Optional[float], expected: str, report: str = "") -> Tuple[str, str]:
    """The run's first move against the MEASURED arm: is its elbow (A4, degrees) on the side of this task's
    park `expected` (elbow_neg / elbow_pos)? The report (describe_report) only goes into the reason. Returns
    (verdict, why):

      "wait"   no joint state yet (a4_deg None or NaN): ask again shortly;
      "go"     A4 bends the way the task's park does: the first move stays on one side of the elbow;
      "refuse" A4 bends the other way, or is within STRAIGHT_ELBOW_DEG of straight: the first move would
               cross or start at a straight elbow under Cartesian impedance, so it is not made.
    """
    if a4_deg is None or a4_deg != a4_deg:
        return "wait", ""
    tail = f" ({report})" if report else ""
    if abs(a4_deg) < STRAIGHT_ELBOW_DEG:
        return "refuse", (f"the arm's elbow is nearly straight (A4 = {a4_deg:.0f} deg), not at a park{tail}. "
                          f"{RESTART_HINT}")
    side = "elbow_pos" if a4_deg > 0 else "elbow_neg"
    if side != expected:
        return "refuse", (f"the arm's elbow bends the other way (A4 = {a4_deg:.0f} deg, {side}) from this task's "
                          f"park ({expected}): its first move would cross a straight elbow{tail}. {RESTART_HINT}")
    return "go", f"the arm is on this task's side of the elbow (A4 = {a4_deg:.0f} deg, {expected}){tail}"


class SmartPadLink:
    _instance: Optional["SmartPadLink"] = None

    @classmethod
    def get(cls, logger) -> "SmartPadLink":
        if cls._instance is None:
            cls._instance = cls(logger)
        return cls._instance

    def __init__(self, logger) -> None:
        self._log = logger
        self._lock = threading.Lock()
        self._settings: Optional[dict] = None
        self._last_report = 0.0
        self._sender: Optional[str] = None
        self._error: Optional[str] = None
        self._out: Optional[str] = None     # the run's smartpad_params.json (write_to)
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.bind(("", SETTINGS_PORT))
        except OSError as exc:
            self._error = f"cannot listen on UDP {SETTINGS_PORT}: {exc}"
            self._log.warn(f"SmartPad settings: {self._error}. Trials will record them as unavailable.")
            return
        threading.Thread(target=self._listen, name="smartpad-link", daemon=True).start()
        self._log.info(f"SmartPad settings: listening on UDP {SETTINGS_PORT} for LbrImpedanceControlServer.")

    def _listen(self) -> None:
        first = True
        while True:
            try:
                data, (host, _port) = self._sock.recvfrom(4096)
                settings = json.loads(data.decode("utf-8"))
            except (OSError, ValueError, UnicodeDecodeError):
                continue
            if not isinstance(settings, dict):
                continue
            with self._lock:
                self._last_report = time.monotonic()
                changed = settings != self._settings
                self._settings, self._sender = settings, host
            if first or changed:
                first = False
                self._log.info(f"SmartPad settings from {host}: {settings}")
                self._write()

    def write_to(self, run_dir: str) -> None:
        """Keep `<run_dir>/smartpad_params.json` up to date: written now (received or not) and again
        when a report arrives."""
        self._out = os.path.join(run_dir, "smartpad_params.json")
        self._write()

    def _write(self) -> None:
        if self._out is None:
            return
        try:
            os.makedirs(os.path.dirname(self._out), exist_ok=True)
            with open(self._out, "w") as f:
                json.dump(self.snapshot(), f, indent=2)
        except OSError as exc:
            self._log.warn(f"SmartPad settings: could not write {self._out}: {exc}")

    def snapshot(self) -> dict:
        """The latest report, for the sidecar and status: `received`, `from`, `settings` -- or
        `received: false` and why there is none."""
        with self._lock:
            if self._settings is None:
                return {"received": False, "reason": self._error or "no report from the SmartPad app yet"}
            return {"received": True, "from": self._sender, "settings": dict(self._settings)}

    def report_age(self) -> Optional[float]:
        """Seconds since the latest report, or None if none has arrived."""
        with self._lock:
            return None if self._settings is None else time.monotonic() - self._last_report

    def stiffness_problem(self, expected):
        """The cabinet reports every second. Require a recent, complete diagonal."""
        with self._lock:
            if self._settings is None or time.monotonic() - self._last_report > 3.0:
                return "no current SmartPad settings report"
            values = self._settings.get("stiffness")
        if not isinstance(values, list) or len(values) != len(expected):
            return "incomplete SmartPad stiffness report"
        if not all(isinstance(v, (int, float)) and abs(v - want) <= 1.0
                   for v, want in zip(values, expected)):
            return f"reported stiffness {values}, expected {expected}"
        return None

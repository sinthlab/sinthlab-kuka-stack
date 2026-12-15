"""The SmartPad app's settings, sent by the dashboard: no clicking through six dialogs on the SmartPad.

Once a second, the dashboard sends one line over UDP to the cabinet (CABINET_IP, PORT) with the settings
of the run it launched, else the task selected on the page (server.App.smartpad_target). While a run
started outside the dashboard (a terminal launch) reports, it sends nothing: that run's settings are not
known here, and the selected task's would name the wrong task.

    SINTHLAB_SETTINGS v1;key=maze_gen;task=Maze;period=10;ip=172.31.1.148;
        profile=Z lock 2500, X/Y 1000, rot 120;damping=0.7;elbow=30.0;park=elbow_pos;settle=skip

(one line). They come from the task's YAML, `smartpad.*` (helpers/stiffness_profiles.py lists the choices),
with today's per-run edits, and are sent only if stiffness_profiles.task_settings_problem accepts them: a
free-move task gets only the profile its trial guard demands. `park` is the sign of A4 in the task's
move_to_park.target_joint_position (elbow_neg or elbow_pos): the app moves to its own pose for that park, in
position control, and ROS takes over there. LbrImpedanceControlServer listens for a few seconds as it starts; with a line it
shows the settings in ONE dialog (Use / Choose manually / Cancel); without one it offers Try again / Choose
manually (its six questions) / Cancel. Starting the app stays a SmartPad action. Sending all the time means the order does not matter:
start the app first or the dashboard first.

The app then stays alive across runs (started once per session; it ends after 30 min with no run). It sends
its report (helpers/smartpad_link.py) on STATUS_PORT to whoever sends it this line: AppStatus keeps the
latest, from the cabinet only. Every dashboard Start puts "start=<id>" on the line (a new id per Start, kept
for the run). A Start on a task whose settings the app does not hold, park included, does not launch ROS
yet (start_gate): the app shows ONE dialog, Use / Keep current / End app. After Use the app takes them (a task
of the other park family: it first moves the arm to that park), reports them, and the dashboard launches;
after Keep current it does not. Between runs the app holds the last run's park. Browsing tasks never asks anything. With no report
(an older app, or none heard) the dashboard launches at once, and the app itself refuses a connection
whose start=<id> names other settings than its own, then asks.

Ending a run (RELEASE in the Java): if ROS goes away while the app's hold still runs, the hold ends in an FRI error,
and the cabinet can stop with "Motion Paused, One or more robots are not on the planned path". So once the arm is
parked and still (the status says `held`), the line also carries "release=<start id>" for a moment: the app ends its
hold itself and reports "released": "<start id>", and only then does the dashboard end the launch (server.App.
_release_then_stop). An app that cannot do it ("can_release" missing), or does not answer within RELEASE_TIMEOUT_SEC,
changes nothing: the launch ends as before.

After a run that ended at the park the app moves nothing (SETTLE in the Java). `settle` is SETTLE below; "ptp" asks
for a settling move after every run, as the app did before.
The app's report says when one of its moves stands still waiting for Start, or the arm is off its path between runs
("off_path"): both as "paused", with the operating mode ("mode"); the page then shows a banner.

Best effort, like the app's settings report (helpers/smartpad_link.py) and the TTL commands (ttl.py): a
lost packet is followed by the next one a second later, and nothing else depends on it. Not sent in demo
mode. Run one dashboard at a time: two would both send.
"""
from __future__ import annotations

import json
import math
import os
import socket
import threading
import time
from typing import Callable, Dict, List, Optional, Tuple

import experiments  # noqa: F401  (puts sinthlab_bringup on sys.path)
from sinthlab_bringup.helpers.stiffness_profiles import PARK_KEY, park_of

# The cabinet (KUKA Sunrise controller, KLI port X66) and the app's listening port: SETTINGS_IN_PORT in
# sunrise_controller_code/LbrImpedanceControlServer.java. Sunrise opens UDP 30000-30010 to applications.
CABINET_IP = os.environ.get("KUKA_CABINET_IP", "172.31.1.147")
PORT = 30003
PERIOD_SEC = 1.0
MAGIC = "SINTHLAB_SETTINGS v1"
# The app's report to the dashboard: STATUS_PORT in LbrImpedanceControlServer.java (the same JSON line it
# sends ROS on smartpad_link.SETTINGS_PORT). Sent once a second, so an older report means the app is gone.
STATUS_PORT = 30004
REPORT_FRESH_SEC = 3.0
# The app's settling move after a run (SETTLE in LbrImpedanceControlServer.java): "skip" (none: the arm stays where
# the run left it, at the park) or "ptp" (one after every run, as before 2026-12). A property of the cabinet, not of
# a task, so set for the whole dashboard: KUKA_SMARTPAD_SETTLE=ptp if the next run's hold needs the exact park.
SETTLE_MODES = ("skip", "ptp")
SETTLE = os.environ.get("KUKA_SMARTPAD_SETTLE", "skip")
# How long a launch that is ending waits for the app to end its hold (can_release). The app reports once a second, so
# this is three reports and the time the cabinet takes to end the motion.
RELEASE_TIMEOUT_SEC = 4.0


def _field(text: str) -> str:
    """A value safe inside the line: plain ASCII, no ';' or '=' (the separators)."""
    text = text.replace("·", "-")
    return "".join(c if 32 <= ord(c) < 127 and c not in ";=" else "-" for c in str(text))


def line(key: str, label: str, values: Dict[str, object], start: Optional[str] = None,
         release: Optional[str] = None) -> str:
    """The settings line for one task; `values` holds its smartpad.* parameters and its park pose (PARK_KEY).
    `start` (every dashboard Start, kept for the run) adds "start=<id>"; the app answers each id once.
    `release` (the same id, once that run's arm is parked) adds "release=<id>": the app ends the run's hold."""
    fields = [
        MAGIC,
        f"key={_field(key)}",
        f"task={_field(label)}",
        f"period={int(values['smartpad.send_period_ms'])}",
        f"ip={_field(str(values['smartpad.remote_ip']))}",
        f"profile={_field(str(values['smartpad.stiffness_profile']))}",
        f"damping={float(values['smartpad.damping']):g}",
        f"elbow={float(values['smartpad.nullspace_stiffness']):.1f}",
        f"park={park_of(values[PARK_KEY])}",
        f"settle={SETTLE if SETTLE in SETTLE_MODES else 'skip'}",
    ]
    if start:
        fields.append(f"start={_field(start)}")
    if release:
        fields.append(f"release={_field(release)}")
    return ";".join(fields)


def settings_difference(report: dict, values: Dict[str, object]) -> List[str]:
    """What the app holds (its report) that differs from the task's smartpad.* `values` and park, as
    readable items; empty if it holds exactly these."""
    def num(v) -> float:
        try:
            return float(v)
        except (TypeError, ValueError):
            return math.nan
    out = []
    pairs = [
        ("send period", report.get("send_period_ms"), values["smartpad.send_period_ms"], 1e-6),
        ("damping", report.get("damping"), values["smartpad.damping"], 1e-3),
        ("elbow stiffness", report.get("nullspace_stiffness"), values["smartpad.nullspace_stiffness"], 1e-3),
    ]
    if str(report.get("stiffness_profile")) != str(values["smartpad.stiffness_profile"]):
        out.append(f"stiffness {report.get('stiffness_profile')} (needs {values['smartpad.stiffness_profile']})")
    for name, have, want, tol in pairs:
        if not abs(num(have) - num(want)) <= tol:
            out.append(f"{name} {have} (needs {num(want):g})")
    if str(report.get("remote_ip")) != str(values["smartpad.remote_ip"]):
        out.append(f"remote IP {report.get('remote_ip')} (needs {values['smartpad.remote_ip']})")
    park = park_of(values[PARK_KEY])        # the other park family: Use moves the arm there first
    if str(report.get("park", "elbow_neg")) != park:    # no "park": an app from before the per-task park
        out.append(f"park {report.get('park', 'elbow_neg')} (needs {park})")
    return out


def start_gate(report: Optional[dict], age: float, values: Dict[str, object], token: str,
               waiting: bool = False) -> Tuple[str, str]:
    """Whether a Start may launch ROS now: ("launch" | "wait" | "declined", message). `report` is the app's
    latest (AppStatus), `age` its age in seconds, `values` the task's smartpad.* settings, `token` this
    Start's id (sent as start=<id>), `waiting` True once the Start is pending.

    No current report, or one from an app without keep_alive (an older app, or none running): launch as
    before. The line still carries start=<id>, so an app that stays alive but cannot be heard refuses the
    connection if it holds other settings, and asks. Once pending, a report that stops means the app ended:
    declined. The app answered this Start with Keep current (or found the settings invalid): declined. It
    holds other settings but does not hear the dashboard's line ("listening": false), so no dialog would come:
    declined. It holds other settings: wait for Use on the SmartPad. It is parking, asking or still serving a
    run: wait.
    """
    if report is None or age > REPORT_FRESH_SEC:
        if waiting:
            return "declined", "The SmartPad app stopped reporting (ended?): the run was not started."
        return "launch", "No report from the SmartPad app: starting as before."
    if not report.get("keep_alive"):
        return "launch", "The SmartPad app does not stay alive across runs: starting as before."
    if report.get("answered") == token:
        if report.get("answer") == "keep":
            return "declined", "Keep current was tapped on the SmartPad: the run was not started."
        if report.get("answer") == "invalid":
            return "declined", "The SmartPad app refused these settings (see its log): the run was not started."
    diff = settings_difference(report, values)
    if diff and report.get("listening") is False:
        return "declined", (f"The SmartPad app does not hear the dashboard (UDP {PORT}), so it cannot take this task's "
                            f"settings ({'; '.join(diff)}): the run was not started. Check the network, or end the "
                            f"app and start it again on the SmartPad with this task selected.")
    if diff:
        return "wait", "Tap Use on the SmartPad: the app holds other settings (" + "; ".join(diff) + ")."
    state = report.get("state")
    if report.get("off_path"):
        return "wait", f"Waiting for the SmartPad app: the cabinet paused after the last run. {press_start(report)}"
    if report.get("paused"):
        return "wait", f"Waiting for the SmartPad app: its move is paused. {press_start(report)}"
    if state != "waiting":
        doing = {"parking": "is moving to park", "asking": "shows a dialog",
                 "running": "is still serving the last run", "starting": "is still being set up on the SmartPad",
                 "ending": "is ending after 30 min with no run; this Start keeps it if it arrives in time"
                 }.get(str(state), f"is {state}")
        return "wait", f"Waiting for the SmartPad app: it {doing}."
    return "launch", "The SmartPad app holds these settings."


def can_release(report: Optional[dict], age: float) -> bool:
    """Whether the app can be asked to end its run's hold (module doc): it reports now, says it can, hears the line
    and is serving a run."""
    return (report is not None and age <= REPORT_FRESH_SEC and report.get("can_release") is True
            and report.get("listening") is True and report.get("state") == "running")


def press_start(report: dict) -> str:
    """What to do on the SmartPad for a paused move: in AUT, Start; in T1/T2 (or unknown) the enabling switch too.
    Off its path, the arm first moves back while Start is held, then waits for another press."""
    if report.get("off_path"):
        hold = "Hold Start" if report.get("mode") == "AUT" else "Hold the enabling switch and hold Start"
        return f"{hold} on the SmartPad until the arm stops (it moves back onto its path), then press Start again."
    if report.get("mode") == "AUT":
        return "Press Start on the SmartPad."
    return "Hold the enabling switch and press Start on the SmartPad."


class AppStatus:
    """Listens on STATUS_PORT for the SmartPad app's report and keeps the latest, from `source` (the
    cabinet) only: a report decides whether Start launches, and the page shows it. If the port cannot be
    bound, latest() stays empty and every Start launches as before."""

    def __init__(self, log: Callable[[str, str], None], port: int = STATUS_PORT, source: str = CABINET_IP) -> None:
        self._log = log
        self._source = source
        self._ignored: set = set()
        self._lock = threading.Lock()
        self._report: Optional[dict] = None
        self._rx = 0.0
        self.port: Optional[int] = None
        try:
            self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self._sock.bind(("", port))
        except OSError as exc:
            log(f"SmartPad app status: cannot listen on UDP {port} ({exc}); Start launches without "
                f"checking what the app holds.", "warn")
            return
        self.port = self._sock.getsockname()[1]
        threading.Thread(target=self._listen, name="smartpad-status", daemon=True).start()

    def _listen(self) -> None:
        failing = False
        while True:
            try:
                data, (host, _port) = self._sock.recvfrom(4096)
            except OSError as exc:              # said once; a second's pause so a lasting error cannot spin
                if not failing:
                    failing = True
                    self._log(f"SmartPad app status: receiving on UDP {self.port} failed ({exc}); trying again "
                              f"every second.", "warn")
                time.sleep(1.0)
                continue
            failing = False
            self.accept(host, data)

    def accept(self, host: str, data: bytes) -> bool:
        """Keep `data` as the latest report if it came from the cabinet and is a JSON object."""
        if host != self._source:
            if host not in self._ignored:       # say it once per sender
                self._ignored.add(host)
                self._log(f"SmartPad app status: ignored a report from {host}; only {self._source} (the cabinet, "
                          f"KUKA_CABINET_IP) is listened to.", "warn")
            return False
        try:
            report = json.loads(data.decode("utf-8"))
        except (ValueError, UnicodeDecodeError):
            return False
        if not isinstance(report, dict):
            return False
        self.receive(report)
        return True

    def receive(self, report: dict) -> None:
        with self._lock:
            self._report, self._rx = report, time.monotonic()

    def latest(self) -> Tuple[Optional[dict], float]:
        """The latest report and its age [s]; (None, inf) before the first."""
        with self._lock:
            if self._report is None:
                return None, math.inf
            return dict(self._report), time.monotonic() - self._rx


class SmartPadSender:
    """Sends target()'s line every PERIOD_SEC on a background thread. target() returns (key, label, values)
    or None (nothing to send: no task selected, or its settings are invalid); token() the id of a Start
    waiting for the app, or None; release() the id of the run whose hold the app should end now, or None."""

    def __init__(self, target: Callable[[], Optional[Tuple[str, str, Dict[str, object]]]],
                 log: Callable[[str, str], None], address: Tuple[str, int] = (CABINET_IP, PORT),
                 token: Callable[[], Optional[str]] = lambda: None,
                 release: Callable[[], Optional[str]] = lambda: None) -> None:
        self._target = target
        self._token = token
        self._release = release
        self._log = log
        self._address = address
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._last_error: Optional[str] = None
        self.last_line: Optional[str] = None
        if SETTLE not in SETTLE_MODES:
            log(f"KUKA_SMARTPAD_SETTLE={SETTLE!r} is not one of {list(SETTLE_MODES)}: sending settle=skip.", "warn")
        threading.Thread(target=self._loop, name="smartpad-sender", daemon=True).start()

    def send_once(self) -> Optional[str]:
        """Send the current line now; returns it (None if there was nothing to send)."""
        t = self._target()
        if t is None:
            return None
        text = line(*t, start=self._token(), release=self._release())
        try:
            self._sock.sendto(text.encode("ascii"), self._address)
            self._last_error = None
        except OSError as exc:
            if str(exc) != self._last_error:        # say it once, not every second
                self._last_error = str(exc)
                self._log(f"SmartPad settings: could not send to {self._address[0]}:{self._address[1]} ({exc}); "
                          f"the app will ask its questions instead.", "warn")
        self.last_line = text
        return text

    def _loop(self) -> None:
        while True:
            try:
                self.send_once()
            except Exception as exc:      # never let the thread die: the next second tries again
                self._log(f"SmartPad settings: {exc}", "warn")
            time.sleep(PERIOD_SEC)

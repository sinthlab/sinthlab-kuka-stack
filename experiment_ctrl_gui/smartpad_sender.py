"""The SmartPad app's settings, sent by the dashboard: no clicking through six dialogs on the SmartPad.

Once a second, the dashboard sends one line over UDP to the cabinet (CABINET_IP, PORT) with the settings
of the run it launched, else the task selected on the page (server.App.smartpad_target). While a run
started outside the dashboard (a terminal launch) reports, it sends nothing: that run's settings are not
known here, and the selected task's would name the wrong task.

    SINTHLAB_SETTINGS v1;key=maze;task=Maze - Fixed rails;period=10;ip=172.31.1.148;
        profile=Z lock 2500, X/Y 1000, rot 120;damping=0.7;elbow=30.0;park=elbow_pos

(one line). They come from the task's YAML, `smartpad.*` (helpers/stiffness_profiles.py lists the choices),
with today's per-run edits, and are sent only if stiffness_profiles.task_settings_problem accepts them: a
free-move task gets only the profile its trial guard demands. `park` is the sign of A4 in the task's
move_to_park.target_joint_position (elbow_neg or elbow_pos): the app moves to its own pose for that park, in
position control, and ROS takes over there. LbrImpedanceControlServer listens for a few seconds as it starts; with a line it
shows the settings in ONE dialog (Use / Choose manually / Cancel); without one it offers Try again / Choose
manually (its six questions) / Cancel. Starting the app stays a SmartPad action. Sending all the time means the order does not matter:
start the app first or the dashboard first.

Best effort, like the app's settings report (helpers/smartpad_link.py) and the TTL commands (ttl.py): a
lost packet is followed by the next one a second later, and nothing else depends on it. Not sent in demo
mode. Run one dashboard at a time: two would both send.
"""
from __future__ import annotations

import os
import socket
import threading
import time
from typing import Callable, Dict, Optional, Tuple

import experiments  # noqa: F401  (puts sinthlab_bringup on sys.path)
from sinthlab_bringup.helpers.stiffness_profiles import PARK_KEY, park_of

# The cabinet (KUKA Sunrise controller, KLI port X66) and the app's listening port: SETTINGS_IN_PORT in
# sunrise_controller_code/LbrImpedanceControlServer.java. Sunrise opens UDP 30000-30010 to applications.
CABINET_IP = os.environ.get("KUKA_CABINET_IP", "172.31.1.147")
PORT = 30003
PERIOD_SEC = 1.0
MAGIC = "SINTHLAB_SETTINGS v1"


def _field(text: str) -> str:
    """A value safe inside the line: plain ASCII, no ';' or '=' (the separators)."""
    text = text.replace("·", "-")
    return "".join(c if 32 <= ord(c) < 127 and c not in ";=" else "-" for c in str(text))


def line(key: str, label: str, values: Dict[str, object]) -> str:
    """The settings line for one task; `values` holds its smartpad.* parameters and its park pose (PARK_KEY)."""
    return ";".join([
        MAGIC,
        f"key={_field(key)}",
        f"task={_field(label)}",
        f"period={int(values['smartpad.send_period_ms'])}",
        f"ip={_field(str(values['smartpad.remote_ip']))}",
        f"profile={_field(str(values['smartpad.stiffness_profile']))}",
        f"damping={float(values['smartpad.damping']):g}",
        f"elbow={float(values['smartpad.nullspace_stiffness']):.1f}",
        f"park={park_of(values[PARK_KEY])}",
    ])


class SmartPadSender:
    """Sends target()'s line every PERIOD_SEC on a background thread. target() returns (key, label, values)
    or None (nothing to send: no task selected, or its settings are invalid)."""

    def __init__(self, target: Callable[[], Optional[Tuple[str, str, Dict[str, object]]]],
                 log: Callable[[str, str], None], address: Tuple[str, int] = (CABINET_IP, PORT)) -> None:
        self._target = target
        self._log = log
        self._address = address
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._last_error: Optional[str] = None
        self.last_line: Optional[str] = None
        threading.Thread(target=self._loop, name="smartpad-sender", daemon=True).start()

    def send_once(self) -> Optional[str]:
        """Send the current line now; returns it (None if there was nothing to send)."""
        t = self._target()
        if t is None:
            return None
        text = line(*t)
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

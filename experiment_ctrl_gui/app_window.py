#!/usr/bin/env python3
"""The dashboard in a window of its own: Microsoft Edge in app mode (no tabs, no address bar, its own place in the
taskbar), started on Windows from WSL. Only the window is new: the page is the one any browser shows at the same
address, and closing the window stops nothing.

    python3 app_window.py http://localhost:8080      open a window on a dashboard that is running (`kuka open main`)

server.py --open uses it once its port answers. KUKA_BROWSER names another browser that has --app (Chrome, say).
"""
from __future__ import annotations

import os
import shutil
import socket
import subprocess
import sys
from pathlib import Path
from typing import Optional
from urllib.parse import urlparse

EDGE_ON_WINDOWS = ("/mnt/c/Program Files (x86)/Microsoft/Edge/Application/msedge.exe",
                   "/mnt/c/Program Files/Microsoft/Edge/Application/msedge.exe")


def browser() -> Optional[str]:
    """The browser to open: KUKA_BROWSER, else Edge on Windows, else Edge on this computer. None without one."""
    named = os.environ.get("KUKA_BROWSER")
    if named:
        return shutil.which(named)
    return next((p for p in EDGE_ON_WINDOWS if Path(p).is_file()), None) or shutil.which("microsoft-edge")


def open_window(url: str) -> bool:
    """Open `url` in an app window. False if there is no browser for it, or it did not start."""
    exe = browser()
    if exe is None:
        return False
    try:        # its own session: Ctrl-C in the dashboard's terminal does not reach the browser
        subprocess.Popen([exe, f"--app={url}"], stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                         stderr=subprocess.DEVNULL, start_new_session=True)
    except OSError:
        return False
    return True


def answers(url: str) -> bool:
    """Whether something listens at `url`."""
    at = urlparse(url)
    try:
        socket.create_connection((at.hostname, at.port or 80), timeout=2).close()
    except OSError:
        return False
    return True


def main() -> int:
    if len(sys.argv) != 2 or not sys.argv[1].startswith("http://"):
        print("usage: app_window.py http://localhost:<port>", file=sys.stderr)
        return 2
    url = sys.argv[1]
    if not answers(url):
        print(f"No dashboard is running at {url}.", file=sys.stderr)
        return 1
    if not open_window(url):
        print(f"Microsoft Edge was not found. Open {url} in a browser.", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())

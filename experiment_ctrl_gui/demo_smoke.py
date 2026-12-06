#!/usr/bin/env python3
"""The dashboard end to end, in demo mode: start server.py --demo, then for every task Start it (calibrating the
tare first where Start asks for it), wait for two trials (a session task: a while into its session), Stop, and
check the run ended cleanly and left its rows in trials.csv and sessions.csv. No robot, no ROS; the demo's waits
run KUKA_DEMO_SPEED times faster.

    python3 experiment_ctrl_gui/demo_smoke.py            (exits non-zero on a failure; about a minute)
"""
from __future__ import annotations

import csv
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile
import time
import urllib.error
import urllib.request
from pathlib import Path

HERE = Path(__file__).resolve().parent
SPEED = "20"
TRIALS = 2
SUBJECT = "M1"


class Dashboard:
    def __init__(self) -> None:
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            self.port = s.getsockname()[1]
        self.url = f"http://127.0.0.1:{self.port}"
        self.tmp = Path(tempfile.mkdtemp(prefix="kuka_demo_smoke_"))    # the demo makes its data folder in here
        self.proc = subprocess.Popen([sys.executable, str(HERE / "server.py"), "--demo", "--port", str(self.port)],
                                     env={**os.environ, "KUKA_DEMO_SPEED": SPEED, "TMPDIR": str(self.tmp)},
                                     stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        self.wait(lambda: self.get("/api/state"), 20, "the dashboard to answer")

    def get(self, path: str):
        try:
            with urllib.request.urlopen(self.url + path, timeout=5) as r:
                return json.load(r)
        except (urllib.error.URLError, ConnectionError):
            return None

    def post(self, path: str, **body) -> dict:
        req = urllib.request.Request(self.url + path, data=json.dumps(body).encode(), method="POST",
                                     headers={"Content-Type": "application/json", "X-Experiment-Ctrl": "1"})
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return json.load(r)
        except urllib.error.HTTPError as e:
            return json.load(e)

    def idle(self) -> bool:
        s = self.get("/api/state")
        return bool(s) and s["runner"]["state"] == "idle"

    def wait(self, done, sec: float, what: str):
        end = time.time() + sec
        while time.time() < end:
            got = done()
            if got:
                return got
            time.sleep(0.2)
        raise SystemExit(f"FAIL: timed out after {sec:g} s waiting for {what}")

    def close(self) -> str:
        self.proc.terminate()
        try:
            out, _ = self.proc.communicate(timeout=15)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            out, _ = self.proc.communicate()
        shutil.rmtree(self.tmp, ignore_errors=True)
        return out or ""


def trials(d: Dashboard, key: str) -> list:
    t = d.get(f"/api/run/trials?exp={key}")
    return t["rows"] if t else []


def run_task(d: Dashboard, key: str, unit: str) -> int:
    d.post("/api/select", experiment=key)
    r = d.post("/api/start", experiment=key, subject=SUBJECT)
    if not r.get("ok") and "Calibrate" in r.get("error", ""):
        r = d.post("/api/tare/calibrate", experiment=key)
        assert r.get("ok"), f"{key}: Calibrate refused: {r}"
        d.wait(lambda: d.idle(), 60, f"{key}'s tare calibration to end")
        r = d.post("/api/start", experiment=key, subject=SUBJECT)
    assert r.get("ok"), f"{key}: Start refused: {r}"
    if unit == "session":                     # until Stop: a minute of it (at the demo's speed)
        time.sleep(60 / float(SPEED))
    else:
        d.wait(lambda: len(trials(d, key)) >= TRIALS, 90, f"{TRIALS} trials of {key}")
    assert d.post("/api/stop").get("ok", True), f"{key}: Stop refused"
    d.wait(lambda: d.idle(), 60, f"{key} to stop")
    rows = trials(d, key)
    assert rows, f"{key}: no trials.csv row"
    state = d.get("/api/state")
    assert state["status"] is None or state["status"].get("stale", True), f"{key}: still reporting after Stop"
    return len(rows)


def main() -> int:
    d = Dashboard()
    try:
        r = d.post("/api/subject", subject=SUBJECT)
        assert r.get("ok", True), f"selecting {SUBJECT}: {r}"
        units = {e["key"]: e["unit"] for e in d.get("/api/experiments")}
        keys = list(units)
        for key in keys:
            t0 = time.time()
            n = run_task(d, key, units[key])
            print(f"ok   {key}: {n} {units[key]}s, stopped ({time.time() - t0:.1f} s)")
        data = next(d.tmp.glob("kuka_demo_data_*"))
        with open(data / "sessions.csv", newline="") as f:
            sessions = list(csv.DictReader(f))
        missing = set(keys) - {row.get("experiment") for row in sessions}
        assert not missing, f"no sessions.csv row for {sorted(missing)}"
        print(f"ok   sessions.csv: {len(sessions)} rows, every task")
    except (AssertionError, SystemExit) as exc:
        print(f"FAIL: {exc}")
        print(d.close()[-4000:])
        return 1
    d.close()
    return 0


if __name__ == "__main__":
    sys.exit(main())

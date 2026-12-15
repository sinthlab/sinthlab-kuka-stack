#!/usr/bin/env python3
"""Experiment control dashboard -- a local web page for running the sinthlab KUKA experiments.

    ./run_gui.sh                      # sources ROS + the workspace, then runs this
    python3 server.py --demo          # no robot, no ROS: a simulated experiment, to try the page

Then open http://localhost:8080 . See README.md in this folder.

Serves on 127.0.0.1 only by default: whoever can open this page can start the robot. Standard
library only (plus PyYAML, which ROS already installs), so there is nothing extra to install.
"""
from __future__ import annotations

import argparse
import json
import mimetypes
import queue
import re
import subprocess
import sys
import threading
import time
import traceback
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Dict, List, Optional, Tuple
from urllib.parse import parse_qs, urlparse

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import experiments as ex  # noqa: E402
from params import RETIRED_SETTINGS, ExperimentParams, read_fixed_config, renamed  # noqa: E402
from ros_bridge import DemoBridge, make_bridge  # noqa: E402
import board as cue_board  # noqa: E402
import run_summary  # noqa: E402
import kinematics  # noqa: E402
import install_check  # noqa: E402
from sinthlab_bringup.helpers import maze_gen  # noqa: E402
import profiles  # noqa: E402
import reach_view  # noqa: E402
import reward_volume  # noqa: E402
import calibration  # noqa: E402
from live_view import LiveView  # noqa: E402
import ttl  # noqa: E402
import smartpad_sender  # noqa: E402
import tare  # noqa: E402
import trial_text  # noqa: E402
import settings_check  # noqa: E402
from sinthlab_bringup.helpers import tare_store  # noqa: E402
from sinthlab_bringup.helpers import stiffness_profiles  # noqa: E402
from sinthlab_bringup.helpers import run_identity  # noqa: E402
from sinthlab_bringup.helpers import reward_timing  # noqa: E402
import valve  # noqa: E402
from postprocess import PostProcessor  # noqa: E402
from runner import CLEAN_EXIT_CODES, LaunchRunner  # noqa: E402
from session_history import SessionHistory  # noqa: E402

STATIC = HERE / "static"
STATUS_STALE_SEC = 3.0         # the orchestrator heartbeats every 1 s
LIVE_VIEW_HZ = 15.0            # the live view's position updates
STOP_PARK_TIMEOUT_SEC = 60.0   # Stop: end the launch anyway if the arm has not parked by then
RELEASE_POLL_SEC = 0.05        # how often _await_release looks at the app's report
PENDING_POLL_SEC = 0.25       # a Start waiting for the SmartPad app checks its report this often
CSRF_HEADER = "X-Experiment-Ctrl"   # a cross-site page cannot send a custom header without CORS
CALIBRATION_SUBJECT = "calibration"   # Calibrate's launch: no monkey (tare.py)


class RunLaunch:
    """One dashboard Start, from its first check to the end of its launch: its id (passed as start_id:=,
    and written by the recorder into the run folder: helpers/run_identity.py), the valve claim it holds all
    along (valve.py), its launch process, and its run folder once the recorder has made it."""

    def __init__(self, start_id: str, key: str, subject: str, claim: valve.Claim) -> None:
        self.start_id, self.key, self.subject, self.claim = start_id, key, subject, claim
        self.proc = None                          # the launch, once started
        self.started_at: Optional[float] = None
        self.profile: Optional[dict] = None       # the monkey's profile the run started with
        self.folder: Optional[Path] = None        # bound once found, so later copies cannot replace it
        self.ambiguous: List[Path] = []
        self.closed = False                       # the launch has ended: what was found is final
        self.calibration = False                  # Calibrate: tare_calibration_only:=true (tare.py)

    def find_folder(self) -> Optional[Path]:
        """This run's folder: the one whose run_launch.json has this Start's id. None until the recorder has
        made it, for a launch that never got that far, and if two folders claim the id."""
        if self.folder is not None:
            return self.folder if self.folder.is_dir() else None
        if self.started_at is None or self.closed:
            return None
        found = run_identity.find(ex.DATA, self.start_id, self.key, self.subject, since=self.started_at)
        if len(found) == 1:
            self.folder = found[0]
        self.ambiguous = found if len(found) > 1 else []
        return self.folder


class App:
    def __init__(self, demo: bool, robot_name: str) -> None:
        if demo:            # demo runs write their sessions.csv rows here, never beside real data
            import tempfile
            ex.DATA = Path(tempfile.mkdtemp(prefix="kuka_demo_data_"))
            # and its reward calibrations here: a copy of the real ones, so a demo sweep never lands in the repo
            import shutil
            demo_cal = Path(tempfile.mkdtemp(prefix="kuka_demo_calib_")) / "reward_calibrations"
            if reward_volume.FOLDER.is_dir():
                shutil.copytree(reward_volume.FOLDER, demo_cal)
            else:
                demo_cal.mkdir(parents=True)
            reward_volume.FOLDER = demo_cal
        self.demo = demo
        self.fake_board = cue_board.FakeBoard()      # the Diagnostics page's board, in --demo
        self.fake_cabinet = ttl.FakeCabinet()        # and its TTL outputs
        self.robot_name = robot_name
        self.params: Dict[str, ExperimentParams] = {e.key: ExperimentParams(e) for e in ex.EXPERIMENTS}
        self.sessions = SessionHistory(ex.DATA)
        # The monkey chosen on the dashboard and its profile (profiles.py), applied to every free-move task.
        self.subject = ""
        self.profile: Optional[dict] = None
        self._run_subject: Optional[str] = None
        # The Start under way or running (its id, valve claim, run folder), and the last one that ended.
        self._run_launch: Optional[RunLaunch] = None
        self._last_run_launch: Optional[RunLaunch] = None
        self._launch_lock = threading.Lock()
        # One user of the juice valve at a time: a run, from Start's first check, or a calibration job.
        self.valve = valve.ValveOwner()
        self.settings_lock = threading.RLock()
        self._clients: List[queue.Queue] = []
        self._clients_lock = threading.Lock()
        self.stopping = False   # Stop pressed: the arm is parking, then the launch stops
        self.tare_all: Optional[dict] = None   # Calibrate all under way: {"todo", "done", "total"} (calibrate_all)
        self.runner = LaunchRunner(on_line=lambda e: self.broadcast("log", e),
                                   on_state=self._on_runner_state)
        self.bridge = make_bridge(demo, robot_name, self._on_status)
        if isinstance(self.bridge, DemoBridge):
            self.bridge.attach_log(self.runner.emit)
        if not self.bridge.available:
            self.runner.emit(f"ROS not available: {self.bridge.reason}", "warn")
        self.post = PostProcessor(self.broadcast, self.runner.emit, self._busy)
        self.calib = calibration.Calibrator(demo, self._busy, self.runner.emit, valve_owner=self.valve)
        self.live_view = LiveView(self.bridge)
        # The SmartPad app's settings (smartpad_sender.py): the task selected on the page, or the run's.
        self.selected: Optional[str] = None
        self._run_smartpad: Optional[Tuple[str, str, Dict[str, object]]] = None
        self._smartpad_problem: Optional[str] = None
        # A Start waiting for the app to take its settings (smartpad_sender.start_gate), and the app's report.
        self._pending: Optional[dict] = None
        self._pending_lock = threading.Lock()
        self._run_token: Optional[str] = None
        # The start id of the launch whose hold the app is asked to end (_release_then_stop), until that launch is over.
        self._release: Optional[str] = None
        self._release_lock = threading.Lock()
        self.app_status = None if demo else smartpad_sender.AppStatus(self.runner.emit)
        self.smartpad = (None if demo else
                         smartpad_sender.SmartPadSender(self.smartpad_target, self.runner.emit,
                                                        token=self._start_token,
                                                        release=lambda: self._release))
        threading.Thread(target=self._ticker, daemon=True).start()
        threading.Thread(target=self._live_ticker, daemon=True).start()

    # ------------------------------------------------------------------ events out

    def subscribe(self) -> queue.Queue:
        q: queue.Queue = queue.Queue(maxsize=2000)
        with self._clients_lock:
            self._clients.append(q)
        return q

    def unsubscribe(self, q: queue.Queue) -> None:
        with self._clients_lock:
            if q in self._clients:
                self._clients.remove(q)

    def broadcast(self, kind: str, data) -> None:
        msg = json.dumps({"type": kind, "data": data}, default=str)
        with self._clients_lock:
            for q in list(self._clients):
                try:
                    q.put_nowait(msg)
                except queue.Full:
                    pass     # a stalled tab loses messages rather than stalling the server

    def _ticker(self) -> None:
        while True:
            time.sleep(1.0)
            self.broadcast("state", self.state())

    def smartpad_target(self, quiet: bool = False) -> Optional[Tuple[str, str, Dict[str, object]]]:
        """What the dashboard sends the SmartPad app (smartpad_sender.py), from whatever owns the rig:

          a Start waiting for the app                its own task's settings, with its id (_start_token)
          our launch (running or stopping, and its   the settings it started with, checked at Start
            nodes' heartbeats until they go stale)
          a run started outside the dashboard        nothing: its settings were never checked here (its
                                                     YAML and edits are the terminal's), and the selected
                                                     task's would offer the app the wrong task
          nothing running                            the selected task's, with today's edits

        None if there is nothing to send (no task selected yet, a run outside the dashboard, or the selected
        task's smartpad.* values fail stiffness_profiles.task_settings_problem); the reason is said once in
        the log, unless `quiet`."""
        pending = self._pending
        if pending:
            return pending["key"], pending["label"], pending["values"]
        if (self.runner.running() or self.runner.state != "idle") and self._run_smartpad:
            return self._run_smartpad
        key, message = self.selected, None
        status = self.status()
        if status and not status["stale"]:
            if self._own_heartbeat(status):
                run = self._run_smartpad
                return run if run and run[0] == status.get("experiment") else None
            exp = ex.BY_KEY.get(status.get("experiment"))
            message = (f"SmartPad settings not sent: {exp.label if exp else status.get('experiment') or 'an experiment'} "
                       f"is running outside the dashboard, and its settings are not known here. If the app "
                       f"asks, choose them on the SmartPad.")
        elif key not in self.params:
            return None
        else:
            problem = stiffness_profiles.task_settings_problem(key, self.params[key].current())
            if problem:
                message = (f"SmartPad settings for {ex.BY_KEY[key].label} not sent: {problem}. "
                           f"The app will ask its questions instead.")
        if not quiet and message != self._smartpad_problem:
            self._smartpad_problem = message
            if message:
                self.runner.emit(message, "warn")
        if message:
            return None
        values = self.params[key].current()
        return key, ex.BY_KEY[key].label, {k: values[k] for k in stiffness_profiles.SETTINGS}

    def _start_token(self) -> Optional[str]:
        """The id sent as start=<id> (the Start's start_id): a Start waiting for the app, else the run's own
        Start while its launch runs or ends."""
        pending = self._pending
        if pending:
            return pending["launch"].start_id
        return self._run_token if (self.runner.running() or self.runner.state != "idle") else None

    def _own_heartbeat(self, status: dict) -> bool:
        """True if `status` comes from our own launch, which has ended: same task, received before its nodes
        were gone (LaunchRunner.ours_until; they can outlive ros2 launch by a few seconds, and their last
        heartbeat stays fresh for STATUS_STALE_SEC after). Such a heartbeat is not a run outside the
        dashboard: the banner, Start, Stop and the SmartPad sender all ask this."""
        until = self.runner.ours_until()
        return (until is not None and self.runner.state == "idle"
                and status.get("experiment") == self.runner.experiment
                and float(status.get("_rx", 0.0)) <= until)

    def select(self, key: str) -> dict:
        """The task selected on the page: its SmartPad settings are sent while nothing runs."""
        if key not in self.params:
            raise KeyError(f"unknown experiment {key}")
        self.selected = key
        return {"ok": True}

    def maze_subject(self) -> str:
        """The monkey today's maze is drawn for (maze.seed 0): the running one's, else the one selected."""
        return (self._run_subject if self.runner.running() else None) or self.subject or ""

    def maze_drawing(self, key: str) -> dict:
        """The generated maze as it is in force: the run's live values while it runs (and any change queued for the
        next trial, marked), else this card's settings for the next run. {maze, pending, error}."""
        p = self.params[key]
        values = dict(p.current())
        if "maze.turns" not in values:
            return {"maze": None, "pending": False, "error": "not a generated maze"}
        pending = False
        if self.runner.running() and self.runner.experiment == key:
            st = self.status() or {}
            values.update(st.get("live") or {})
            queued = {k: v for k, v in (st.get("pending") or {}).items() if k.startswith("maze.")}
            pending = bool(queued)
            values.update(queued)
        try:
            maze = maze_gen.maze_for(values, self.maze_subject())
        except (KeyError, TypeError, ValueError) as exc:
            return {"maze": None, "pending": pending, "error": str(exc)}
        s = maze.settings
        return {"maze": {**maze.drawing(), "area": {"left": s.left_m, "right": s.right_m, "depth": s.depth_m},
                         "cell": s.cell_m, "radius": s.corner_radius_m, "todays": not s.seed},
                "pending": pending, "error": None}

    def live_update(self) -> None:
        """Point the live view at the running experiment, with the parameters it runs with."""
        exp = self.running_experiment()
        status = self.status()
        self.live_view.update(exp.key if exp else None,
                              {**self.params[exp.key].current(), "_subject": self._run_subject or self.subject}
                              if exp else {},
                              status if status and not status["stale"] else None)

    def _live_ticker(self) -> None:
        while True:
            time.sleep(1.0 / LIVE_VIEW_HZ)
            with self._clients_lock:
                listening = bool(self._clients)
            if not listening:
                continue
            try:
                self.live_update()
                s = self.status()
                self.broadcast("live", self.live_view.live(s if s and not s["stale"] else None))
            except Exception as exc:       # the view must never take the dashboard down
                self.runner.emit(f"live view: {exc}", "warn")
                time.sleep(2.0)

    # ------------------------------------------------------------------ state

    def status(self) -> Optional[dict]:
        s = self.bridge.status()
        if s is None:
            return None
        s = dict(s)
        s["age"] = time.time() - s.get("_rx", 0)
        s["stale"] = s["age"] > STATUS_STALE_SEC
        return s

    def state(self) -> dict:
        r = self.runner
        status = self.status()
        external = (r.state == "idle" and status is not None and not status["stale"]
                    and not self._own_heartbeat(status))
        return {
            "runner": {"state": r.state, "experiment": r.experiment, "started_at": r.started_at,
                       "exit_code": r.exit_code, "command": r.command, "params_file": r.params_file,
                       "exit_failed": r.exit_code is not None and r.exit_code not in CLEAN_EXIT_CODES,
                       "forced": r.forced,         # Stop needed SIGTERM or SIGKILL: did not stop cleanly
                       "log_path": str(r.log_path) if r.log_path else None},
            "ros": {"available": self.bridge.available, "reason": self.bridge.reason, "demo": self.demo},
            "status": status,
            "external": external,
            "robot": self.bridge.robot(),
            "stopping_now": self.stopping,
            "data_folder": self.data_folder(),
            "edited": {k: len(p.edits) for k, p in self.params.items()},
            "edited_names": {k: sorted(_plain_name(n) for n in p.edits) for k, p in self.params.items() if p.edits},
            "session_edited_names": {k: sorted(_plain_name(n) for n in p.session_edits)
                                     for k, p in self.params.items() if p.session_edits},
            "subject": self.subject,
            "profile": ({"version": self.profile["version"], "updated": self.profile["updated"]}
                        if self.profile else None),
            "smartpad_sending": self._smartpad_sending(),
            "smartpad_app": self._smartpad_app(),
            "pending_start": self._pending_state(),
            "reward_warning": self._reward_warning(),
        }

    def _reward_warning(self) -> str:
        """The running task's long-reward warning (reward_timing.py), with the changes waiting for the next trial;
        /api/params has each task's for its next run."""
        exp = self.running_experiment()
        return reward_timing.warning(exp.key, self._values_in_effect(exp.key)) if exp else ""

    def _pending_state(self) -> Optional[dict]:
        pending = self._pending
        return {"key": pending["key"], "task": pending["label"], "message": pending["message"]} if pending else None

    def check_not_waiting(self, key: str) -> None:
        """A Start waiting for the SmartPad app launches with the settings it had when Start was pressed checked
        again (_watch_pending): an edit made meanwhile would go into that run unseen. Refused until it launches
        or Cancel start drops it."""
        pending = self._pending
        if pending and pending["key"] == key:
            raise RuntimeError(f"{pending['label']} is waiting for Use on the SmartPad: its settings are locked "
                               f"until it starts. Press Cancel start to change them.")

    def _smartpad_app(self) -> Optional[dict]:
        """For the checklist: what the SmartPad app last reported on smartpad_sender.STATUS_PORT. None in demo."""
        if self.app_status is None:
            return None
        report, age = self.app_status.latest()
        if report is None:
            return {"alive": False}
        return {"alive": age <= smartpad_sender.REPORT_FRESH_SEC, "keep_alive": bool(report.get("keep_alive")),
                "state": report.get("state"), "profile": report.get("stiffness_profile"), "park": report.get("park"),
                "task": report.get("task"), "runs": report.get("runs"), "age": round(age, 1),
                "mode": report.get("mode"), "paused": bool(report.get("paused")),
                "press": smartpad_sender.press_start(report)}

    def _smartpad_sending(self) -> Optional[dict]:
        """For the checklist: which task's settings go to the SmartPad app now, and where."""
        t = None
        try:
            t = self.smartpad_target(quiet=True)
        except Exception:      # a half-loaded YAML: say nothing this second
            pass
        if t is None:
            return None
        return {"key": t[0], "task": t[1], "to": f"{smartpad_sender.CABINET_IP}:{smartpad_sender.PORT}",
                "demo": self.demo}

    # ------------------------------------------------------------------ the monkey and its profile
    def select_subject(self, subject: str, clear_edits: bool = False) -> dict:
        """Load the monkey's profile and saved live edits. Clear only transferable session edits."""
        subject = check_subject(subject)
        pending = self._pending
        if pending and not pending["launch"].calibration and subject != pending["subject"]:
            raise RuntimeError(f"{pending['label']} is waiting for the SmartPad app for {pending['subject']}: "
                               f"Cancel start before changing the monkey")
        busy = self.runner.running() and self.runner.experiment
        if busy and subject != self.subject:
            raise RuntimeError(f"{busy} is running for {self.subject or 'another subject'}: stop it before changing the monkey")
        profile = None if subject == profiles.SUBJECT_TEST else profiles.load(subject)
        if clear_edits:
            for p in self.params.values():
                p.session_edits.clear()
        loaded = subject != self.subject
        if loaded:
            for p in self.params.values():
                try:
                    p.live_edits = p.load_live_edits(subject)
                except (OSError, ValueError) as exc:
                    p.live_edits = {}
                    self.runner.emit(f"Could not load {subject}'s live edits for {p.exp.label}: {exc}", "warn")
                if getattr(p, "discarded_edits", None):
                    self.runner.emit(f"Discarded {subject}'s saved {', '.join(p.discarded_edits)} for {p.exp.label}: "
                                     "the go and reward cues are the same in every task (standard_cues.py)", "warn")
                for old, new in getattr(p, "renamed_edits", []):
                    self.runner.emit(f"Carried {subject}'s saved {old} ({p.live_edits.get(new)!r}) over to its new "
                                     f"name, {new}, for {p.exp.label}.", "gui")
                retired = getattr(p, "retired_edits", [])
                for name in retired:
                    self.runner.emit(f"Dropped {subject}'s saved {name} for {p.exp.label}: "
                                     f"{RETIRED_SETTINGS[name]}", "warn")
                if retired or getattr(p, "discarded_edits", None) or getattr(p, "renamed_edits", None):
                    try:
                        p.save_live_edits(subject)      # once: the warning does not come back on the next select
                    except OSError as exc:
                        self.runner.emit(f"Could not save {subject}'s live edits for {p.exp.label}: {exc}", "warn")
        self.subject = subject
        self.profile = profile
        self._apply_profile()
        for p in self.params.values() if loaded else ():
            # Saved before a check existed (an N-Choice p_min above its p_max), or a setting no longer live:
            # Start refuses them, so say so now.
            problem = p.saved_edits_problem(p.current()) if p.live_edits else None
            if problem:
                self.runner.emit(f"{subject}'s saved live edits for {p.exp.label} cannot be used: {problem}. "
                                 f"Change them under All settings, or reset them, before Start.", "warn")
        tag = f"profile v{self.profile['version']}" if self.profile else (
            "no profile: the task YAMLs" if subject != profiles.SUBJECT_TEST else "test: the task YAMLs")
        self.runner.emit(f"Monkey: {subject} ({tag})", "gui")
        self.broadcast("state", self.state())
        return {"ok": True, "subject": subject, "profile": self.profile}

    def _apply_profile(self) -> None:
        """Apply the profile to every experiment but a running one (it keeps the profile it started with,
        and gets the new one when it ends). Today's edits that now equal the profile are no longer edits."""
        running = self.runner.experiment if self.runner.running() else None
        for key, p in self.params.items():
            if key == running:
                continue
            p.profile = self.profile
            base = p.base()
            p.session_edits = {n: v for n, v in p.session_edits.items() if base.get(n) != v}
            remaining = {n: v for n, v in p.live_edits.items() if base.get(n) != v}
            if remaining != p.live_edits:
                p.live_edits = remaining
                self._save_live_edits(p)

    def _save_live_edits(self, p: ExperimentParams) -> Optional[str]:
        try:
            p.save_live_edits(self.subject)
        except (OSError, ValueError) as exc:
            warning = f"Could not save {self.subject}'s live edits for {p.exp.label}: {exc}"
            self.runner.emit(warning, "warn")
            return warning
        return None

    def edit_params(self, p: ExperimentParams, name: str, raw) -> object:
        before = dict(p.session_edits)
        before_live = dict(p.live_edits)
        values_before = p.current()
        value = p.set_edit(name, raw)
        problem = settings_check.problem(p.exp.key, p.current(), settings_check.EDIT, self.maze_subject(),
                                         before=values_before)
        if not problem and p.live_edits != before_live:
            problem = self._save_live_edits(p)
        if problem:
            p.session_edits = before
            p.live_edits = before_live
            raise ValueError(problem)
        return value

    def profile_info(self) -> dict:
        return {"subject": self.subject, "profile": self.profile, "layout": profiles.describe(),
                "names": profiles.names(), "recent": recent_subjects(self.session_rows()),
                "changes": profiles.changes(self.subject) if self.subject else []}

    def _values_in_effect(self, key: str) -> Dict[str, object]:
        """A task's values: while it runs, with the live values the node reports -- and those accepted
        for the next trial, so a change just made can be saved before it takes effect."""
        p = self.params[key]
        vals = p.current()
        st = self.status() or {}
        if self.running_experiment() and self.running_experiment().key == key and not st.get("stale"):
            vals.update(st.get("live") or {})
            vals.update(st.get("pending") or {})
        return vals

    def profile_diff(self, key: str) -> List[dict]:
        if not self.subject or self.subject == profiles.SUBJECT_TEST:
            return []
        return profiles.diff(self.profile, ex.BY_KEY[key], self._values_in_effect(key))

    def save_profile(self, body: dict) -> dict:
        """Save to the monkey's profile: `values` {field: value} for every task, `task_only` {field: value}
        (the reward) for the task `exp` only (None removes that task's own value)."""
        if not self.subject:
            raise ValueError("Choose a monkey first")
        if self.subject == profiles.SUBJECT_TEST:
            raise ValueError("'test' is for runs without an animal: it has no profile")
        key = str(body.get("exp") or "")
        task_only = dict(body.get("task_only") or {})
        if task_only and key not in ex.BY_KEY:
            raise KeyError(f"unknown experiment {key}")
        by = ex.BY_KEY[key].label if key in ex.BY_KEY else "profile editor"
        values = dict(body.get("values") or {})
        if body.get("from_task"):        # a new profile from what this task runs with now
            if key not in ex.BY_KEY:
                raise KeyError(f"unknown experiment {key}")
            values = {**profiles.from_task(ex.BY_KEY[key], self._values_in_effect(key)), **values}
        reach_map = None
        if body.get("reach_map_run"):     # the reach from a Reach Map run: keep a record of the map with it
            data = self.reach_map(key or "reach_map", str(body["reach_map_run"]))
            if data.get("run_subject") != self.subject:
                raise ValueError("Select the subject recorded in this Reach Map before saving it to a profile.")
            reach_map = {**reach_view.record(data), "saved": time.strftime("%Y-%m-%d %H:%M")}
        prof = profiles.save(self.subject, values, by,
                             {key: task_only} if task_only else None, str(body.get("note") or ""), reach_map)
        self.profile = prof
        self._apply_profile()
        self.runner.emit(f"{self.subject}'s profile saved: v{prof['version']} (from {by})", "gui")
        self.broadcast("state", self.state())
        return {"ok": True, "profile": prof}

    def _busy(self) -> Optional[str]:
        """The experiment running now (here or in a terminal), if any."""
        if self.runner.running():
            return self.runner.experiment or "an experiment"
        st = self.status()
        return st.get("experiment") or "an experiment" if st and not st["stale"] else None

    def data_folder(self) -> Optional[str]:
        """The run folder of the dashboard's run (running, or the last one), found by its Start id: never
        another recording of the same monkey and task, however recently it was copied or changed."""
        launch = self._run_launch if self._run_launch and self._run_launch.started_at else self._last_run_launch
        folder = launch.find_folder() if launch else None
        return str(folder) if folder else None

    def _last_run(self, key: str) -> Optional[str]:
        """Between runs: the last run of this task for the monkey selected (any monkey if none is). The
        dashboard's own last run if it is one, else the run of that task and monkey that STARTED last (its
        folder name), so a copied older recording, or another monkey's, never stands in for it."""
        subject = self.subject or None
        last = self._last_run_launch
        if last and last.key == key and (subject is None or last.subject == subject):
            folder = last.find_folder()
            if folder:
                return str(folder)
        folder = run_identity.latest(ex.outcome_tables.run_folders(ex.DATA, key, subject))
        return str(folder) if folder else None

    def _on_status(self, status: dict) -> None:
        try:
            if hasattr(self, "live_view"):
                self.live_update()      # at once, so the live view anchors at the moment of "armed"
        except Exception as exc:
            self.runner.emit(f"live view: {exc}", "warn")
        self.broadcast("state", self.state())
        # Stop: the orchestrator ends the trial at once and parks; once it reports holding there (the arm parked
        # and still), the app ends its hold and the launch ends.
        if self.stopping and status.get("held") and self.runner.running():
            self._release_then_stop("the arm is parked and holding")
        # The arm lost (actions/command_watch.py): ROS cannot move it, so the launch ends at once and the SmartPad app
        # takes the arm.
        if status.get("phase") == "arm_lost" and self.runner.running():
            self.stopping = False
            self.runner.emit(f"ARM LOST: {status.get('phase_arg')}. ROS cannot move the arm: ending the launch so the "
                             "SmartPad app takes it and holds it. Clear the space around the arm, then choose Move to "
                             "park on the SmartPad.", "error")
            self.runner.stop("ROS lost control of the arm")
        # Calibrate: once the calibration is saved (or refused) and the arm holds at park, the launch ends.
        launch = self._run_launch
        if (launch is not None and launch.calibration and status.get("held") and self.runner.running()
                and status.get("phase") in ("tare_saved", "tare_not_saved")):
            self._release_then_stop("the calibration is over and the arm is parked")

    def _release_then_stop(self, reason: str) -> None:
        """End the launch, the arm parked and holding: the SmartPad app ends its hold first, then ROS leaves
        (smartpad_sender, "Ending a run"). At once if the app cannot (older app, no report, demo). Called with every
        status while the arm is held, so only the first call for a launch counts. `stopping` stays set while the app
        is asked: Stop pressed again ends the launch without waiting."""
        with self._release_lock:
            if self._release is not None:
                return                      # asked already; _await_release ends the launch
            report, age = self.app_status.latest() if self.app_status is not None else (None, float("inf"))
            token, proc = self._run_token, self.runner.proc
            ask = bool(token) and self.runner.state == "running" and smartpad_sender.can_release(report, age)
            if ask:
                self._release = token
        if not ask:
            self.stopping = False
            self.runner.stop(reason)
            return
        self.runner.emit("The arm is parked: asking the SmartPad app to end its hold before ROS leaves.", "gui")
        self._send_now()
        threading.Thread(target=self._await_release, args=(token, proc, reason), name="smartpad-release",
                         daemon=True).start()

    def _await_release(self, token: str, proc, reason: str) -> None:
        """End the launch `proc` once the app reports that it ended the hold of Start `token`, or after
        RELEASE_TIMEOUT_SEC. Never touches a later launch."""
        deadline = time.monotonic() + smartpad_sender.RELEASE_TIMEOUT_SEC
        released = False
        while not released and time.monotonic() < deadline:
            if self._release != token or self.runner.state != "running":
                return                      # ended otherwise meanwhile: Stop pressed again, or the launch is over
            released = (self.app_status.latest()[0] or {}).get("released") == token
            if not released:
                time.sleep(RELEASE_POLL_SEC)
        if not released:
            self.runner.emit(f"The SmartPad app did not end its hold within {smartpad_sender.RELEASE_TIMEOUT_SEC:g} s; "
                             f"ending the launch anyway. If the SmartPad says Motion Paused, hold Start until the arm "
                             f"stops, then press it again.", "warn")
        if self._release == token:
            self.stopping = False
            self.runner.stop(reason + (", and the SmartPad app has ended its hold" if released else ""), only=proc)

    def _on_runner_state(self) -> None:
        if self.runner.state == "idle":
            with self.settings_lock:
                if self.runner.state == "idle":
                    if isinstance(self.bridge, DemoBridge):
                        self.bridge.launch_ended()
                    self.stopping = False
                    self._release = None
                    launch = self._ended_launch()
                    if launch:
                        self._finish_launch(launch)
                        if launch.calibration and self.tare_all is not None:
                            self._calibrate_all_after(launch)
                    self._apply_profile()    # a profile saved during the run reaches this task now
        self.broadcast("state", self.state())

    # ------------------------------------------------------------------ a Start's launch and its valve claim

    def _reserve(self, key: str, subject: str) -> RunLaunch:
        """Claim the valve for a Start, before any of its checks, and give it its id. Refused while a
        calibration job dispenses, a Diagnostics pulse goes out, or another Start is under way or ending."""
        label = ex.BY_KEY[key].label
        try:
            claim = self.valve.claim("run", label)
        except valve.ValveBusy as exc:
            h = exc.holder
            if h.kind == "calibration":
                raise RuntimeError(f"Reward calibration is using the valve ({h.label}): wait for it, or "
                                   f"stop it on the Reward calibration page") from None
            if h.kind == "run":
                raise RuntimeError(f"{h.label} is starting or still ending: wait for it") from None
            raise RuntimeError(f"{h.label} is using the valve: try again in a moment") from None
        launch = RunLaunch(run_identity.new_start_id(), key, subject, claim)
        with self._launch_lock:
            self._run_launch = launch
        return launch

    def _drop_launch(self, launch: RunLaunch) -> bool:
        """A Start that did not launch (a check refused it, an error, a cancel): forget it, free the valve.
        Once its launch process exists, nothing is dropped (False): the launch keeps the valve and its record
        until the runner reports it ended (_on_runner_state), which writes its profile copy and sessions.csv
        row as usual."""
        with self._launch_lock:
            if launch.proc is not None:
                return False
            if self._run_launch is launch:
                self._run_launch = None
        launch.claim.release()
        return True

    def _run_process(self, launch: RunLaunch, key: str, cmd: list, params_file: Optional[str]) -> None:
        """runner.start, binding the launch to its process even if start raises after the process began
        (e.g. a state broadcast that failed), so the error cannot free the valve of a running launch."""
        before = self.runner.proc
        try:
            self.runner.start(key, cmd, params_file)
        finally:
            proc = self.runner.proc
            if proc is not None and proc is not before:
                with self._launch_lock:
                    launch.proc = proc

    def _after_launch_error(self, exc: BaseException) -> None:
        """An error after the launch began (a log line, a broadcast): logged, the run goes on."""
        try:
            self.runner.emit(f"Started, but the dashboard hit an error after the launch began "
                             f"({type(exc).__name__}: {exc}). The run goes on; Stop ends it as usual.", "warn")
        except Exception:
            traceback.print_exc()

    def _ended_launch(self) -> Optional[RunLaunch]:
        """The dashboard's launch, once its process has ended (taken once). None while a Start is still
        being checked, or its launch runs."""
        with self._launch_lock:
            launch = self._run_launch
            if launch is None or launch.proc is None:
                return None
            if self.runner.proc is launch.proc and launch.proc.poll() is None:
                return None
            self._run_launch, self._last_run_launch = None, launch
            return launch

    def _finish_launch(self, launch: RunLaunch) -> None:
        """The run is over: the profile it started with beside its recording, its sessions.csv row, and the
        valve back. Only into the folder with this Start's id; a launch that made none writes nothing."""
        try:
            if launch.calibration:
                launch.closed = True
                rec = tare_store.by_start_id(tare_store.load_all(ex.DATA), launch.start_id)
                self.runner.emit(f"Tare calibration saved ({rec['id']}): tare {rec['tare_n']} N, resting sag "
                                 f"{rec['rest_offset_mm']} mm. Runs at this start pose under {rec['stiffness_profile']} "
                                 f"use it for {self._max_age_text(launch.key)}." if rec else
                                 "The calibration run ended without saving a calibration (see the log above).",
                                 "gui" if rec else "warn")
                return
            folder = launch.find_folder()
            launch.closed = True
            if folder:
                if launch.profile:
                    _profile_copy(self, str(folder), launch.profile)
                threading.Thread(target=_session_row, args=(self, str(folder)), daemon=True).start()
            elif launch.ambiguous:
                self.runner.emit(f"Several folders carry this run's Start id {launch.start_id} "
                                 f"({', '.join(p.name for p in launch.ambiguous)}): no profile copy written and "
                                 f"nothing added to sessions.csv. Rebuild with analysis/outcome_tables.py.", "warn")
            else:
                self.runner.emit(f"This run left no recording folder (Start id {launch.start_id}): nothing to add "
                                 f"to sessions.csv.", "gui")
        finally:
            launch.claim.release()

    # ------------------------------------------------------------------ actions

    def running_experiment(self) -> Optional[ex.Experiment]:
        """The experiment live controls address: ours if we launched it, else whatever is reporting."""
        if self.runner.running() and self.runner.experiment:
            return ex.BY_KEY[self.runner.experiment]
        s = self.status()
        if s and not s["stale"] and s.get("experiment") in ex.BY_KEY:
            return ex.BY_KEY[s["experiment"]]
        return None

    def tare_status(self, key: str) -> dict:
        """The top bar: the selected task's saved tare calibration (tare.py), and what Calibrate all would
        measure (`all`: one line per start pose, the task whose launch measures it first)."""
        others = {k: p.current() for k, p in self.params.items()}
        records = tare_store.load_all(ex.DATA)
        out = tare.status(key, others[key], records, others)
        out["all"] = [_group_text(g) for g in tare.plan(others, records, key)]
        out["all_running"] = self.tare_all is not None
        out["fresh_min"] = tare.FRESH_MIN
        return out

    def _max_age_text(self, key: str) -> str:
        return f"{tare._max_age(self.params[key].current()):g} h"

    def calibrate(self, key: str) -> dict:
        """Calibrate: the selected task's launch measures the tare with the chair empty, saves it and ends
        (tare_calibration_only:=true). A Start in every other way: the same checks, the valve claim, the
        SmartPad settings. Not for a monkey: recorded under the subject `calibration`, beside the calibrations."""
        if not tare.applies(self.params[key].current()):
            raise ValueError(f"{ex.BY_KEY[key].label} has no tare calibration")
        return self.start(key, calibrate=True)

    def calibrate_all(self) -> dict:
        """Calibrate all: one calibration launch per start pose and stiffness profile the tasks use (tare.plan),
        one after another, each started as soon as the one before has saved its calibration and ended. Each is a
        Calibrate (all of Start's checks). The SmartPad app stays alive between them: a launch whose stiffness
        profile the app does not hold waits for Use on the SmartPad (the Free Move group is Uniform 1000, the
        others the Z lock; all are elbow-positive, so Use moves nothing), and a launch dropped while it waits
        (Keep current, Cancel start, Stop) ends the sequence. A start pose measured in the last tare.FRESH_MIN minutes is skipped, so pressing it again after a stop
        or a failure measures what is left. Stop ends the sequence."""
        if self.tare_all is not None:
            raise RuntimeError("Calibrate all is already under way: Stop ends it")
        others = {k: p.current() for k, p in self.params.items()}
        todo = tare.plan(others, tare_store.load_all(ex.DATA), self.selected)
        if not todo:
            msg = (f"Every start pose the tasks use was calibrated in the last {tare.FRESH_MIN:g} min: "
                   f"nothing to measure.")
            self.runner.emit(msg, "gui")
            return {"ok": True, "message": msg}
        self.tare_all = {"todo": todo, "done": [], "total": len(todo)}
        self.runner.emit(f"Calibrate all: {len(todo)} start poses, one launch each: "
                         + "; ".join(_group_text(g) for g in todo)
                         + ". Keep the chair empty. The SmartPad app stays alive between launches: tap Use when it asks for "
                         "another stiffness profile.", "gui")
        try:
            self._calibrate_next()
        except BaseException:
            self.tare_all = None
            raise
        return {"ok": True}

    def _calibrate_next(self) -> None:
        q = self.tare_all
        g = q["todo"].pop(0)
        self.runner.emit(f"Calibrate all, {len(q['done']) + 1} of {q['total']}: {g['label']} "
                         f"({g['profile']}). If the SmartPad asks for this profile, tap Use.", "gui")
        self.start(g["key"], calibrate=True)

    def _calibrate_all_after(self, launch: RunLaunch) -> None:
        """A Calibrate all launch has ended (runner thread, settings_lock held): the next one, in its own
        thread so this callback returns; the sequence ends at the first launch that saved nothing."""
        q = self.tare_all
        if tare_store.by_start_id(tare_store.load_all(ex.DATA), launch.start_id) is None:
            self.tare_all = None
            left = len(q["todo"]) + 1
            self.runner.emit(f"Calibrate all stopped: {left} of {q['total']} start poses not measured. Press "
                             f"Calibrate all again for those.", "warn")
            return
        q["done"].append(launch.key)
        if not q["todo"]:
            self.tare_all = None
            self.runner.emit(f"Calibrate all done: {q['total']} start poses measured.", "gui")
            return

        def next_launch():
            with self.settings_lock:
                if self.tare_all is not q:
                    return
                try:
                    self._calibrate_next()
                except Exception as exc:
                    self.tare_all = None
                    self.runner.emit(f"Calibrate all stopped: {exc}", "warn")
            self.broadcast("state", self.state())
        threading.Thread(target=next_launch, daemon=True).start()

    def _end_calibrate_all(self, launch: RunLaunch, why: str) -> None:
        """A Calibrate all launch that waited for the SmartPad app was dropped (Keep current, Cancel start, the
        app stopped hearing or reporting, a re-check refused it): no launch ends, so _calibrate_all_after never
        runs. End the sequence here, with the reason."""
        q = self.tare_all
        if not launch.calibration or q is None:
            return
        self.tare_all = None
        left = len(q["todo"]) + 1
        self.runner.emit(f"Calibrate all stopped ({why}): {left} of {q['total']} start poses not measured. Press "
                         f"Calibrate all again for those.", "warn")

    def start(self, key: str, subject: str = "", calibrate: bool = False) -> dict:
        pending = self._pending
        if pending:
            raise RuntimeError(f"{pending['label']} is waiting for the SmartPad app ({pending['message']}) "
                               f"Press Cancel start first.")
        exp = ex.BY_KEY[key]
        subject = CALIBRATION_SUBJECT if calibrate else check_subject(subject or self.subject)
        if not calibrate and subject != self.subject:
            self.select_subject(subject)
            if profiles.applies_to(exp) or self.params[key].live_edits:
                raise RuntimeError(f"Monkey set to {subject}. Check the settings, then press Start again.")
        if self.runner.state != "idle" or self.runner.running():
            raise RuntimeError(f"{self.runner.experiment} is already running; stop it first")
        # The valve is ours from here (a calibration job cannot start during the checks below, nor while this
        # Start waits for the SmartPad app), and is given back if any of them refuses, or when the launch ends.
        launch = self._reserve(key, subject)
        launch.calibration = calibrate
        try:
            plan = self._prepare(launch, key, subject)
            # Every Start sends "start=<id>" (its start_id; the app answers each id once) and keeps it for the
            # run. The SmartPad app stays alive across runs: launch once it holds these settings and park.
            if self.app_status is not None:
                report, age = self.app_status.latest()
                verdict, msg = smartpad_sender.start_gate(report, age, plan["values"], launch.start_id)
                if verdict == "declined":           # e.g. an app that cannot hear the dashboard: no dialog would come
                    raise RuntimeError(msg)
                if verdict != "launch":
                    pending = {"key": key, "label": exp.label, "subject": subject, "values": plan["values"],
                               "launch": launch, "message": msg}
                    with self._pending_lock:
                        self._pending = pending
                    self._send_now()
                    self.runner.emit(f"{exp.label}: {msg} The run starts by itself; Cancel start to drop it.", "gui")
                    threading.Thread(target=self._watch_pending, args=(pending,), name="pending-start",
                                     daemon=True).start()
                    return {"ok": True, "pending": True, "message": msg}
            self._launch(launch, plan)
        except BaseException as exc:
            if self._drop_launch(launch):
                with self._pending_lock:
                    if self._pending and self._pending["launch"] is launch:
                        self._pending = None
                raise
            self._after_launch_error(exc)        # it runs: report the error, keep the claim, do not fail Start
        if launch.proc is not None and launch.proc.poll() is not None and self.runner.state == "idle":
            self._on_runner_state()          # it ended at once, before the launch was bound to it
        return {"ok": True}

    def _prepare(self, launch: RunLaunch, key: str, subject: str) -> dict:
        """Start's checks and what it launches, with the valve claimed (start): at Start, and again when a Start
        that waited for the SmartPad app launches. Raises with the reason if it may not start."""
        exp = ex.BY_KEY[key]
        s = self.status()
        if s and not s["stale"] and not self._own_heartbeat(s):
            raise RuntimeError(f"{s.get('experiment')} is already running outside the dashboard "
                               f"({s.get('node')}). Stop it in its terminal first.")
        if not self.demo:
            # The arm must run this checkout's code: the settings come from here (install_check.py).
            stale = install_check.problem(ex.REPO) or install_check.lbr_guard_problem()
            if stale:
                raise RuntimeError(f"Not starting: {stale}")
            # Leftovers of an earlier run (e.g. an old ros2_control_node holding the FRI connection) make
            # a new launch hang at its controller spawners: end them first. A live experiment started
            # outside the dashboard was refused above, so anything matching now is a leftover (our last
            # run's nodes included, if they are still ending).
            self.runner.clean_leftovers()
            left = self.runner.leftovers()
            if left:
                raise RuntimeError("Could not end processes from an earlier run: "
                                   + "; ".join(f"{pid}: {cmd}" for pid, cmd in left[:4]))
        p = self.params[key]
        p.reload()                               # pick up YAML edits made since the page loaded
        self._apply_profile()                    # include a profile saved during the previous run
        current = p.current()
        problem = p.saved_edits_problem(current)
        if problem:
            raise ValueError(f"Not starting: {problem}. Review or reset the saved live edits.")
        problem = settings_check.problem(key, current, settings_check.START, subject)   # before anything launches
        if problem:
            raise ValueError(f"Not starting: {problem.rstrip('.')}.")
        if not launch.calibration:               # the saved tare calibration this task needs (tare.py)
            problem = tare.start_problem(current, tare_store.load_all(ex.DATA))
            if problem:
                raise ValueError(f"Not starting {exp.label}: {problem}.")
        overrides = p.launch_overrides()          # the edited YAML, or nothing
        params_file = overrides.get("params_file")
        if self.demo:
            cmd = [sys.executable, "-u", str(HERE / "demo_launch.py"), key]
        else:
            cmd = ["ros2", "launch", "sinthlab_bringup", exp.launch_file, f"task:={exp.task}"]
            cmd += [f"{k}:={v}" for k, v in overrides.items()]   # the launch builds the CLIK posture from it
            cmd += [f"subject:={subject}"]          # recorded with every trial (TrialRecorder)
            cmd += [f"start_id:={launch.start_id}"]   # written into the run folder: how this run's folder is found
            if launch.calibration:
                cmd += ["tare_calibration_only:=true"]
        values = {k: current[k] for k in stiffness_profiles.SETTINGS}
        return {"exp": exp, "key": key, "subject": subject, "p": p, "current": current, "values": values,
                "cmd": cmd, "params_file": params_file, "overrides": overrides}

    def _launch(self, launch: RunLaunch, plan: dict) -> None:
        """Launch a Start that _prepare accepted, with its valve claim (`launch`)."""
        exp, key, subject, p = plan["exp"], plan["key"], plan["subject"], plan["p"]
        params_file = plan["params_file"]
        self.stopping = False
        self._release = None
        self._run_subject = None if launch.calibration else subject
        self.selected = key
        self._run_smartpad = (key, exp.label, plan["values"])
        self._run_token = launch.start_id
        launch.profile = dict(self.profile) if p.profile_tag() and not launch.calibration else None
        launch.started_at = time.time()
        self._run_process(launch, key, plan["cmd"], params_file)
        self._send_now()
        if launch.calibration:
            self.runner.emit(f"Calibrate: {exp.label}'s start pose, chair empty. The arm goes to the start pose, holds "
                             f"untouched, parks; the calibration is saved and the launch ends.", "gui")
        else:
            self.runner.emit(f"Subject: {subject}" + (f" (profile {p.profile_tag()})" if p.profile_tag() else ""), "gui")
        if p.edits:
            self.runner.emit(f"Per-run edits: {json.dumps(p.edits)} -> {params_file}", "gui")
        if isinstance(self.bridge, DemoBridge):
            self.bridge.launch_started(exp, plan["current"], subject, calibrate_only=launch.calibration,
                                       start_id=launch.start_id)

    def _send_now(self) -> None:
        """The new line to the app at once, not at the next second (smartpad_sender)."""
        if self.smartpad is not None:
            try:
                self.smartpad.send_once()
            except Exception:       # the sender's own thread retries every second
                pass

    def _watch_pending(self, pending: dict) -> None:
        """Launch a pending Start once the app holds its settings and waits for ROS; drop it (and its valve
        claim) if the app declines (Keep current), stops reporting, a re-check refuses, or Cancel start is
        pressed."""
        launch = pending["launch"]
        while True:
            time.sleep(PENDING_POLL_SEC)
            if self._pending is not pending:
                return                                  # cancelled (cancel_start dropped the launch)
            report, age = self.app_status.latest()
            verdict, msg = smartpad_sender.start_gate(report, age, pending["values"], launch.start_id, waiting=True)
            if verdict == "wait":
                if msg != pending["message"]:
                    pending["message"] = msg
                    self.runner.emit(f"{pending['label']}: {msg}", "gui")
                continue
            with self.settings_lock:
                with self._pending_lock:
                    if self._pending is not pending:
                        return
                    self._pending = None
                if verdict == "declined":
                    self._drop_launch(launch)
                    self.runner.emit(f"{pending['label']}: {msg}", "warn")
                    self._end_calibrate_all(launch, "its launch was not started")
                    return
                try:                                    # Start's checks again: much can change meanwhile
                    if self.runner.state != "idle" or self.runner.running():
                        raise RuntimeError(f"{self.runner.experiment} is running")
                    plan = self._prepare(launch, pending["key"], pending["subject"])
                    if plan["values"] != pending["values"]:
                        raise RuntimeError("its SmartPad settings changed while it waited; press Start again")
                    self.runner.emit(f"{pending['label']}: {msg} Starting.", "gui")
                    self._launch(launch, plan)
                except BaseException as exc:            # the thread must say why, not die silently
                    if self._drop_launch(launch):
                        self.runner.emit(f"{pending['label']} not started: {exc}", "warn")
                        self._end_calibrate_all(launch, "its launch was not started")
                    else:
                        self._after_launch_error(exc)
            if launch.proc is not None and launch.proc.poll() is not None and self.runner.state == "idle":
                self._on_runner_state()                 # it ended at once, before the launch was bound to it
            return

    def pause(self, resume: bool = False) -> dict:
        """Pause: end the trial now, park, and hold until Resume -- the launch, FRI and the SmartPad app keep
        running. Resume starts the next trial (live changes made meanwhile apply from it)."""
        exp = self.running_experiment()
        if exp is None or not self.runner.running():
            raise RuntimeError("nothing is running")
        if self.stopping:
            raise RuntimeError("the run is stopping")
        ok, msg = (self.bridge.resume if resume else self.bridge.pause)(exp)
        self.runner.emit(f"{'Resume' if resume else 'Pause'}: {msg}", "gui" if ok else "warn")
        if not ok:
            raise RuntimeError(msg)
        return {"ok": True, "message": msg}

    def park_now(self) -> dict:
        """Park now, the emergency button: the orchestrator ends the trial and parks at once, quickly, even while Stop
        waits for the arm to park (ExperimentControl, PARK NOW); the run then holds at park, paused. If the
        orchestrator does not answer, the launch is ended instead, so the SmartPad app takes the arm (Move to park on
        the SmartPad). If ROS has lost the arm, the orchestrator ends the run itself (phase arm_lost, _on_status)."""
        exp = self.running_experiment()
        if exp is None or not self.runner.running():
            raise RuntimeError("nothing is running")
        ok, msg = self.bridge.park_now(exp)
        if not ok:
            self.stopping = False
            self.runner.emit(f"Park now: the orchestrator did not answer ({msg}). Ending the launch so the SmartPad app "
                             "takes the arm: clear the space around it, then choose Move to park on the SmartPad.",
                             "error")
            self.runner.stop("Park now: the orchestrator did not answer")
            return {"ok": True, "message": "the launch is ending; Move to park on the SmartPad"}
        self.runner.emit(f"Park now: {msg}", "warn")
        return {"ok": True, "message": msg}

    def cancel_start(self) -> dict:
        """Cancel start: drop a Start waiting for the SmartPad app. Refused if none waits (it may have just
        launched: that run is stopped with Stop, with its confirmation)."""
        with self._pending_lock:
            pending, self._pending = self._pending, None
        if not pending:
            raise RuntimeError("No Start is waiting for the SmartPad app (it may have just started: use Stop).")
        self._drop_launch(pending["launch"])     # the valve back; nothing was launched
        self.runner.emit(f"Start of {pending['label']} cancelled; nothing was launched.", "gui")
        self._end_calibrate_all(pending["launch"], "its launch was cancelled")
        return {"ok": True, "message": "nothing was launched"}

    def stop(self) -> dict:
        ended_all = self.tare_all is not None
        if ended_all:                            # Stop also ends Calibrate all: the next launch never starts
            self.tare_all = None
            self.runner.emit("Calibrate all ended by Stop: the start poses not yet measured keep no calibration.",
                             "warn")
        if self._pending:           # nothing runs yet: Stop drops the waiting Start too
            return self.cancel_start()
        exp = self.running_experiment()
        if not self.runner.running():
            if ended_all:           # between two of its launches: ending the sequence was all there was to stop
                return {"ok": True, "message": "Calibrate all ended; no launch was running."}
            if exp and not self._own_heartbeat(self.status() or {}):
                raise RuntimeError("This experiment was started outside the dashboard; stop it with "
                                   "Ctrl-C in its terminal.")
            raise RuntimeError("nothing is running")
        # Park first, then end the launch -- so FRI always closes with the arm parked. A second press
        # while it parks skips the wait, as does an orchestrator that does not answer.
        if self.stopping:
            self.stopping = False
            self.runner.stop("Stop pressed again: not waiting for the arm to park")
            return {"ok": True}
        ok, msg = self.bridge.stop(exp)
        if not ok:
            self.runner.emit(f"The orchestrator did not take the stop ({msg}); stopping without parking.", "warn")
            self.runner.stop()
            return {"ok": True, "message": msg}
        self.stopping = True
        self.runner.emit("Stopping: the trial ends now, the arm parks, then the launch stops "
                         "(press Stop again to skip parking).", "gui")
        run = self.runner.proc
        def fallback():
            if self.stopping and self.runner.proc is run and self.runner.running():
                self.stopping = False
                self.runner.stop(f"the arm did not report parked within {STOP_PARK_TIMEOUT_SEC:.0f} s")
        threading.Timer(STOP_PARK_TIMEOUT_SEC, fallback).start()
        return {"ok": True, "message": msg}

    def board(self, addr: str, cmd: str, params: dict, path: str = "wifi", port: str = "") -> dict:
        """Diagnostics page: one command to the end-effector cue board (board.py), over its Wi-Fi or,
        with path "serial", over the RS-422 link. A running experiment owns the serial port and reads
        the board's replies, so nothing is sent on that path then."""
        if path == "serial":
            cue_board.serial_check(port, cmd)
            busy = self._busy()
            if busy:
                raise RuntimeError(f"{busy} is running and owns the serial port. Stop it first, or use Wi-Fi.")
            ok, text, ms = (self.fake_board.call(cmd, params) if self.demo
                            else cue_board.serial_call(port, cmd, params))
        else:
            cue_board.check(addr, cmd)
            ok, text, ms = self.fake_board.call(cmd, params) if self.demo else cue_board.call(addr, cmd, params)
        return {"ok": ok, "text": text, "ms": round(ms, 1)}

    # ------------------------------------------------------------------ the run monitor and the history
    def run_trials(self, key: str) -> dict:
        """The run monitor's data: the running run's trials.csv rows, or, between runs, the latest run of
        `key` (so the monitor still shows how the last session went)."""
        exp = self.running_experiment() or ex.BY_KEY.get(key)
        if exp is None:
            return {"experiment": key, "run": None, "rows": [], "running": False}
        running = self.runner.running() and self.runner.experiment == exp.key
        if isinstance(self.bridge, DemoBridge):
            rows = self.bridge.run_rows() if getattr(self.bridge, "_exp", None) is exp else []
            return {"experiment": exp.key, "run": getattr(self.bridge, "_run", None), "rows": rows, "running": running,
                    "live": _live_numbers(exp, rows), "summary": None if running else _run_summary(exp, rows)}
        folder = self.data_folder() if running else self._last_run(exp.key)
        rows = ex.outcome_tables.read_trials(folder) if folder else []
        return {"experiment": exp.key, "run": Path(folder).name if folder else None, "rows": rows, "running": running,
                "live": _live_numbers(exp, rows), "summary": None if running else _run_summary(exp, rows)}

    def session_rows(self) -> List[dict]:
        idle = self.runner.state == "idle" and self.running_experiment() is None
        return self.sessions.read(discover=idle)

    def history(self, key: str, subject: str) -> dict:
        """Today vs recent sessions: the last sessions of `key` for `subject`, and today's value of every
        setting sessions.csv keeps for it (dashboard edits included)."""
        exp = ex.BY_KEY.get(key)
        if exp is None:
            raise KeyError(f"unknown experiment {key}")
        p = self.params[key]
        current = p.current()
        described = {d["name"]: d for d in p.describe()}
        rows = self.session_rows()
        sessions = ex.outcome_tables.history(key, subject, rows=rows)
        for sess in sessions:                       # an older session's value of a renamed setting, under its new name
            sess["settings_dict"] = renamed(sess["settings_dict"])
        settings = []
        for name in ex.outcome_tables.settings_for(key):
            if name not in current:
                continue
            d = described.get(name, {})
            settings.append({"name": name, "today": current[name], "help": d.get("help", ""),
                             "tier": d.get("tier", ""), "edited": bool(d.get("edited")),
                             "history": [sess["settings_dict"].get(name, "") for sess in sessions]})
        for sess in sessions:
            sess.pop("settings_dict", None)
        return {"experiment": key, "subject": subject, "sessions": sessions, "settings": settings,
                "subjects": recent_subjects(rows), "common_columns": list(ex.outcome_tables.SESSION_COMMON)}

    def reach_map(self, key: str = "reach_map", run: str = "") -> dict:
        """The Reach Map view: this run's map (or the given run's, or the latest one's)."""
        exp = ex.BY_KEY["reach_map"]
        running = self.runner.running() and self.runner.experiment == exp.key
        folder = None
        if run:
            cand = ex.DATA / run
            if cand.name != run or not ex.outcome_tables.is_run_folder(cand, exp.key):
                raise ValueError(f"no Reach Map run {run!r}")
            folder = str(cand)
        elif running:
            folder = self.data_folder()      # None until the run's first file: then it waits, not the last run's map
        if folder is None and not running:
            folder = self._last_run(exp.key)
        params = dict(self.params[exp.key].current())
        metas = ex.outcome_tables.sidecars(folder) if folder else []
        if metas and metas[-1].get("params"):      # the run's own settings (box, sectors), where recorded
            params.update(metas[-1]["params"])
        data = reach_view.compute(folder, params, self.profile)
        data["running"] = running
        data["subject"] = self.subject
        # Whose recording this is (the subject recorded with its trials): the map can only be saved to them.
        data["run_subject"] = next((m.get("subject") for m in metas if m.get("subject")), None)
        if running and not data["run_subject"] and self.runner.experiment == exp.key:
            data["run_subject"] = self.subject or None          # the run going now, before its first trial is saved
        return data

    def ttl(self, addr: str, cmd: str) -> dict:
        """Diagnostics page: one command to the cabinet's TTL sync outputs (ttl.py). A test pulse
        during an experiment would land in its NSP recording as a trial edge, so only STATUS then."""
        cmd = " ".join(cmd.upper().split())
        ttl.check(addr, cmd)
        busy = self._busy()
        if busy and cmd != "STATUS":
            raise RuntimeError(f"{busy} is running: a test pulse would be recorded by the NSP as a trial "
                               f"edge. Stop it first.")
        if not cmd.startswith("PULSE"):
            ok, text, ms = self.fake_cabinet.call(cmd) if self.demo else ttl.call(addr, cmd)
            return {"ok": ok, "text": text, "ms": round(ms, 1)}
        # A pulse can open the juice valve (its output): not while a Start is checked or a calibration dispenses.
        try:
            claim = self.valve.claim("diagnostics", f"A Diagnostics pulse ({cmd})")
        except valve.ValveBusy as exc:
            raise RuntimeError(f"{exc.holder.label} is using the valve: no test pulse now.") from None
        with claim:
            ok, text, ms = self.fake_cabinet.call(cmd) if self.demo else ttl.call(addr, cmd)
        return {"ok": ok, "text": text, "ms": round(ms, 1)}


# ---------------------------------------------------------------------- HTTP


def make_handler(app: App):
    class Handler(BaseHTTPRequestHandler):
        server_version = "ExperimentCtrl/1"

        def log_message(self, fmt, *args):   # keep the terminal for the launch, not access logs
            pass

        def _json(self, obj, code=HTTPStatus.OK):
            body = json.dumps(obj, default=str).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _body(self) -> dict:
            n = int(self.headers.get("Content-Length") or 0)
            return json.loads(self.rfile.read(n) or b"{}") if n else {}

        # ---------------- GET
        def do_GET(self):
            path = self.path.split("?")[0]
            if path == "/api/events":
                return self._events()
            if path == "/api/state":
                return self._json(app.state())
            if path == "/api/experiments":
                return self._json([{
                    "key": e.key, "label": e.label, "summary": e.summary,
                    "launch_file": e.launch_file, "params_yaml": e.params_yaml, "node": e.node,
                    "task_slug": ex.outcome_tables.task_slug(e.key), "group": e.group, "unit": e.unit,
                    "smartpad": e.smartpad(app.params[e.key].current()),
                    "paradigms": [{"key": k, "label": lab} for k, lab in e.paradigms],
                    "paradigm_param": e.paradigm_param, "paradigm_tabs": e.paradigm_tabs, "steps": list(e.steps),
                    # Cards holding several experiments (experiments.CARDS): the card and this one's variant.
                    "card": e.card, "card_label": ex.CARDS.get(e.card, ("", ""))[0] if e.card else "",
                    "card_summary": ex.CARDS.get(e.card, ("", ""))[1] if e.card else "", "variant": e.variant,
                } for e in ex.EXPERIMENTS])
            if path == "/api/trial_text":        # the words for a trial's steps, phases and outcomes
                return self._json(trial_text.served())
            if path == "/api/groups":
                return self._json([{"key": k, "label": v, "menu": k != ex.PROFILE} for k, v in ex.GROUPS])
            if path == "/api/live_view":
                app.live_update()
                s = app.status()
                return self._json({"geometry": app.live_view.geometry(),
                                   "live": app.live_view.live(s if s and not s["stale"] else None)})
            if path.startswith("/api/maze/"):     # the generated maze, drawn on its card
                key = path.rsplit("/", 1)[1]
                if key not in app.params:
                    return self._json({"error": "unknown experiment"}, HTTPStatus.NOT_FOUND)
                return self._json(app.maze_drawing(key))
            if path.startswith("/api/params/"):
                key = path.rsplit("/", 1)[1]
                if key not in app.params:
                    return self._json({"error": "unknown experiment"}, HTTPStatus.NOT_FOUND)
                p = app.params[key]
                p.reload()
                return self._json({"params": p.describe(), "groups": p.groups(),
                                   "fixed": read_fixed_config(ex.BY_KEY[key], p),
                                   "smartpad": ex.BY_KEY[key].smartpad(p.current()),
                                   "start_height": _start_height(p),
                                   "reward_warning": reward_timing.warning(key, p.current())})
            if path == "/api/logs":
                return self._json(list(app.runner.lines))
            if path == "/api/subjects":           # for the Start dialog: most recent first
                return self._json(recent_subjects(app.session_rows()))
            if path == "/api/profile":            # the monkey, its profile, the layout, the change log
                return self._json(app.profile_info())
            if path == "/api/profile/diff":       # Save to profile: where this task differs from it
                q = parse_qs(urlparse(self.path).query)
                key = (q.get("exp") or [""])[0]
                if key not in ex.BY_KEY:
                    return self._json({"error": "unknown experiment"}, HTTPStatus.NOT_FOUND)
                return self._json({"subject": app.subject, "rows": app.profile_diff(key)})
            if path == "/api/run/trials":         # the run monitor: this (or the last) run's trials.csv
                q = parse_qs(urlparse(self.path).query)
                return self._json(app.run_trials((q.get("exp") or [""])[0]))
            if path == "/api/reward/calibration":   # the valve calibration: mL per reward (reward_volume.py)
                return self._json(reward_volume.calibration() or {"set": None, "profiles": []})
            if path == "/api/reward/width":       # the valve time for a volume per reward
                q = parse_qs(urlparse(self.path).query)
                try:
                    return self._json(reward_volume.width_for_ml(reward_volume.calibration(), float((q.get("ml") or ["0"])[0]),
                                                                 int((q.get("count") or ["1"])[0])))
                except ValueError as exc:
                    return self._json({"ok": False, "error": str(exc)}, HTTPStatus.CONFLICT)
            if path == "/api/calib/state":        # the Reward calibration page (calibration.py)
                return self._json(app.calib.state())
            if path == "/api/reach_map":          # the Reach Map view
                q = parse_qs(urlparse(self.path).query)
                try:
                    return self._json(app.reach_map("reach_map", (q.get("run") or [""])[0]))
                except ValueError as exc:
                    return self._json({"error": str(exc)}, HTTPStatus.NOT_FOUND)
            if path == "/api/history":            # today vs recent sessions
                q = parse_qs(urlparse(self.path).query)
                return self._json(app.history((q.get("exp") or [""])[0], (q.get("subject") or [""])[0]))
            if path == "/api/post/state":
                return self._json(app.post.state())
            if path == "/api/tare":               # the top bar: the selected task's saved tare calibration
                q = parse_qs(urlparse(self.path).query)
                key = (q.get("exp") or [""])[0]
                if key not in app.params:
                    return self._json({"error": "unknown experiment"}, HTTPStatus.NOT_FOUND)
                return self._json(app.tare_status(key))
            return self._static(path)

        def _static(self, path: str):
            rel = "index.html" if path in ("/", "") else path.lstrip("/")
            target = (STATIC / rel).resolve()
            if STATIC not in target.parents or not target.is_file():
                self.send_error(HTTPStatus.NOT_FOUND)
                return
            body = target.read_bytes()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", mimetypes.guess_type(target.name)[0] or "text/plain")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _events(self):
            q = app.subscribe()
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            try:
                self.wfile.write(f"data: {json.dumps({'type': 'state', 'data': app.state()}, default=str)}\n\n".encode())
                self.wfile.flush()
                while True:
                    try:
                        msg = q.get(timeout=15)
                        self.wfile.write(f"data: {msg}\n\n".encode())
                    except queue.Empty:
                        self.wfile.write(b": keep-alive\n\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, OSError):
                pass
            finally:
                app.unsubscribe(q)

        # ---------------- POST
        def do_POST(self):
            if self.headers.get(CSRF_HEADER) != "1":
                return self._json({"error": "missing request header"}, HTTPStatus.FORBIDDEN)
            path = self.path.split("?")[0]
            try:
                body = self._body()
                # A live response must be saved before another request can switch monkey or launch.
                if path in ("/api/start", "/api/tare/calibrate", "/api/tare/calibrate_all", "/api/subject", "/api/profile/save", "/api/live") or path.startswith(
                        ("/api/params/", "/api/start_height/")):
                    with app.settings_lock:
                        result = self._post(path, body)
                    return self._json(result)
                return self._json(self._post(path, body))
            except (RuntimeError, ValueError, KeyError) as exc:
                # KeyError's str() wraps the message in quotes; the others do not.
                msg = exc.args[0] if isinstance(exc, KeyError) and exc.args else str(exc)
                return self._json({"ok": False, "error": str(msg)}, HTTPStatus.CONFLICT)

        def _post(self, path: str, body: dict) -> dict:
            if path == "/api/start":
                return app.start(body["experiment"], str(body.get("subject", "")))
            if path == "/api/tare/calibrate":   # the standalone tare calibration, chair empty (tare.py)
                return app.calibrate(str(body.get("experiment", "")))
            if path == "/api/tare/calibrate_all":   # one Calibrate per start pose and profile, in turn (tare.plan)
                return app.calibrate_all()
            if path == "/api/diag/board":
                return app.board(str(body.get("addr", "")), str(body.get("cmd", "")), dict(body.get("params") or {}),
                                 str(body.get("path", "wifi")), str(body.get("port", "")))
            if path == "/api/diag/ttl":
                return app.ttl(str(body.get("addr", "")), str(body.get("cmd", "")))
            if path.startswith("/api/calib/"):
                return _calib(app.calib, path[len("/api/calib/"):], body)
            if path == "/api/stop":
                return app.stop()
            if path == "/api/cancel_start":
                return app.cancel_start()
            if path in ("/api/pause", "/api/resume"):
                return app.pause(resume=path == "/api/resume")
            if path == "/api/park_now":
                return app.park_now()
            if path == "/api/select":           # the task selected on the page (the SmartPad settings sent)
                return app.select(str(body.get("experiment", "")))
            if path == "/api/subject":
                return app.select_subject(str(body.get("subject", "")), bool(body.get("clear_edits")))
            if path == "/api/profile/save":
                return app.save_profile(body)
            if path == "/api/live":
                exp = app.running_experiment()
                if exp is None:
                    raise RuntimeError("No experiment is running. Set values for the next run under All settings.")
                managed_run = app.runner.running() and app._run_subject == app.subject
                p = app.params[exp.key]
                name = body["name"]
                if name not in p.defaults:
                    raise KeyError(f"unknown parameter {name}")
                from params import coerce
                value = coerce(body["value"], p.defaults[name])
                values = {name: value}
                st = app.status() or {}
                # The values in force with this change: the node's live ones and those accepted for the next
                # trial (pairs such as N-Choice's p_min and p_max are checked against the other's pending
                # value). Under them, the dashboard's own LIVE values, for a node not yet reporting; never its
                # per-run ones, which may differ from what the node was launched with (a terminal launch, a
                # YAML edited since): the node's gate checks those pairs.
                context = {k: v for k, v in p.current().items() if ex.live_params.is_live(exp.key, k)}
                context.update({**(st.get("live") or {}), **(st.get("pending") or {}), **values})
                for n, v in values.items():
                    problem = ex.live_params.check_value(n, v, context)
                    if problem:
                        raise ValueError(problem)
                # The settings that go together (settings_check.py: the floor, a task's own checks), with this
                # change applied to the values in force. A reach's end tolerance is left to the node's gate: it
                # needs the running rail's ends, not the next run's in p.current().
                in_force = {**p.current(), **(st.get("live") or {}), **(st.get("pending") or {})}
                problem = settings_check.problem(exp.key, {**in_force, **values}, settings_check.LIVE,
                                                 app.maze_subject(), before=in_force)
                if problem:
                    raise ValueError(problem)
                ok, msg = app.bridge.set_params(exp, values)
                app.runner.emit(f"Live {', '.join(values)} = {value}: {msg}", "gui" if ok else "warn")
                if not ok:
                    raise RuntimeError(msg)
                result = {"ok": True, "message": msg, "value": value}
                if managed_run:
                    for name, val in values.items():
                        p.record_edit(name, val, save=True)
                    warning = app._save_live_edits(p)
                    if warning:
                        result["warning"] = warning
                    app.broadcast("state", app.state())
                return result
            if path.startswith("/api/start_height/"):
                key = path.rsplit("/", 1)[1]     # solve the start pose for a height, as a per-run edit
                p = app.params[key]
                if app.runner.running() and app.runner.experiment == key:
                    raise RuntimeError("Stop the experiment before editing the start pose.")
                app.check_not_waiting(key)
                q, report = kinematics.start_for_height(float(body["height_m"]), p.current())
                value = app.edit_params(p, ex.START_POSE, q)
                app.runner.emit(f"Start height {float(body['height_m']):.3f} m -> {ex.START_POSE} = {value}: "
                                f"{report}", "gui")
                app.broadcast("state", app.state())
                return {"ok": True, "value": value, "message": report}
            if path.startswith("/api/params/"):
                parts = path.split("/")          # /api/params/<key>[/reset]
                key = parts[3]
                p = app.params[key]
                if app.runner.running() and app.runner.experiment == key:
                    raise RuntimeError("per-run parameters are locked while this experiment runs")
                app.check_not_waiting(key)
                if len(parts) > 4 and parts[4] == "reset":
                    if p.live_edits:
                        old_live = dict(p.live_edits)
                        p.live_edits.clear()
                        warning = app._save_live_edits(p)
                        if warning:
                            p.live_edits = old_live
                            raise RuntimeError(warning)
                    p.reset()
                    app.broadcast("state", app.state())
                    return {"ok": True}
                value = app.edit_params(p, body["name"], body["value"])
                app.broadcast("state", app.state())
                return {"ok": True, "value": value}
            if path == "/api/post/scan":
                return {"ok": True, **app.post.scan(str(body.get("robot") or "").strip(), str(body.get("nsp") or "").strip())}
            if path == "/api/post/convert":
                return app.post.convert(body)
            if path == "/api/post/upload":
                return app.post.upload(body)
            if path == "/api/post/cancel":
                return app.post.cancel()
            if path == "/api/validate":
                folder = app.data_folder()
                if not folder:
                    raise RuntimeError("This run has no recording folder yet.")
                threading.Thread(target=_validate, args=(app, folder), daemon=True).start()
                return {"ok": True}
            raise KeyError(f"unknown endpoint {path}")

    return Handler


def _calib(c: "calibration.Calibrator", what: str, b: dict) -> dict:
    """POST /api/calib/<what>: the Reward calibration page's actions."""
    addr, out = str(b.get("addr", "")).strip(), b.get("output", calibration.rc.DEFAULT_OUTPUT)
    if what == "cabinet":
        return c.cabinet(addr)
    if what == "prime":
        return c.prime(addr, out, b.get("width_ms"), b.get("count"))
    if what == "check":
        return c.check(addr, out, b.get("burst"), b.get("width_ms"), b.get("rewards"))
    if what == "sweep":
        return c.new_sweep(str(b.get("set") or ""), str(b.get("setup") or ""), b.get("burst"), b.get("gap_ms"),
                           b.get("widths"), b.get("reps"), b.get("blanks"), b.get("rewards"), b.get("spacing"))
    if what == "batch":
        return c.batch(addr, out, str(b.get("set", "")), str(b.get("name", "")))
    if what == "weigh":
        return c.weigh(b.get("mass_g"), bool(b.get("discard")))
    if what == "stop":
        return c.stop()
    if what == "fit":
        return c.fit(str(b.get("set", "")), str(b.get("name", "")), str(b.get("model") or "interp"),
                     b.get("density", 1.0), b.get("max_cv", 10.0))
    raise KeyError(f"unknown endpoint /api/calib/{what}")


def _start_height(p) -> dict:
    """What the dashboard's start-height field shows: the floor's reference point's height at the
    start pose in effect, or why the field is unavailable."""
    ok, why = kinematics.available()
    cur = p.current()
    if not ok or ex.START_POSE not in cur or "floor.reference" not in cur:
        return {"available": False, "reason": why or "this experiment has no start pose / floor"}
    return {"available": True, "reference": cur["floor.reference"], "floor_m": cur["floor.height_m"],
            "height_m": round(kinematics.height_of(cur[ex.START_POSE], cur["floor.reference"]), 4)}


SUBJECT = re.compile(r"^[A-Za-z0-9][A-Za-z0-9_-]{0,31}$")


def _group_text(g: dict) -> str:
    """One Calibrate all launch: the task that measures it, and the others it serves."""
    others = [l for l in g["labels"] if l != g["label"]]
    return g["label"] + (f" (also {', '.join(others)})" if others else "")


def check_subject(subject: str) -> str:
    """The subject ID for a Start: required; a letter or digit, then letters, digits, _ and -, up to 32
    characters (it becomes a launch argument and a file-name part)."""
    subject = (subject or "").strip()
    if not subject:
        raise ValueError("Enter a subject ID to start (use 'test' for a run without an animal)")
    if not SUBJECT.match(subject):
        raise ValueError(f"Subject ID {subject!r}: start with a letter or digit, then letters, digits, _ and - only (up to 32)")
    return subject


def recent_subjects(rows: List[dict]) -> List[str]:
    """Recorded subject IDs, most recent first."""
    return list(dict.fromkeys(r["subject"] for r in reversed(rows) if r.get("subject")))


def _run_summary(exp, rows: List[dict]) -> Optional[dict]:
    """The Run view's end-of-run summary (run_summary.py); never let it break the run monitor."""
    try:
        return run_summary.summarize(rows, exp.key, exp.label, dict(exp.paradigms))
    except Exception:
        return None


def _live_numbers(exp, rows: List[dict]) -> Optional[dict]:
    """The Run view's numbers during a run (run_stats.py, each over its window); never let them break the monitor."""
    try:
        return ex.run_stats.numbers(rows, exp.key, live=True)
    except Exception:
        return None


def _session_row(app: App, folder: str) -> None:
    try:
        row = ex.outcome_tables.update_sessions(folder, ex.DATA / ex.outcome_tables.SESSIONS_CSV)
    except Exception as exc:                       # never let the summary break the dashboard
        app.runner.emit(f"sessions.csv not updated ({exc}); rebuild with analysis/outcome_tables.py", "warn")
        return
    if row:
        app.runner.emit(f"sessions.csv: {row['run']}: {row['n_monkey_trials']} trials, {row['n_completed']} completed, "
                        f"{row['n_rewards']} rewards ({row['reward_ms']} ms valve time)", "gui")


def _plain_name(name: str) -> str:
    """A setting's name as the Task and Monkey views show it (experiments.LABELS, the profile's), else its YAML name."""
    if name in ex.LABELS:
        return ex.LABELS[name]
    f = profiles.BY_PARAM.get(name)
    return f"{profiles.SECTION_LABEL[f.name.split('.')[0]]}: {f.label}" if f else name


def _profile_copy(app: App, folder: str, prof: dict) -> None:
    """The profile the run started with, beside its recording (the run's parameters are in the sidecar)."""
    try:
        import yaml
        (Path(folder) / "subject_profile.yaml").write_text(
            f"# {prof['subject']}'s profile v{prof['version']} ({prof['updated']}), as this run started with it\n"
            + yaml.safe_dump({k: prof[k] for k in ("subject", "version", "updated", "values", "reward_by_task")},
                             sort_keys=False))
    except Exception as exc:
        app.runner.emit(f"profile copy not written to {folder}: {exc}", "warn")


def _validate(app: App, folder: str) -> None:
    app.runner.emit(f"Validating {folder} ...", "gui")
    proc = subprocess.run([sys.executable, str(ex.ANALYSIS / "validate_recording.py"), "--folder", folder],
                          capture_output=True, text=True)
    for line in (proc.stdout + proc.stderr).splitlines():
        app.runner.emit(f"[validate] {line}", "gui" if proc.returncode == 0 else "warn")


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    """The command line. kuka.sh passes its target's --port first; a later --port wins."""
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1",
                    help="address to serve on (default 127.0.0.1: this computer only)")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--robot-name", default="lbr", help="ROS namespace of the arm (default lbr)")
    ap.add_argument("--demo", action="store_true", help="simulate the robot; nothing is launched")
    return ap.parse_args(argv)


def main() -> int:
    a = parse_args()

    app = App(demo=a.demo, robot_name=a.robot_name)
    httpd = ThreadingHTTPServer((a.host, a.port), make_handler(app))
    httpd.daemon_threads = True
    shown = "localhost" if a.host in ("127.0.0.1", "0.0.0.0") else a.host
    print(f"Experiment dashboard: http://{shown}:{a.port}   ({'DEMO -- simulated robot' if a.demo else 'live'})")
    if a.host not in ("127.0.0.1", "localhost"):
        print("WARNING: serving beyond this computer. Anyone who can reach this port can start the robot.")
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        if app.runner.running():
            print("Stopping the running experiment (Ctrl-C to the launch)...")
            app.runner.stop("dashboard shutting down")
            try:
                app.runner.proc.wait(timeout=30)
            except Exception:
                pass
        app.bridge.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())

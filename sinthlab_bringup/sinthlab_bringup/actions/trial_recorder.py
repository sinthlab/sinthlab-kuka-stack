"""Per-trial data recorder -- one CSV + one JSON sidecar per trial, for every experiment.

Design and the full data dictionary: README.md section 7, Data Collected.

Used by the free-move orchestrator (every task). What it guarantees:

  * THE CABINET CLOCK IS RECORDED. LBRState carries the cabinet's own timestamp (fri_s / fri_ns), not
    just time.time() sampled inside a Python callback. The cabinet stamp is an exact, jitter-free
    10 ms grid (measured 2026-09-22: <0.1 ppm drift, no discontinuities) and is what trial data is
    aligned to the Blackrock NSP with.
  * FK IS DONE HERE, not read from TF, so the EE pose and the joint values in a row come from the
    SAME sample on the SAME clock rather than two differently-stamped pipelines.
  * EVENTS LIVE IN THE FILE. The go, the reach, the cues -- in the CSV and, precisely
    timed, in the sidecar.
  * WRITES INCREMENTALLY, so a crash or Ctrl-C loses at most the last fraction of a second.
  * NEVER OVERWRITES. Each trial's files are named by the time and the trial number,
    robot_trajectory_<YYYYMMDD_HHMMSS>_<trial>.csv (+ .meta.json), and created exclusively: a name already
    taken gets _2, _3, ... rather than replacing an earlier trial. The sidecar is written to a temporary file
    and swapped in, so a kill mid-write leaves the previous version, never half a JSON file.

It is a class the orchestrator owns, not a separate node: events are direct calls with no topic hop or
serialisation to mis-time, and `robot_description` does not have to be plumbed to a second process.
Recording shares the orchestrator's executor, which is fine -- appending ~46 floats to a list is
nothing against a 10 ms budget.

Usage from an orchestrator:

    self.recorder = TrialRecorder(self, experiment="free_move",
                                  extra_header=["disp_m"],
                                  extra_fn=lambda T: [self.monitor.current_disp()])
    ...
    self.recorder.start(trial_index=self.trial_count, baseline=None)
    self.recorder.mark("armed")
    self.recorder.mark("reach", "left")
    self.recorder.stop_and_save()
"""
from __future__ import annotations

import csv
import datetime as dt
import json
import os
import subprocess
import time
from collections import deque
from pathlib import Path
from typing import Callable, Optional, Sequence

import numpy as np
from rclpy.node import Node as rclpyNode

from lbr_fri_idl.msg import LBRState
from sinthlab_bringup.helpers import outcome_tables, run_identity
from sinthlab_bringup.helpers.node_utils import get_launch_param
from sinthlab_bringup.helpers.smartpad_link import SmartPadLink

# Core schema, in file order. Experiment columns are appended after these -- never substituted, so
# one loader reads every experiment. See README.md section 7, Data Collected §4 and §11.
CORE_HEADER = (
    ["t", "t_wall", "t_ros", "fri_s", "fri_ns"]
    + ["x", "y", "z", "qx", "qy", "qz", "qw"]
    + [f"meas_A{i}" for i in range(1, 8)]
    + [f"cmd_A{i}" for i in range(1, 8)]
    + [f"ext_A{i}" for i in range(1, 8)]
    + ["tracking", "session", "quality", "safety", "drive", "control"]
    + ["event", "event_arg"]
)
SCHEMA_VERSION = 1


def _git_describe(start: str) -> dict:
    """Commit SHA + dirty flag of the tree that produced the file. Never raises."""
    try:
        run = lambda *a: subprocess.run(a, cwd=start, capture_output=True, text=True, timeout=5)
        sha = run("git", "rev-parse", "--short", "HEAD").stdout.strip()
        dirty = bool(run("git", "status", "--porcelain").stdout.strip())
        return {"sha": sha or None, "dirty": dirty}
    except Exception:
        return {"sha": None, "dirty": None}


def write_json(path: str, obj) -> None:
    """Write a JSON file whole or not at all: to a hidden temporary file beside it, then swapped in (an atomic
    rename), so a kill mid-write leaves the previous version instead of a truncated file that no loader reads."""
    folder, name = os.path.split(path)
    tmp = os.path.join(folder, f".{name}.{os.getpid()}.tmp")
    try:
        with open(tmp, "w") as f:
            json.dump(obj, f, indent=2, default=str)
        os.replace(tmp, path)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)


def _create_trial_file(folder: str, stamp: str, trial_index: int):
    """(path, open file) for a new trial's CSV: robot_trajectory_<stamp>_<trial>.csv, created exclusively ("x"),
    so no earlier trial is ever replaced. Two starts in one second for the same trial number (a restart) get
    _2, _3, ...; the sidecar takes the same stem. "_" sorts after "." so the restart lists after the original."""
    base = f"robot_trajectory_{stamp}_{int(trial_index):03d}"
    for n in range(1, 1000):
        path = os.path.join(folder, f"{base}{'' if n == 1 else f'_{n}'}.csv")
        try:
            return path, open(path, "x", newline="")
        except FileExistsError:
            continue
    raise FileExistsError(f"{base}.csv and 998 alternatives already exist in {folder}")


def _quat_from_matrix(m: np.ndarray) -> tuple:
    """Rotation matrix -> (x, y, z, w). Local so the recorder does not depend on scipy."""
    r = m[0:3, 0:3]
    tr = r[0, 0] + r[1, 1] + r[2, 2]
    if tr > 0.0:
        s = 0.5 / np.sqrt(tr + 1.0)
        return ((r[2, 1] - r[1, 2]) * s, (r[0, 2] - r[2, 0]) * s,
                (r[1, 0] - r[0, 1]) * s, 0.25 / s)
    i = int(np.argmax([r[0, 0], r[1, 1], r[2, 2]]))
    j, k = (i + 1) % 3, (i + 2) % 3
    s = 2.0 * np.sqrt(max(1e-12, 1.0 + r[i, i] - r[j, j] - r[k, k]))
    q = [0.0, 0.0, 0.0]
    q[i] = 0.25 * s
    q[j] = (r[j, i] + r[i, j]) / s
    q[k] = (r[k, i] + r[i, k]) / s
    return (q[0], q[1], q[2], (r[k, j] - r[j, k]) / s)


class TrialRecorder:
    def __init__(self, node: rclpyNode, *, experiment: str,
                 save_dir: Optional[str] = None,
                 extra_header: Optional[Sequence[str]] = None,
                 extra_fn: Optional[Callable[[np.ndarray], list]] = None,
                 session_id: Optional[str] = None,
                 on_event: Optional[Callable[[str, object], None]] = None) -> None:
        self._node = node
        self._experiment = experiment
        # Set at launch (the dashboard asks for a subject ID under Start).
        # Exactly as typed: the launch passes it as a string, so 001 stays 001 (helpers/run_identity.py).
        self._subject = run_identity.launch_text(get_launch_param(node, "subject", ""))
        # The dashboard's Start id (start_id:=), written into the run folder so the dashboard finds THIS
        # run's folder; None for a launch from a terminal.
        self._start_id = run_identity.check_start_id(get_launch_param(node, "start_id", ""))
        started = dt.datetime.now()
        parent = Path(save_dir).expanduser() if save_dir else outcome_tables.data_dir()
        self._extra_header = list(extra_header) if extra_header else []
        self._extra_fn = extra_fn
        # The end effector's force sensor and haptic strength, in every experiment that streams it
        # (end_effector.fsr_rate_hz > 0): four more columns after the experiment's own (helpers/end_effector.py).
        from sinthlab_bringup.helpers import end_effector
        ee = end_effector.record_columns(node)
        self._ee_header, self._ee_fn = ee if ee is not None else ([], None)
        self._session_id = session_id or started.strftime("%Y%m%d_%H%M%S")
        # Called synchronously inside mark(), BEFORE anything else, so a hardware sync pulse leaves
        # at the same instant the event is logged. The orchestrators pass ExperimentControl.on_event,
        # which sends the NSP sync pulses (helpers/experiment_control.py).
        # Emitting from here rather than from the orchestrator beside the mark() call is deliberate:
        # the pulse and the record cannot drift apart in a later edit if there is only one call site.
        self._on_event = on_event

        # FK, same construction the move actions use, so the pose is defined identically.
        import optas
        desc = str(get_launch_param(node, "robot_description", ""))
        self._fk = optas.RobotModel(urdf_string=desc).get_link_transform_function(
            link="lbr_link_ee", base_link="lbr_link_0", numpy_output=True)

        self._active = False
        self._fh = None
        self._writer = None
        self._path: Optional[str] = None
        self._t0: Optional[float] = None
        self._rows = 0
        # A LIST, not one slot. Several marks routinely land between two 10 ms samples -- an
        # outcome, its cue and the reward all fire in the same callback -- and a single slot silently kept only
        # the last of them. They are joined with "|" into the one CSV cell they share.
        self._pending: list = []
        self._events: list = []
        self._last_msg: Optional[LBRState] = None
        self._sidecar: dict = {}
        self._docs_written = False
        # What the SmartPad app runs with: one file per run, beside the trials (helpers/smartpad_link.py).
        self._save_dir = str(outcome_tables.create_run_folder(parent, self._subject, experiment, started))
        run_identity.write(Path(self._save_dir), self._start_id, self._subject, experiment, self._session_id, started)
        SmartPadLink.get(node.get_logger()).write_to(self._save_dir)
        self._experiment_start = self._send_experiment_start()

        node.create_subscription(LBRState, "lbr_state", self._on_state, 1)

    # ------------------------------------------------------------------ control

    def start(self, trial_index: int = 0, **sidecar) -> None:
        """Open a new file. `sidecar` holds anything constant for the trial (baseline,
        perturbation, maze_geometry) -- it is merged into the JSON verbatim."""
        if self._active:
            # Do NOT silently ignore this: that would leave the previous trial's file open and the new
            # trial appending to it -- two trials in one CSV, and no sidecar for either.
            self._node.get_logger().warn("TrialRecorder: start() while still recording; "
                                         "closing the previous trial first")
            self.stop_and_save()
        os.makedirs(self._save_dir, exist_ok=True)
        self._path, self._fh = _create_trial_file(self._save_dir, time.strftime("%Y%m%d_%H%M%S"), trial_index)
        self._writer = csv.writer(self._fh)
        self._writer.writerow(CORE_HEADER + self._extra_header + self._ee_header)
        self._t0 = None
        self._rows = 0
        self._pending = []
        self._events = []
        self._sidecar = {
            "schema_version": SCHEMA_VERSION,
            "experiment": self._experiment,
            "trial_index": trial_index,
            "session_id": self._session_id,
            "subject": self._subject,
            "clock_sync": {"start": self._clock_triple(), "end": None},
            "fri": self._fri_snapshot(),
            "git": _git_describe(os.path.dirname(os.path.abspath(__file__))),
            "params": self._param_dump(),
            "experiment_start": self._experiment_start,
        }
        self._sidecar.update(sidecar)
        self._active = True
        # Write the sidecar NOW, not only at stop. A trial that is interrupted -- Ctrl-C, a crash,
        # an abort -- still leaves a CSV, and without this it is an orphan with no metadata and no
        # matching filename. `partial` stays true until the trial completes, so an interrupted run
        # identifies itself instead of looking like a finished one with events missing.
        self._sidecar["partial"] = True
        self._write_sidecar()
        self._node.get_logger().info(
            f"TrialRecorder: recording {self._experiment} trial {trial_index} -> "
            f"{os.path.basename(self._path)}")

    def annotate(self, **fields) -> None:
        """Add sidecar fields known only once the trial is under way (e.g. the baseline at `armed`)."""
        self._sidecar.update(fields)

    def note_change(self, name: str, value) -> None:
        """A live parameter applied mid-trial (live_params.IMMEDIATE, e.g. a move's speed_scale): kept
        in the sidecar's `live_changes` with when, and on which CSV row, it took effect."""
        if not self._active:
            return
        self._sidecar.setdefault("live_changes", []).append({
            "name": name, "value": value, "row": self._rows,
            "t": (time.time() - self._t0) if self._t0 is not None else 0.0, "t_wall": time.time()})
        self._write_sidecar()

    def note_move(self, move: dict) -> None:
        """A joint-space move as planned (MoveActionBase.report_moves_to): its speed scale, the limits
        it actually ran with, its duration and endpoints -- kept in the sidecar's `moves` with when, and
        on which CSV row, it started."""
        if not self._active:
            return
        self._sidecar.setdefault("moves", []).append({
            **move, "row": self._rows,
            "t": (time.time() - self._t0) if self._t0 is not None else 0.0, "t_wall": time.time()})
        self._write_sidecar()

    def mark(self, event: str, arg: Optional[float] = None) -> Optional[dict]:
        """Log an event: fire the sync pulse, record the exact moment, tag the next CSV sample.

        The CSV column is quantised to the sample grid -- the token lands on the next row, so its
        cabinet timestamp is 0-10 ms late. That is fine for reading the file but not for lining up
        against a TTL, so the PRECISE moment goes into the sidecar's event log as well. Use the CSV
        column to find the event, the sidecar to time it.

        Returns the reward the event scheduled (its `rewards` entry), else None, so feedback that means
        "reward" (the reward cue, the reward tone) can follow the reward itself."""
        if not self._active:
            return None
        reward = None
        entry = None
        now = time.time()        # read once, before on_event: it sends the sync pulse and schedules the reward
        if self._on_event is not None:
            try:
                reward = self._on_event(event, arg)   # sync pulse first: nothing above should delay it
            except Exception as exc:
                self._node.get_logger().warn(f"TrialRecorder sync hook failed on '{event}': {exc}")
        if isinstance(reward, dict):            # the event sent the reward pulse: keep what was scheduled
            entry = {**reward, "event": event, "row": self._rows, "t_wall": now}
            self._sidecar.setdefault("rewards", []).append(entry)
        m = self._last_msg
        self._events.append({
            "event": event, "arg": arg, "row": self._rows,
            "t": (now - self._t0) if self._t0 is not None else 0.0,
            "t_wall": now,
            "t_ros": self._node.get_clock().now().nanoseconds * 1e-9,
            "fri_s": int(m.time_stamp_sec) if m else None,
            "fri_ns": int(m.time_stamp_nano_sec) if m else None,
        })
        self._pending.append((event, arg))
        self._write_sidecar()   # ~10 small writes a trial; keeps the sidecar current if we are killed
        return entry

    def note_rewards_cancelled(self, cut: list) -> None:
        """Stop cancelled pulses of these bursts before they were commanded (ExperimentControl.on_rewards_cancelled):
        mark each burst's `rewards` entry with `issued` and `cancelled` in the trial that EARNED it -- the one
        recording now, or, for a burst that ran past its trial's end, the saved sidecar and its trials.csv row.
        Each burst is attributed once, to its own trial."""
        todo = {c["burst"]: c for c in cut}

        def apply(meta: dict) -> bool:
            hit = False
            for r in meta.get("rewards") or []:
                c = todo.pop(r.get("burst"), None)
                if c is not None:
                    r["issued"], r["cancelled"] = int(c["issued"]), int(c["cancelled"])
                    hit = True
            return hit

        if self._active and apply(self._sidecar):
            self._write_sidecar()
        for path, meta in list(self._saved()):
            if not todo:
                break
            if not apply(meta):
                continue
            try:
                write_json(path, meta)
                if not outcome_tables.replace_trial(self._save_dir, meta):
                    raise RuntimeError("its trials.csv row was not found")
            except Exception as exc:
                self._node.get_logger().warn(
                    f"TrialRecorder: trial {meta.get('trial_index')}'s cancelled reward pulses not fully recorded "
                    f"({exc}); rebuild its tables with analysis/outcome_tables.py")
        if todo:
            self._node.get_logger().warn(f"TrialRecorder: cancelled reward bursts {sorted(todo)} belong to no "
                                         f"recent trial; not recorded.")

    def _saved(self) -> deque:
        """The last few saved trials (sidecar path, sidecar), newest first: where a burst that outlived its
        trial is written back if Stop cuts it short."""
        if not isinstance(getattr(self, "_recent", None), deque):
            self._recent = deque(maxlen=3)
        return self._recent

    def stop_and_save(self) -> Optional[str]:
        if not self._active:
            return None
        # trial_end is marked and stop_and_save() called in the same breath, so without this the
        # final event never reaches a row -- the file closes before the next sample arrives.
        if self._pending and self._last_msg is not None:
            try:
                self._on_state(self._last_msg)
            except Exception:
                pass
        self._active = False
        self._sidecar["clock_sync"]["end"] = self._clock_triple()
        self._sidecar["partial"] = False
        self._sidecar["samples"] = self._rows
        path = self._path
        try:
            if self._fh:
                self._fh.close()
            self._write_sidecar()
            if self._sidecar.get("rewards"):
                self._saved().appendleft((path[:-4] + ".meta.json", self._sidecar))
            self._node.get_logger().info(
                f"TrialRecorder: {self._rows} samples -> {os.path.basename(path)} (+ .meta.json)")
        except Exception as exc:
            self._node.get_logger().error(f"TrialRecorder failed to close cleanly: {exc}")
        finally:
            self._fh, self._writer = None, None
        # The behavioural tables (trials.csv, ...): a view of the sidecar just written, so a failure here
        # never costs data -- they can be rebuilt with analysis/outcome_tables.py.
        try:
            outcome_tables.append_trial(self._save_dir, self._sidecar)
            if not self._docs_written:
                outcome_tables.write_column_docs(self._save_dir, self._experiment)
                self._docs_written = True
        except Exception as exc:
            self._node.get_logger().warn(f"TrialRecorder: trials.csv not updated ({exc}); rebuild it with "
                                         f"analysis/outcome_tables.py")
        return path

    # ------------------------------------------------------------------ sampling

    def _on_state(self, msg: LBRState) -> None:
        self._last_msg = msg
        if not self._active or self._writer is None:
            return
        try:
            wall = time.time()
            if self._t0 is None:
                self._t0 = wall
            ros = self._node.get_clock().now().nanoseconds * 1e-9
            q = np.asarray(msg.measured_joint_position, dtype=float)
            T = self._fk(q)
            qx, qy, qz, qw = _quat_from_matrix(T)

            ev = "|".join(e for e, _ in self._pending)
            arg = "|".join("" if a is None else str(a) for _, a in self._pending)
            self._pending = []

            row = [f"{wall - self._t0:.4f}", f"{wall:.6f}", f"{ros:.6f}",
                   msg.time_stamp_sec, msg.time_stamp_nano_sec,
                   f"{T[0,3]:.6f}", f"{T[1,3]:.6f}", f"{T[2,3]:.6f}",
                   f"{qx:.6f}", f"{qy:.6f}", f"{qz:.6f}", f"{qw:.6f}"]
            row += [f"{v:.6f}" for v in msg.measured_joint_position]
            row += [f"{v:.6f}" for v in msg.commanded_joint_position]
            row += [f"{v:.3f}" for v in msg.external_torque]
            row += [f"{msg.tracking_performance:.4f}", msg.session_state, msg.connection_quality,
                    msg.safety_state, msg.drive_state, msg.control_mode, ev,
                    arg]
            if self._extra_fn is not None:
                row += list(self._extra_fn(T))
            if self._ee_fn is not None:
                row += self._ee_fn()

            self._writer.writerow(row)
            self._rows += 1
            # Flush on event rows so a crash cannot lose the thing that mattered.
            if ev and self._fh:
                self._fh.flush()
        except Exception:
            pass  # never take the node down over a recording failure

    def _write_sidecar(self) -> None:
        """(Re)write the sidecar beside the CSV. Always the same stem as self._path, so the two can
        never disagree -- they did once, because the sidecar was only written at stop and an
        interrupted trial left a CSV with no partner."""
        if not self._path:
            return
        try:
            self._sidecar["events"] = self._events
            write_json(self._path[:-4] + ".meta.json", self._sidecar)
        except Exception as exc:
            self._node.get_logger().warn(f"TrialRecorder: sidecar write failed: {exc}")

    # ------------------------------------------------------------------ metadata

    def _send_experiment_start(self) -> dict:
        """The run's experiment start: the sync hook sends its pulse (with nsp_sync.enabled, SYNC 3,
        nsp_sync.experiment_start_output) and the moment is kept, once per run, in
        <run>/experiment_start.json and in every trial's sidecar. Sent here, as the orchestrator comes
        up and before trial 1, so every experiment and every launch (dashboard or terminal) has it."""
        if self._on_event is not None:
            try:
                self._on_event("experiment_start", None)    # pulse first, as in mark()
            except Exception as exc:
                self._node.get_logger().warn(f"TrialRecorder sync hook failed on 'experiment_start': {exc}")
        rec = self._clock_triple()
        node = self._node
        enabled = node.has_parameter("nsp_sync.enabled") and bool(node.get_parameter("nsp_sync.enabled").value)
        rec["pulse_sent"] = bool(enabled and self._on_event is not None)
        rec["output"] = (int(node.get_parameter("nsp_sync.experiment_start_output").value)
                         if node.has_parameter("nsp_sync.experiment_start_output") else None)
        self._write_experiment_start(rec)
        return rec

    def _write_experiment_start(self, rec: dict) -> None:
        try:
            os.makedirs(self._save_dir, exist_ok=True)
            write_json(os.path.join(self._save_dir, "experiment_start.json"),
                       {"experiment": self._experiment, "session_id": self._session_id, **rec})
        except OSError as exc:
            self._node.get_logger().warn(f"TrialRecorder: could not write experiment_start.json: {exc}")

    def add_to_experiment_start(self, **fields) -> None:
        """Something the whole run shares, known only after the recorder started (the tare calibration it
        uses): added to experiment_start.json, and to every trial sidecar's experiment_start from the next
        trial on."""
        self._experiment_start.update(fields)
        self._write_experiment_start(self._experiment_start)

    @property
    def run_dir(self) -> str:
        """This run's folder."""
        return self._save_dir

    def _clock_triple(self) -> dict:
        m = self._last_msg
        return {
            "t_wall": time.time(),
            "t_ros": self._node.get_clock().now().nanoseconds * 1e-9,
            "fri_s": int(m.time_stamp_sec) if m else None,
            "fri_ns": int(m.time_stamp_nano_sec) if m else None,
        }

    def _fri_snapshot(self) -> dict:
        m = self._last_msg
        if m is None:
            return {}
        return {"sample_time_s": float(m.sample_time), "session_state": int(m.session_state),
                "control_mode": int(m.control_mode),
                "measured_joint_rad": [float(v) for v in m.measured_joint_position],
                "commanded_joint_rad": [float(v) for v in m.commanded_joint_position]}

    def _param_dump(self) -> dict:
        """Full resolved parameter set. The orchestrators run with
        automatically_declare_parameters_from_overrides=True, so this is the whole experiment
        config with no extra plumbing."""
        out = {}
        try:
            for name in self._node._parameters:  # noqa: SLF001 - no public 'list all' in rclpy
                if name in ("robot_description", "use_sim_time"):
                    continue          # the URDF is enormous and sim_time is noise
                out[name] = self._node.get_parameter(name).value
        except Exception:
            pass
        return out

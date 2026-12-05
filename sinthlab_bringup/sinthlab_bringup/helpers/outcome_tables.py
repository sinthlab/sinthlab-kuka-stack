"""Behavioural outcome tables: plain CSVs of what happened, beside the robot recordings.

The robot recording (one CSV of samples + one JSON sidecar per trial) holds everything, but not in a
form you can open and read. These tables are views of it:

    <run folder>/trials.csv       one row per trial: the COMMON columns below, then the task's own
    <run folder>/<unit>.csv       optional: one row per unit, only for a task whose trial holds many of
                                  something (Long moves: movements.csv). Trial-based tasks don't need it.
    <data folder>/sessions.csv    one row per run (a Start-to-Stop session), across every run: the
                                  history "today vs recent sessions" reads

where the data folder is analysis/ (data_dir() below) and a run folder is named YYYYMMDD_subject_task_HHMMSS.

THE SIDECAR IS THE RECORD; THESE ARE VIEWS. Every row is computed from the sidecars by the functions
here, so a table can be rebuilt at any time, for any run, including runs recorded before it existed:

    python3 analysis/outcome_tables.py                 # every run folder: trials.csv, unit tables, sessions.csv
    python3 analysis/outcome_tables.py <run folder>    # one run

Live, TrialRecorder.stop_and_save() appends each trial's rows as the trial ends (so a crash loses at most
the trial under way), and the dashboard adds the run's sessions.csv row when the run ends.

A REBUILD NEVER LOSES A ROW. rebuild_run() reads every sidecar first and refuses (RebuildRefused, the tables
left as they were) if two claim the same trial or the sidecars mix experiments or sessions, if a trial in the
existing tables has no readable sidecar (a copy still under way, a damaged file), or if the sidecars or tables
change while it works. A sidecar that cannot be read whole and whose trial no table holds (the last trial of a
run stopped mid-write) is left out, and the bulk command says so. Hidden `._*` files that macOS leaves on
copied folders are not sidecars. Otherwise it writes the new tables to a staging folder,
checks them, and only then moves them into place. sessions.csv is rewritten whole under a lock file
(sessions.csv.lock), so a dashboard finishing a run and a bulk rebuild cannot drop each other's rows.

No ROS here: the recorder, the dashboard and the analysis scripts all import it.

ADDING A TASK'S TABLES. Subclass TaskTables and register it for the experiment keys it covers (see
CentreOutTables and LongMoveTables below for real examples):

    @register("my_task")
    class MyTaskTables(TaskTables):
        paradigm_param = "my_task.mode"                          # the card's paradigm parameter, if any
        trial_columns = {"cue": "the cue colour shown at the go cue",
                         "choice": "the end reached"}
        settings = ["my_task.threshold_m"]                       # key settings, for sessions.csv
        session_columns = {"pct_correct": "correct choices over all choices [%]"}

        def trial_fields(self, tr):                              # tr: a Trial (below)
            return {"cue": tr.arg("cue_on"), "choice": tr.arg("choice")}

        def session_fields(self, trials):                        # trials: the run's trials.csv rows
            done = [r for r in trials if r["correct"] in ("0", "1")]
            return {"pct_correct": round(100 * sum(r["correct"] == "1" for r in done) / len(done), 1)
                                   if done else ""}

Every method is optional; an experiment with no registered class gets the COMMON columns only. Column
names are the dict keys; the descriptions go into tables.md beside the tables (write_column_docs). The
trial's events (with their arguments) and its parameters are all a Trial offers, so anything a task
wants in its table must be marked as an event or be a parameter: mark it in the orchestrator
(recorder.mark("choice", end)) and read it here (tr.arg("choice")). A task whose single trial holds many
units (rare) can also return extra per-unit tables: unit_tables + units(), as LongMoveTables does.
"""
from __future__ import annotations

import csv
import datetime as dt
import glob
import json
import os
import re
import shutil
import tempfile
import threading
import uuid
from contextlib import contextmanager
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

# Where every run folder goes: the recorder's save folder. One place for the recorder and the dashboard,
# so a dashboard started from a test checkout (~/lbr-test) still finds the runs.
DEFAULT_DATA_DIR = "~/lbr-stack/src/sinthlab-kuka-stack/analysis"
DATA_DIR_ENV = "SINTHLAB_DATA_DIR"


def data_dir() -> Path:
    """The data folder: $SINTHLAB_DATA_DIR if set, else ~/lbr-stack/src/sinthlab-kuka-stack/analysis."""
    return Path(os.environ.get(DATA_DIR_ENV) or DEFAULT_DATA_DIR).expanduser()


_RUN_FOLDER = re.compile(r"[0-9]{8}_([A-Za-z0-9_-]+)_([a-z0-9-]+)_[0-9]{6}(?:-[0-9]+)?")


def task_slug(experiment: str) -> str:
    """The task field of the folder name. Hyphens keep it distinct from an ID with underscores."""
    return experiment.lower().replace("colour", "color").replace("_", "-")


def run_folder_name(subject: Optional[str], experiment: str, started: dt.datetime) -> str:
    subject_id = re.sub(r"[^A-Za-z0-9_-]", "-", subject or "unknown")
    return f"{started:%Y%m%d}_{subject_id}_{task_slug(experiment)}_{started:%H%M%S}"


def create_run_folder(parent: Path, subject: Optional[str], experiment: str, started: dt.datetime) -> Path:
    """Reserve a folder for this launch, including when launches share the same second."""
    name = run_folder_name(subject, experiment, started)
    parent.mkdir(parents=True, exist_ok=True)
    number = 1
    while True:
        folder = parent / (name if number == 1 else f"{name}-{number:02d}")
        try:
            folder.mkdir()
        except FileExistsError:
            number += 1
        else:
            return folder


def is_run_folder(folder: Path, experiment: Optional[str] = None, subject: Optional[str] = None) -> bool:
    match = _RUN_FOLDER.fullmatch(folder.name)
    return bool(match and (experiment is None or match[2] == task_slug(experiment))
                and (subject is None or match[1] == subject) and folder.is_dir())


def run_folders(parent: Path, experiment: Optional[str] = None, subject: Optional[str] = None) -> List[Path]:
    if not parent.is_dir():
        return []
    return [folder for folder in parent.iterdir() if is_run_folder(folder, experiment, subject)]


def is_legacy_run_folder(folder: Path) -> bool:
    """A recording folder from before the subject-and-task names (analysis/expt_<launch>_<time>/), copied in.
    Only a folder holding trial sidecars counts: expt_* alone names nothing in particular."""
    try:
        return (folder.name.startswith("expt_") and folder.is_dir()
                and next(iter(sidecar_paths(folder)), None) is not None)
    except OSError:                    # unreadable: not listed, the other runs still are
        return False


def recording_folders(parent: Path) -> List[Path]:
    """Every recording folder directly in the data folder: run folders by their current names, plus older
    expt_* folders that hold sidecars. Session History, the Post-processing picker and the bulk rebuild all
    discover runs here; archived subfolders stay out. Unsorted."""
    if not parent.is_dir():
        return []
    return [folder for folder in parent.iterdir() if is_run_folder(folder) or is_legacy_run_folder(folder)]


TRIALS_CSV = "trials.csv"
SESSIONS_CSV = "sessions.csv"

# How each trial ended. The first of these in a trial is its outcome.
OUTCOMES = ("snap", "goal", "timeout", "reach", "reach_wrong", "choice", "choice_unrewarded", "forage_done", "probe_end", "session_end",
            "response_timeout", "early_touch", "safety_trip", "smartpad_mismatch", "go_cue_failed", "stop_requested",
            "paused")
# A choice in N-choice completes the trial whether or not it paid (the reward is its own column).
SUCCESS = ("snap", "goal", "reach", "choice", "choice_unrewarded", "forage_done", "session_end")
FAILURE = ("timeout", "reach_wrong", "response_timeout", "early_touch")
# safety_trip, smartpad_mismatch, go_cue_failed, stop_requested, paused: aborted -- neither (success left blank).
# probe_end (Foraging's probe trial, no rewards): neither too; response_timeout in Foraging may follow found zones.
# A probe is neither whatever it ended with (probe = 1): before the probe had its own clock, the search limit
# could end one as response_timeout. Its outcome stays as recorded; only success is left blank.

COMMON = {
    "run": "the run folder (one Start-to-Stop session)",
    "session_id": "the recorder's session id (launch time)",
    "subject": "subject ID entered at Start",
    "experiment": "experiment key",
    "paradigm": "the paradigm this trial ran (the card's tab)",
    "trial": "trial number in the run",
    "t_start": "trial_start [Unix s, ROS computer clock]",
    "t_go": "go cue [Unix s]",
    "t_outcome": "the outcome event [Unix s]",
    "t_end": "trial_end [Unix s]",
    "outcome": "how the trial ended: " + ", ".join(OUTCOMES),
    "success": "1 = success, 0 = failure, blank = aborted (safety, Stop, SmartPad), a Foraging probe or no outcome",
    "outcome_latency_s": "go cue to outcome [s]",
    "n_rewards": "rewards with at least one pulse commanded (a burst of reward_pulse.count pulses is one reward)",
    "reward_ms": "total valve-open time commanded [ms] (every commanded pulse of every burst)",
    "reward_pulses": "valve openings commanded (pulses Stop cancelled before they were sent are left out)",
    "reward_bursts": "each reward as pulses commanded/scheduled, in order (3/3 1/3: Stop cut the second short)",
    "reward_gap_ms": "closed valve between a burst's pulses [ms] (reward_pulse.gap_ms in force)",
    "partial": "1 = the trial's recording was cut short",
    "git_sha": "code version that ran the trial",
    "git_dirty": "1 = the code had uncommitted changes",
}

SESSION_COMMON = {
    "run": "the run folder",
    "date": "date of the first trial (local)",
    "start": "time of the first trial (local)",
    "duration_min": "first trial start to last trial end [min]",
    "subject": "subject ID",
    "experiment": "experiment key",
    "paradigms": "paradigms run, in order of first use",
    "n_trials": "trials",
    "n_success": "successful trials",
    "success_pct": "successful trials over trials with an outcome [%]",
    "n_rewards": "rewards commanded",
    "reward_ms": "total valve-open time commanded [ms]",
    "settings": "the task's key settings at the first trial (name=value; ...)",
    "changed": "settings changed during the run (name: first -> last; ...)",
    "git_sha": "code version(s)",
}


# ---------------------------------------------------------------- one trial, as the sidecar holds it
class Trial:
    """A trial's sidecar, with helpers for the task classes."""

    def __init__(self, meta: dict, run: str = "") -> None:
        self.meta = meta
        self.run = run
        # By time, keeping the recorded order for events marked together (a reward right after its outcome).
        self.events: List[Tuple[float, str, object]] = sorted(
            ((float(e.get("t_wall") or 0.0), str(e.get("event")), e.get("arg")) for e in meta.get("events", [])),
            key=lambda e: e[0])
        self.params: dict = meta.get("params") or {}

    def t(self, token: str) -> Optional[float]:
        """When `token` first happened [Unix s], or None."""
        return next((t for t, tok, _ in self.events if tok == token), None)

    def arg(self, token: str):
        """The argument of `token`'s first occurrence, or None."""
        return next((a for _, tok, a in self.events if tok == token), None)

    def all(self, token: str) -> List[Tuple[float, object]]:
        return [(t, a) for t, tok, a in self.events if tok == token]

    def has(self, token: str) -> bool:
        return any(tok == token for _, tok, _ in self.events)

    def param(self, name: str, default=None):
        return self.params.get(name, default)

    def outcome(self) -> Tuple[Optional[str], Optional[float]]:
        return next(((tok, t) for t, tok, _ in self.events if tok in OUTCOMES), (None, None))


# ---------------------------------------------------------------- the task scaffold
class TaskTables:
    """What a task adds to the tables. Every attribute and method is optional (module doc)."""
    paradigm_param: Optional[str] = None
    trial_columns: Dict[str, str] = {}
    settings: List[str] = []
    unit_tables: Dict[str, Dict[str, str]] = {}
    session_columns: Dict[str, str] = {}

    def paradigm(self, tr: Trial) -> str:
        if tr.meta.get("paradigm"):
            return str(tr.meta["paradigm"])
        return str(tr.param(self.paradigm_param, "")) if self.paradigm_param else ""

    def trial_fields(self, tr: Trial) -> dict:
        return {}

    def units(self, tr: Trial) -> Dict[str, List[dict]]:
        return {}

    def session_fields(self, trials: List[dict]) -> dict:
        return {}


_REGISTRY: Dict[str, TaskTables] = {}


def register(*experiments: str):
    """Class decorator: use this TaskTables for these experiment keys."""
    def deco(cls):
        for key in experiments:
            _REGISTRY[key] = cls()
        return cls
    return deco


def tables_for(experiment: str) -> TaskTables:
    return _REGISTRY.get(experiment) or TaskTables()


def trial_paradigm(meta: dict) -> str:
    """The paradigm a trial ran, as trials.csv and the NWB trials table both give it: the task's own lookup
    (TaskTables.paradigm, usually a parameter under `params`), else a top-level `paradigm`, which Apple Pluck
    and older recordings write."""
    tr = Trial(meta)
    return tables_for(str(meta.get("experiment", ""))).paradigm(tr) or str(meta.get("paradigm") or "")


# ---------------------------------------------------------------- rows
def _num(x, nd=4):
    return "" if x is None else round(float(x), nd)


def _issued(reward: dict) -> int:
    """Pulses of one reward that were commanded: its scheduled `count`, unless Stop cancelled some (`issued`,
    written by TrialRecorder.note_rewards_cancelled). Sidecars from before bursts or before cancellation was
    recorded have no `issued`: every scheduled pulse counts, as they always did."""
    count = int(reward.get("count", 1))
    return max(0, min(count, int(reward.get("issued", count))))


def trial_row(meta: dict, run: str = "") -> dict:
    """The trials.csv row for one sidecar: COMMON, then the task's columns."""
    tr = Trial(meta, run)
    task = tables_for(str(meta.get("experiment", "")))
    outcome, t_out = tr.outcome()
    t_go = tr.t("cue_go")
    rewards = meta.get("rewards") or []
    sent = [_issued(r) for r in rewards]
    gaps = [r["gap_ms"] for r in rewards if r.get("gap_ms") is not None]
    git = meta.get("git") or {}
    row = {
        "run": run, "session_id": meta.get("session_id", ""), "subject": meta.get("subject") or "",
        "experiment": meta.get("experiment", ""), "paradigm": trial_paradigm(meta),
        "trial": meta.get("trial_index", ""),
        "t_start": _num(tr.t("trial_start"), 3), "t_go": _num(t_go, 3), "t_outcome": _num(t_out, 3),
        "t_end": _num(tr.t("trial_end"), 3),
        "outcome": outcome or "",
        "success": 1 if outcome in SUCCESS else 0 if outcome in FAILURE else "",
        "outcome_latency_s": _num(t_out - t_go, 3) if t_out is not None and t_go is not None else "",
        "n_rewards": sum(1 for n in sent if n > 0),
        "reward_ms": sum(int(r.get("ms", 0)) * n for r, n in zip(rewards, sent)),
        "reward_pulses": sum(sent),
        "reward_bursts": " ".join(f"{n}/{int(r.get('count', 1))}" for r, n in zip(rewards, sent)),
        "reward_gap_ms": int(gaps[0]) if gaps else "",
        "partial": 1 if meta.get("partial") else 0,
        "git_sha": git.get("sha") or "", "git_dirty": "" if git.get("dirty") is None else int(bool(git["dirty"])),
    }
    extra = task.trial_fields(tr)
    row.update({k: extra.get(k, "") for k in task.trial_columns})
    if extra.get("probe") == 1:
        row["success"] = ""
    return row


def trial_columns(experiment: str) -> List[str]:
    return list(COMMON) + list(tables_for(experiment).trial_columns)


def unit_rows(meta: dict, run: str = "") -> Dict[str, List[dict]]:
    """{table name: rows} for one sidecar; each row starts with run and trial."""
    task = tables_for(str(meta.get("experiment", "")))
    out = {}
    for name, rows in task.units(Trial(meta, run)).items():
        out[name] = [{"run": run, "trial": meta.get("trial_index", ""), **r} for r in rows]
    return out


def unit_columns(experiment: str, table: str) -> List[str]:
    return ["run", "trial"] + list(tables_for(experiment).unit_tables[table])


# ---------------------------------------------------------------- writing, live and in bulk
def _append(path: Path, columns: List[str], rows: Iterable[dict]) -> None:
    rows = list(rows)
    if not rows:
        return
    if path.exists():
        with path.open(newline="") as f:
            header = next(csv.reader(f), [])
        if header != columns:      # written by another code version: start a fresh file beside it
            path = path.with_name(f"{path.stem}_{dt.datetime.now():%Y%m%d_%H%M%S}{path.suffix}")
    new = not path.exists()
    with path.open("a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        if new:
            w.writeheader()
        w.writerows(rows)


def _write_trial(dest: Path, run: str, meta: dict) -> None:
    exp = str(meta.get("experiment", ""))
    _append(dest / TRIALS_CSV, trial_columns(exp), [trial_row(meta, run)])
    for name, rows in unit_rows(meta, run).items():
        _append(dest / f"{name}.csv", unit_columns(exp, name), rows)


def append_trial(run_folder, meta: dict) -> None:
    """Add one finished trial to its run's tables. Called by TrialRecorder.stop_and_save()."""
    folder = Path(run_folder)
    _write_trial(folder, folder.name, meta)


SIDECAR_GLOB = "*.meta.json"


def sidecar_paths(run_folder) -> List[Path]:
    """The run's sidecar files, sorted. Hidden names are left out: macOS adds `._<name>` files (AppleDouble)
    beside every file it copies to an exFAT or FAT stick or an SMB share, and those are not sidecars."""
    try:
        return sorted(p for p in Path(run_folder).glob(SIDECAR_GLOB) if not p.name.startswith("."))
    except OSError:
        return []


def replace_trial(run_folder, meta: dict) -> bool:
    """Rewrite one trial's trials.csv row from its (updated) sidecar -- Stop cut short a reward burst that ran
    past the trial's end. Looked for in trials.csv and in any trials_<time>.csv that _append started beside an
    older-header one; matched by trial and session; written to a temporary file, then swapped in. False
    (nothing written) when no table with this code's columns holds exactly that one row: rebuild it instead."""
    folder = Path(run_folder)
    columns = trial_columns(str(meta.get("experiment", "")))
    trial, session = str(meta.get("trial_index", "")), str(meta.get("session_id", ""))
    stem, suffix = Path(TRIALS_CSV).stem, Path(TRIALS_CSV).suffix
    found = []
    for path in [folder / TRIALS_CSV] + sorted(folder.glob(f"{stem}_*{suffix}")):
        if not path.is_file():
            continue
        with path.open(newline="") as f:
            reader = csv.DictReader(f)
            header, rows = reader.fieldnames, list(reader)
        if header != columns:
            continue
        found += [(path, rows, i) for i, r in enumerate(rows)
                  if r.get("trial") == trial and r.get("session_id", "") == session]
    if len(found) != 1:
        return False
    path, rows, i = found[0]
    rows[i] = trial_row(meta, folder.name)
    tmp = path.with_name(f".{path.name}.{os.getpid()}.tmp")
    with tmp.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    os.replace(tmp, path)
    return True


def sidecars(run_folder) -> List[dict]:
    """The run's readable trial sidecars, in trial order; unreadable ones are skipped (for summaries that can
    wait for a copy to finish; rebuild_run() reads them strictly instead)."""
    out = []
    for p in sorted(glob.glob(os.path.join(str(run_folder), SIDECAR_GLOB))):
        try:
            with open(p) as f:
                out.append(json.load(f))
        except (OSError, json.JSONDecodeError):
            continue
    return sorted(out, key=lambda m: int(m.get("trial_index") or 0))


class RebuildRefused(ValueError):
    """rebuild_run() left the run's tables as they were (the message says why)."""


def _trial_key(value) -> Optional[int]:
    """A trial number as a sidecar's trial_index or a table's trial column holds it. None when there is none
    (older recordings wrote 0 or nothing); ValueError when it is not a whole number."""
    if value is None or str(value).strip() == "":
        return None
    try:
        if isinstance(value, bool):
            raise ValueError
        number = float(str(value).strip())
        whole = int(number)
    except (ValueError, OverflowError):
        raise ValueError(f"trial number {value!r}") from None
    if number != whole:
        raise ValueError(f"trial number {value!r}")
    return whole if whole > 0 else None


def _signature(paths: Iterable[Path]) -> tuple:
    """Names, sizes and modification times: changes while a copy is still writing."""
    out = []
    for p in sorted(set(paths)):
        try:
            st = p.stat()
            out.append((p.name, st.st_size, st.st_mtime_ns))
        except FileNotFoundError:
            out.append((p.name, None, None))
    return tuple(out)


def _read_sidecars(run_folder) -> Tuple[List[dict], List[str]]:
    """(the readable sidecars in trial order, "<name> (<error>)" for each one that cannot be read whole).
    RebuildRefused when a readable one gives no usable trial number, two give the same trial, or they mix
    experiments or sessions."""
    found: List[Tuple[Optional[int], str, dict]] = []
    unreadable, problems = [], []
    for p in sidecar_paths(run_folder):
        try:
            with p.open(encoding="utf-8") as f:
                meta = json.load(f)
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            unreadable.append(f"{p.name} ({exc.__class__.__name__})")
            continue
        if not isinstance(meta, dict):
            problems.append(f"{p.name} is not a trial sidecar")
            continue
        try:
            key = _trial_key(meta.get("trial_index"))
        except ValueError:
            problems.append(f"{p.name} has trial_index {meta.get('trial_index')!r}")
            continue
        found.append((key, p.name, meta))
    if problems:
        raise RebuildRefused("; ".join(problems))
    seen: Dict[int, str] = {}
    for key, name, _ in found:
        if key is not None:
            if key in seen:
                raise RebuildRefused(f"{seen[key]} and {name} are both trial {key}")
            seen[key] = name
    for field in ("experiment", "session_id"):
        values = sorted({str(m[field]) for _, _, m in found if m.get(field) not in (None, "")})
        if len(values) > 1:
            raise RebuildRefused(f"the sidecars mix {field}s ({', '.join(values)})")
    return [m for _, _, m in sorted(found, key=lambda f: f[0] or 0)], unreadable


def read_sidecars_strict(run_folder) -> List[dict]:
    """Every sidecar of the run, in trial order, or RebuildRefused: one cannot be read whole (still copying,
    damaged) or gives no usable trial number, two give the same trial, or they mix experiments or sessions."""
    metas, unreadable = _read_sidecars(run_folder)
    if unreadable:
        raise RebuildRefused("; ".join(f"{u} cannot be read (still copying?)" for u in unreadable))
    return metas


def unreadable_sidecars(run_folder) -> List[str]:
    """Sidecars that cannot be read whole, "<name> (<error>)": usually the last trial of a run stopped while
    the recorder was rewriting its sidecar, or a copy still under way. rebuild_run() leaves them out when no
    table holds their trial, and refuses otherwise."""
    out = []
    for p in sidecar_paths(run_folder):
        try:
            with p.open(encoding="utf-8") as f:
                json.load(f)
        except (OSError, UnicodeDecodeError, json.JSONDecodeError) as exc:
            out.append(f"{p.name} ({exc.__class__.__name__})")
    return out


def _read_table(path: Path) -> Optional[Tuple[List[str], List[dict]]]:
    """(header, rows) of an existing table, None if there is none; RebuildRefused if it cannot be read."""
    if not path.exists():
        return None
    try:
        with path.open(newline="", encoding="utf-8") as f:
            reader = csv.DictReader(f)
            rows = list(reader)
            return list(reader.fieldnames or []), rows
    except (OSError, UnicodeDecodeError, csv.Error) as exc:
        raise RebuildRefused(f"{path.name} cannot be read ({exc.__class__.__name__}); move it aside to rebuild")


def _check_covered(name: str, table: Tuple[List[str], List[dict]], metas: List[dict], whole_trials: bool,
                   unreadable: Sequence[str] = ()) -> None:
    """Every trial in an existing table must have a readable sidecar of the same session and experiment. An
    unreadable sidecar names no trial, so one only blocks the rebuild when a table trial is left without one."""
    why = (f" ({'; '.join(unreadable)} cannot be read: still copying?)" if unreadable
           else " (still copying, or moved away?)")
    header, rows = table
    by_key = {}
    for m in metas:
        key = _trial_key(m.get("trial_index"))
        if key is not None:
            by_key[key] = m
    missing, mismatched, unnumbered = set(), [], 0
    for r in rows:
        try:
            key = _trial_key(r.get("trial"))
        except ValueError:
            key = None
        if key is None:
            unnumbered += 1
            continue
        m = by_key.get(key)
        if m is None:
            missing.add(key)
            continue
        for col in ("session_id", "experiment"):
            mine, theirs = str(r.get(col) or ""), str(m.get(col) or "")
            if mine and theirs and mine != theirs:
                mismatched.append(f"trial {key} has {col} {mine} in {name} but {theirs} in its sidecar")
    if missing:
        listed = ", ".join(str(k) for k in sorted(missing)[:10]) + (" ..." if len(missing) > 10 else "")
        raise RebuildRefused(f"{name} has trial(s) {listed} with no readable sidecar{why}")
    if mismatched:
        raise RebuildRefused("; ".join(mismatched[:5]))
    # Rows without a trial number (older recordings): a whole-trial table may not shrink.
    if whole_trials:
        spare = sum(_trial_key(m.get("trial_index")) is None for m in metas)
        if "trial" not in header:
            spare, unnumbered = len(metas), len(rows)
        if unnumbered > spare:
            raise RebuildRefused(f"{name} has {unnumbered} rows without a trial number but only {spare} "
                                 f"such readable sidecars{why if unreadable else ''}")


def orphan_recordings(run_folder) -> List[str]:
    """Trajectory CSVs with no sidecar beside them: a copy still under way, or (before September 2026) a
    trial interrupted before its sidecar was written. The tables cannot include them either way."""
    folder = Path(run_folder)
    return sorted(p.name for p in folder.glob("robot_trajectory_*.csv")
                  if not p.name.startswith(".") and not p.with_name(p.name[:-4] + ".meta.json").exists())


def rebuild_run(run_folder) -> int:
    """Rewrite trials.csv, the unit tables and tables.md of a run from its sidecars; return the number of
    trials. Raises RebuildRefused, with every table left as it was, whenever the sidecars could not stand in
    for the tables in full (module doc). A sidecar that cannot be read whole is left out when no table holds
    its trial (a trial cut off by Stop; unreadable_sidecars() lists it). A run with no readable sidecars and
    no tables is left alone and returns 0."""
    folder = Path(run_folder)
    if not folder.is_dir():
        raise RebuildRefused(f"{folder} is not a folder")

    def watched() -> List[Path]:
        return sidecar_paths(folder) + [p for p in folder.glob("*.csv")
                                         if not p.name.startswith(("robot_trajectory_", "."))]
    before = _signature(watched())
    metas, unreadable = _read_sidecars(folder)
    trials = _read_table(folder / TRIALS_CSV)
    # The sidecars' experiment sets the columns; with none, the table's own says which unit tables to keep.
    exp = str(metas[0].get("experiment", "")) if metas else str(
        next((r.get("experiment") for r in (trials[1] if trials else []) if r.get("experiment")), ""))
    unit_names = list(tables_for(exp).unit_tables)
    units = {n: _read_table(folder / f"{n}.csv") for n in unit_names}

    if not metas:
        held = [n for n, t in [(TRIALS_CSV, trials)] + [(f"{n}.csv", t) for n, t in units.items()] if t and t[1]]
        if held:
            raise RebuildRefused(f"no readable sidecars, but {', '.join(held)} holds trials"
                                 + (f" ({'; '.join(unreadable)} cannot be read: still copying?)" if unreadable else ""))
        return 0
    if trials:
        _check_covered(TRIALS_CSV, trials, metas, whole_trials=True, unreadable=unreadable)
    for n, t in units.items():
        if t:
            _check_covered(f"{n}.csv", t, metas, whole_trials=False, unreadable=unreadable)

    stage = Path(tempfile.mkdtemp(prefix=".rebuild-", dir=folder))
    try:
        for m in metas:
            _write_trial(stage, folder.name, m)
        write_column_docs(stage, exp)
        staged = _read_table(stage / TRIALS_CSV)
        if not staged or staged[0] != trial_columns(exp) or len(staged[1]) != len(metas):
            raise RebuildRefused("the rebuilt trials.csv did not come out one row per sidecar")
        expected = {TRIALS_CSV, "tables.md"} | {f"{n}.csv" for n in unit_names}
        if {p.name for p in stage.iterdir()} - expected:     # a table split by _append, or one not registered
            raise RebuildRefused("the sidecars gave tables with different columns")
        if _signature(watched()) != before:
            raise RebuildRefused("the sidecars or tables changed while rebuilding (still copying?); try again")
        # Unit tables first and trials.csv last: each file is replaced whole, never left half written.
        for n in unit_names:
            if (stage / f"{n}.csv").exists():
                os.replace(stage / f"{n}.csv", folder / f"{n}.csv")
            elif (folder / f"{n}.csv").exists():
                os.unlink(folder / f"{n}.csv")      # every trial checked above; none has a unit now
        os.replace(stage / "tables.md", folder / "tables.md")
        os.replace(stage / TRIALS_CSV, folder / TRIALS_CSV)
    finally:
        shutil.rmtree(stage, ignore_errors=True)
    return len(metas)


def read_trials(run_folder) -> List[dict]:
    p = Path(run_folder) / TRIALS_CSV
    if not p.exists():
        return []
    with p.open(newline="") as f:
        return list(csv.DictReader(f))


def write_column_docs(run_folder, experiment: str) -> None:
    """tables.md beside the tables: what every column means."""
    task = tables_for(experiment)
    lines = [f"# Outcome tables ({experiment})", "",
             "Computed from the trial sidecars by sinthlab_bringup/helpers/outcome_tables.py; rebuild with "
             "`python3 analysis/outcome_tables.py <this folder>`.", "", f"## {TRIALS_CSV}", ""]
    lines += [f"- `{k}`: {v}" for k, v in {**COMMON, **task.trial_columns}.items()]
    for name, cols in task.unit_tables.items():
        lines += ["", f"## {name}.csv", "", "- `run`, `trial`: as in trials.csv"]
        lines += [f"- `{k}`: {v}" for k, v in cols.items()]
    (Path(run_folder) / "tables.md").write_text("\n".join(lines) + "\n")


# ---------------------------------------------------------------- the session (run) row
def _fmt(v) -> str:
    return json.dumps(v) if isinstance(v, (list, dict)) else str(v)


def summarize(run: str, rows: List[dict], first_params: dict, last_params: dict) -> Optional[dict]:
    """A run's sessions.csv row from its trials.csv rows and the parameters at its first and last trial.
    Used for recorded runs (session_row) and by the dashboard's demo mode alike."""
    if not rows:
        return None
    rows = [{k: "" if v is None else str(v) for k, v in r.items()} for r in rows]   # as read from the CSV
    exp = rows[0]["experiment"]
    task = tables_for(exp)
    starts = [float(r["t_start"]) for r in rows if r.get("t_start")]
    ends = [float(r["t_end"]) for r in rows if r.get("t_end")]
    t0 = min(starts) if starts else None
    # A Foraging probe has nothing to succeed at, also in a trials.csv written before success was blank for it.
    with_outcome = [r for r in rows if r["success"] in ("0", "1") and r.get("probe") != "1"]
    n_ok = sum(r["success"] == "1" for r in rows)
    paradigms = list(dict.fromkeys(r["paradigm"] for r in rows if r["paradigm"]))
    first, last = first_params or {}, last_params or {}
    settings = "; ".join(f"{k}={_fmt(first[k])}" for k in settings_for(exp) if k in first)
    # Everything that changed between the first and the last trial (live changes during the run).
    changed = "; ".join(f"{k}: {_fmt(first[k])} -> {_fmt(last[k])}" for k in sorted(first)
                        if k in last and first[k] != last[k])
    row = {
        "run": run,
        "date": dt.datetime.fromtimestamp(t0).strftime("%Y-%m-%d") if t0 else "",
        "start": dt.datetime.fromtimestamp(t0).strftime("%H:%M") if t0 else "",
        "duration_min": round((max(ends) - t0) / 60.0, 1) if t0 and ends else "",
        "subject": next((r["subject"] for r in rows if r["subject"]), ""),
        "experiment": exp,
        "paradigms": " | ".join(paradigms),
        "n_trials": len(rows), "n_success": n_ok,
        "success_pct": round(100.0 * n_ok / len(with_outcome), 1) if with_outcome else "",
        "n_rewards": sum(int(r["n_rewards"] or 0) for r in rows),
        "reward_ms": sum(int(r["reward_ms"] or 0) for r in rows),
        "settings": settings, "changed": changed,
        "git_sha": " | ".join(dict.fromkeys(r["git_sha"] for r in rows if r.get("git_sha"))),
    }
    extra = task.session_fields(rows)
    row.update({k: extra.get(k, "") for k in task.session_columns})
    return row


def session_row(run_folder) -> Optional[dict]:
    """The run's sessions.csv row, from its trials.csv and sidecars; None if it has no trials."""
    folder = Path(run_folder)
    rows = read_trials(folder)
    metas = sidecars(folder)
    if not rows or not metas:
        return None
    return summarize(folder.name, rows, metas[0].get("params") or {}, metas[-1].get("params") or {})


def recorded_session_row(run_folder) -> Optional[dict]:
    """Summarize completed trial sidecars without writing any derived tables."""
    folder = Path(run_folder)
    metas = [m for m in sidecars(folder) if not m.get("partial")]
    if not metas:
        return None
    rows = [trial_row(m, folder.name) for m in metas]
    return summarize(folder.name, rows, metas[0].get("params") or {}, metas[-1].get("params") or {})


def session_order(row: dict) -> tuple:
    return tuple(row.get(k) or "" for k in ("date", "start", "run"))


def update_sessions(run_folder, sessions_csv=None) -> Optional[dict]:
    """Add (or replace) the run's row in sessions.csv."""
    row = session_row(run_folder)
    if row is None:
        return None
    upsert_session(row, Path(sessions_csv) if sessions_csv else Path(run_folder).parent / SESSIONS_CSV)
    return row


try:                                   # the cross-process lock: flock on Linux and macOS, msvcrt on Windows
    import fcntl
except ImportError:                    # pragma: no cover - Windows
    fcntl = None
    import msvcrt

_INDEX_THREADS = threading.Lock()      # one writer per process too (msvcrt locks are not per open file)


@contextmanager
def _index_lock(path: Path):
    """Hold <path>.lock for the whole read, modify and replace of an index file, across processes."""
    with _INDEX_THREADS:
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path.with_name(path.name + ".lock"), "a+b") as fh:
            if fcntl is not None:
                fcntl.flock(fh.fileno(), fcntl.LOCK_EX)
            else:                      # pragma: no cover - Windows
                fh.seek(0)
                while True:
                    try:
                        msvcrt.locking(fh.fileno(), msvcrt.LK_LOCK, 1)
                        break
                    except OSError:    # LK_LOCK gives up after about 10 s; keep waiting
                        continue
            try:
                yield
            finally:
                if fcntl is not None:
                    fcntl.flock(fh.fileno(), fcntl.LOCK_UN)
                else:                  # pragma: no cover - Windows
                    fh.seek(0)
                    msvcrt.locking(fh.fileno(), msvcrt.LK_UNLCK, 1)


def upsert_session(row: dict, path) -> None:
    """Add (or replace, by run) one row in sessions.csv. Small file: rewritten whole, columns = the common
    ones, then every task's own, in order of first appearance. The read, the change and the replace happen
    under sessions.csv.lock, through a temporary file of this writer's own, so two writers (the dashboard
    finishing a run, a bulk rebuild) each keep the other's row."""
    path = Path(path)
    with _index_lock(path):
        rows = []
        if path.exists():
            with path.open(newline="") as f:
                rows = [r for r in csv.DictReader(f) if r.get("run") != row["run"]]
        rows.append(row)
        rows.sort(key=session_order)
        cols = list(SESSION_COMMON)
        for r in rows:
            cols += [k for k in r if k not in cols]
        tmp = path.with_name(f".{path.name}.{os.getpid()}.{uuid.uuid4().hex[:8]}.tmp")
        try:
            with tmp.open("x", newline="") as f:
                w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
                w.writeheader()
                w.writerows(rows)
            os.replace(tmp, path)
        finally:
            if tmp.exists():
                tmp.unlink()


# Settings worth comparing across sessions in every task, then each task's own (TaskTables.settings).
COMMON_SETTINGS = ["reward_pulse.pulse_ms", "reward_pulse.count", "response_timeout_sec", "quiet_window_sec", "move_to_park.hold_sec",
                   "quiet_gate.penalty_sec", "free_move.damping_ns_per_m"]


def settings_for(experiment: str) -> List[str]:
    """The settings sessions.csv keeps for an experiment (and the dashboard compares across sessions)."""
    return list(dict.fromkeys(tables_for(experiment).settings + COMMON_SETTINGS))


def parse_settings(text: str) -> Dict[str, str]:
    """sessions.csv's `settings` cell -> {name: value as written}."""
    out = {}
    for part in str(text or "").split("; "):
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def history(experiment: str, subject: str = "", n: int = 3, sessions_csv=None,
            *, rows: Optional[Sequence[dict]] = None) -> List[dict]:
    """The last n sessions of an experiment (for one subject, if given), oldest first, each with its
    settings parsed (`settings_dict`)."""
    sessions = read_sessions(sessions_csv) if rows is None else rows
    matching = [r for r in sessions if r.get("experiment") == experiment and (not subject or r.get("subject") == subject)]
    out = matching[-n:] if n else matching
    return [{**r, "settings_dict": parse_settings(r.get("settings", ""))} for r in out]


def read_sessions(sessions_csv=None) -> List[dict]:
    path = Path(sessions_csv) if sessions_csv else data_dir() / SESSIONS_CSV
    if not path.exists():
        return []
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


# ================================================================ the tasks' own tables
def _split_kv(arg) -> dict:
    """"length=0.123;straightness=0.91" -> {"length": "0.123", ...}"""
    out = {}
    for part in str(arg or "").split(";"):
        if "=" in part:
            k, v = part.split("=", 1)
            out[k.strip()] = v.strip()
    return out


@register("move_vertical", "move_horizontal", "move_rails")
class CentreOutTables(TaskTables):
    """Centre-out reach on a rail (actions/centre_out.py)."""
    paradigm_param = "centre_out.target"
    trial_columns = {
        "target": "the goal: an end's name, or either",
        "closed_end": "the end closed off this trial (restricted cued), else blank",
        "chosen_end": "the end the arm reached, blank if none",
        "correct": "1 = reached a goal end, 0 = the other end, blank = no reach",
        "first_correct": "1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: "
                         "before he corrected), blank = no reach",
        "n_wrong_end": "cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)",
        "rail": "the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)",
        "end_tol_m": "how close to an end counted as reaching it [m]",
    }
    settings = ["centre_out.target", "rails.axis", "centre_out.max_repeats", "centre_out.wrong_timeout_sec",
                "centre_out.end_tol_m", "reward_pulse.pulse_ms"]
    session_columns = {"n_reaches": "trials ending in a reach (either end)",
                       "pct_correct": "reaches to a goal end over all reaches [%]",
                       "pct_first_correct": "trials whose first end reached was a goal end, over all reaches [%]"}

    def trial_fields(self, tr):
        chosen = tr.arg("reach") if tr.has("reach") else tr.arg("reach_wrong")
        wrong = len(tr.all("wrong_end"))
        correct = 1 if tr.has("reach") else 0 if tr.has("reach_wrong") else ""
        return {"target": tr.arg("target") or "", "closed_end": tr.arg("closed_end") or "",
                "chosen_end": chosen or "",
                "correct": correct,
                "first_correct": "" if correct == "" else 0 if wrong else correct,
                "n_wrong_end": wrong,
                "rail": tr.param("rails.axis") or {"y": "horizontal", "z": "vertical"}.get(
                    str(tr.param("free_move.rail_axis", "")), ""),
                "end_tol_m": tr.param("centre_out.end_tol_m", "")}

    def session_fields(self, trials):
        reached = [r for r in trials if r.get("correct") in ("0", "1")]
        ok = sum(r["correct"] == "1" for r in reached)
        first = sum(r.get("first_correct") == "1" for r in reached)
        return {"n_reaches": len(reached),
                "pct_correct": round(100.0 * ok / len(reached), 1) if reached else "",
                "pct_first_correct": round(100.0 * first / len(reached), 1) if reached else ""}


@register("colour_rule")
class ColourRuleTables(CentreOutTables):
    """The colour rule with unsignaled reversals (helpers/rule_schedule.py): the choice, plus the rule."""
    paradigm_param = "free_move.rail_axis"
    trial_columns = {
        "target": "the end the cue colour means (the correct end)",
        "chosen_end": "the end chosen, blank if none",
        "correct": "1 = the end the colour means, 0 = the other end, blank = no choice",
        "cue_colour": "the cue colour (red / blue)",
        "mapping": "the mapping in force this trial (red=<end>,blue=<end>)",
        "block": "block number (1 = before the first reversal)",
        "choices_in_block": "choices already made in this block, before this trial",
        "window_pct": "% correct over the criterion window, before this trial",
        "reversal": "1 = first trial after a reversal (the mapping just flipped, unsignaled)",
    }
    settings = ["free_move.rail_axis", "rule.red_end", "rule.window", "rule.criterion_pct", "rule.min_trials",
                "rule.max_repeats", "centre_out.free_reach_m", "reward_pulse.pulse_ms"]
    session_columns = {"n_choices": "trials ending in a choice",
                       "pct_correct": "correct choices over all choices [%]",
                       "n_reversals": "reversals reached",
                       "choices_to_criterion": "mean choices per completed block (to criterion)"}

    def paradigm(self, tr):
        return {"y": "rail", "frontal": "no rail"}.get(str(tr.param("free_move.rail_axis", "")), "")

    def trial_fields(self, tr):
        out = super().trial_fields(tr)
        rule = tr.meta.get("rule") or {}
        out.update({"cue_colour": tr.arg("cue_colour") or "",
                    "mapping": rule.get("mapping", ""), "block": rule.get("block", ""),
                    "choices_in_block": rule.get("choices_in_block", ""),
                    "window_pct": "" if rule.get("window_pct") is None else rule["window_pct"],
                    "reversal": 1 if tr.has("reversal") else 0})
        return out

    def session_fields(self, trials):
        chosen = [r for r in trials if r.get("correct") in ("0", "1")]
        ok = sum(r["correct"] == "1" for r in chosen)
        # A block is complete once a later block starts; its length is its choices.
        blocks: Dict[str, int] = {}
        for r in chosen:
            if r.get("block"):
                blocks[r["block"]] = blocks.get(r["block"], 0) + 1
        last = max((int(r["block"]) for r in trials if r.get("block")), default=0)
        done = [n for b, n in blocks.items() if int(b) < last]
        return {"n_choices": len(chosen),
                "pct_correct": round(100.0 * ok / len(chosen), 1) if chosen else "",
                "n_reversals": sum(r.get("reversal") == "1" for r in trials),
                "choices_to_criterion": round(sum(done) / len(done), 1) if done else ""}


@register("n_choice")
class NChoiceTables(TaskTables):
    """N-choice with depleting rewards (actions/n_choice.py, helpers/bandit_schedule.py)."""
    paradigm_param = "free_move.ray_layout"
    trial_columns = {
        "n_options": "how many directions there were to choose from",
        "choice": "the direction chosen (the rail whose end was reached), blank if none",
        "rewarded": "1 = the choice paid, 0 = it did not, blank = no choice",
        "p_chosen": "the chosen direction's reward probability, before the choice",
        "best": "the direction(s) with the highest probability before the choice (| between ties)",
        "chose_best": "1 = chose a best direction, 0 = not, blank = no choice",
        "p_values": "every direction's probability before the choice (direction=p; ...)",
    }
    settings = ["free_move.ray_layout", "free_move.ray_length_m", "n_choice.p_max", "n_choice.p_min",
                "n_choice.deplete", "n_choice.recover", "n_choice.start", "reward_pulse.pulse_ms"]
    session_columns = {"n_choices": "trials ending in a choice",
                       "reward_rate": "choices that paid over all choices [%]",
                       "pct_chose_best": "choices of a best direction [%]",
                       "pct_switch": "choices of a different direction from the previous choice [%]",
                       "choice_counts": "choices per direction (direction=n; ...)"}

    def trial_fields(self, tr):
        state = tr.meta.get("n_choice") or {}
        p = state.get("p") or {}
        best = state.get("best") or []
        chosen = tr.arg("choice") if tr.has("choice") else tr.arg("choice_unrewarded")
        return {"n_options": len(p) or "", "choice": chosen or "",
                "rewarded": 1 if tr.has("choice") else 0 if tr.has("choice_unrewarded") else "",
                "p_chosen": p.get(chosen, "") if chosen else "",
                "best": " | ".join(best), "chose_best": (1 if chosen in best else 0) if chosen else "",
                "p_values": "; ".join(f"{k}={v}" for k, v in p.items())}

    def session_fields(self, trials):
        chosen = [r for r in trials if r.get("choice")]
        if not chosen:
            return {"n_choices": 0}
        pct = lambda n: round(100.0 * n / len(chosen), 1)   # noqa: E731
        switches = sum(a["choice"] != b["choice"] for a, b in zip(chosen, chosen[1:]))
        counts: Dict[str, int] = {}
        for r in chosen:
            counts[r["choice"]] = counts.get(r["choice"], 0) + 1
        return {"n_choices": len(chosen), "reward_rate": pct(sum(r["rewarded"] == "1" for r in chosen)),
                "pct_chose_best": pct(sum(r["chose_best"] == "1" for r in chosen)),
                "pct_switch": round(100.0 * switches / (len(chosen) - 1), 1) if len(chosen) > 1 else "",
                "choice_counts": "; ".join(f"{k}={v}" for k, v in sorted(counts.items()))}


@register("move_free")
class FreeReachTables(TaskTables):
    """Cued Reaches, free (actions/free_reach.py, helpers/free_reach.py): the reach, its cue, its perturbation."""
    paradigm_param = "free_reach.cue"
    trial_columns = {
        "target": "the cued direction (right / left / down / up), or any with no cue",
        "perturbation": "the trial's planned perturbation: jump, bump, or blank for a standard trial",
        "perturb_angle_deg": "its direction from the cued direction [deg]: 90 = counter-clockwise as he sees it, 270 = clockwise",
        "perturb_m": "its size [m]",
        "perturbed": "1 = the perturbation happened, 0 = planned but not delivered (a jump after he had gripped), blank = none planned",
        "cue_delay_s": "how long the cue showed before the go [s]",
        "grip_s": "the grip (force or first movement), from the go cue [s]: the reaction time",
        "perturb_s": "the jump or bump onset, from the go cue [s]",
        "crossing_deg": "the direction the reach ended in [deg]: 0 = right, 90 = up",
        "error_deg": "how far that was from the cued direction [deg], + = counter-clockwise; blank with no cue",
        "correct": "1 = a reach to the target (rewarded), 0 = outside it, blank = no reach",
        "block": "the schedule's block (a new one at every change of cue, perturbation or settings)",
        "depth_rule": "the bump's depth rule: against / with his depth movement, toward / away (fixed); blank = none",
        "depth_dir": "the bump's depth direction as delivered: toward / away (from the monkey)",
        "force_n": "the bump's force pulse as delivered, base frame x (depth, + toward him), y, z [N]",
        "depth_force_n": "the bump's depth force as delivered [N] (less than set if the box was short of room)",
        "depth_m": "how far that depth force moves the apple if he does not resist it [m]",
        "depth_basis": "what set it: velocity / displacement (his depth movement), random (he was not moving in depth), fixed",
        "depth_speed_mps": "his depth velocity at the bump's onset [m/s], + toward himself",
    }
    settings = ["free_reach.cue", "perturb.kind", "free_reach.directions", "free_reach.distance_m", "free_reach.cone_deg", "perturb.probability",
                "perturb.jump_m", "perturb.bump_force_n", "perturb.bump_sec", "perturb.bump_at_m", "perturb.bump_depth_force_n",
                "perturb.bump_depth_rules", "response_timeout_sec", "reward_pulse.pulse_ms", "free_move.rail_axis"]
    session_columns = {"n_reaches": "trials ending in a reach",
                       "pct_correct": "reaches to the target over all reaches [%]",
                       "pct_correct_standard": "the same, unperturbed trials [%]",
                       "pct_correct_perturbed": "the same, trials with a jump or bump [%]",
                       "pct_correct_depth_against": "the same, bumps against his depth movement [%]",
                       "pct_correct_depth_with": "the same, bumps with his depth movement [%]",
                       "median_grip_s": "median grip time from the go cue [s]"}

    def trial_fields(self, tr):
        plan = tr.meta.get("free_reach") or {}
        res = tr.meta.get("free_reach_result") or {}
        go = tr.t("cue_go")
        since = lambda tok: _num(tr.t(tok) - go, 3) if go is not None and tr.has(tok) else ""   # noqa: E731
        kind = plan.get("perturb") or ""
        reached = tr.arg("reach") if tr.has("reach") else tr.arg("reach_wrong")
        return {"target": plan.get("direction") or ("any" if plan else ""),
                "perturbation": kind,
                "perturb_angle_deg": "" if plan.get("angle_deg") is None else plan["angle_deg"],
                "perturb_m": plan.get("size_m", "") if kind else "",
                "perturbed": (1 if tr.has(kind) else 0) if kind else "",
                "cue_delay_s": plan.get("cue_delay_sec", ""),
                "grip_s": since("grip"), "perturb_s": since(kind) if kind else "",
                "crossing_deg": "" if reached is None else reached,
                "error_deg": "" if res.get("error_deg") is None else res["error_deg"],
                "correct": 1 if tr.has("reach") else 0 if tr.has("reach_wrong") else "",
                "block": plan.get("block", ""),
                "depth_rule": plan.get("depth_rule") or "",
                **{k: ("" if res.get(k) is None else res[k]) for k in ("depth_dir", "depth_m", "depth_basis",
                                                                     "depth_speed_mps")}}

    def session_fields(self, trials):
        reached = [r for r in trials if r.get("correct") in ("0", "1")]
        pct = lambda rows: (round(100.0 * sum(r["correct"] == "1" for r in rows) / len(rows), 1)   # noqa: E731
                            if rows else "")
        grips = sorted(float(r["grip_s"]) for r in trials if r.get("grip_s") not in ("", None))
        return {"n_reaches": len(reached), "pct_correct": pct(reached),
                "pct_correct_standard": pct([r for r in reached if r.get("perturbed") != "1"]),
                "pct_correct_perturbed": pct([r for r in reached if r.get("perturbed") == "1"]),
                "pct_correct_depth_against": pct([r for r in reached if r.get("perturbed") == "1"
                                                  and r.get("depth_rule") == "against"]),
                "pct_correct_depth_with": pct([r for r in reached if r.get("perturbed") == "1"
                                               and r.get("depth_rule") == "with"]),
                "median_grip_s": (round((grips[(len(grips) - 1) // 2] + grips[len(grips) // 2]) / 2, 3)
                                  if grips else "")}


@register("chained_reach")
class ChainReachTables(TaskTables):
    """Chained Reaches (actions/chain_reach.py, helpers/chain_reach.py): two cued legs at a right angle."""
    paradigm_param = "chain.mode"
    trial_columns = {
        "target": "the trial's pair, first-second (e.g. up-right)",
        "first": "the first leg's cued direction",
        "second": "the second leg's cued direction, a quarter turn from the first",
        "corner": "1 = leg 1 done and the second cue lit, 0 = not reached, blank = the trial never got past the go cue",
        "went": "where the trial ended: the second direction at the goal, else the wrong arm or the direction a free leg went",
        "correct": "1 = the goal (rewarded), 0 = a wrong arm (felt T, one choice) or a leg outside its cone (free), blank = no outcome",
        "wrong_ends": "felt T, can correct: times the other arm's end was reached before the goal",
        "other_arm_entered": "felt T: times the arm went into the other arm of the T after the corner",
        "corner_s": "the corner (the second cue), from the go cue [s]",
        "end_s": "the outcome, from the go cue [s]",
        "first_error_deg": "free: how far leg 1 ended from its cued direction [deg], + = counter-clockwise",
        "second_error_deg": "free: the same for leg 2 [deg]",
        "block": "the schedule's block (every allowed pair once per block)",
    }
    settings = ["chain.mode", "chain.first", "chain.leg_m", "chain.corner_radius_m", "chain.end_tol_m", "chain.cone_deg",
                "response_timeout_sec", "reward_pulse.pulse_ms"]
    session_columns = {"n_chains": "trials with an outcome (the goal, a wrong arm or a wrong leg)",
                       "pct_correct": "goals over those [%]",
                       "pct_corner": "trials that reached the corner over trials past the go cue [%]",
                       "pct_clean": "felt T, can correct: goals with no wrong end first, over goals [%]",
                       "median_end_s": "median time from the go cue to the goal [s]"}

    def trial_fields(self, tr):
        plan = tr.meta.get("chain") or {}
        res = tr.meta.get("chain_result") or {}
        val = lambda k: "" if res.get(k) is None else res[k]   # noqa: E731
        went = tr.arg("reach") if tr.has("reach") else tr.arg("reach_wrong") if tr.has("reach_wrong") else None
        return {"target": f"{plan['first']}-{plan['second']}" if plan.get("first") else "",
                "first": plan.get("first", ""), "second": plan.get("second", ""),
                # blank unless the trial got past the go cue (a failed go cue, Stop or Pause before it, an early touch)
                "corner": (1 if tr.has("corner") else 0) if plan and tr.has("armed") else "",
                "went": "" if went is None else went,
                "correct": 1 if tr.has("reach") else 0 if tr.has("reach_wrong") else "",
                "wrong_ends": val("wrong_ends"), "other_arm_entered": val("other_arm_entered"),
                "corner_s": val("t_corner_s"), "end_s": val("t_end_s"),
                "first_error_deg": val("first_error_deg"), "second_error_deg": val("second_error_deg"),
                "block": plan.get("block", "")}

    def session_fields(self, trials):
        done = [r for r in trials if r.get("correct") in ("0", "1")]
        started = [r for r in trials if r.get("corner") in ("0", "1")]
        goals = [r for r in done if r["correct"] == "1"]
        pct = lambda n, d: round(100.0 * n / d, 1) if d else ""   # noqa: E731
        times = sorted(float(r["end_s"]) for r in goals if r.get("end_s") not in ("", None))
        # Only Felt T, can correct, offers a wrong end: the other tabs (switched live) always record 0.
        retry = [r for r in goals if r.get("paradigm") == "felt_t_retry" and r.get("wrong_ends") not in ("", None)]
        return {"n_chains": len(done), "pct_correct": pct(len(goals), len(done)),
                "pct_corner": pct(sum(r["corner"] == "1" for r in started), len(started)),
                "pct_clean": pct(sum(str(r["wrong_ends"]) == "0" for r in retry), len(retry)) if retry else "",
                "median_end_s": (round((times[(len(times) - 1) // 2] + times[len(times) // 2]) / 2, 3) if times else "")}


@register("forage")
class ForageTables(TaskTables):
    """Foraging (actions/forage.py, helpers/forage.py): the search, zone by zone."""
    paradigm_param = "free_move.rail_axis"
    trial_columns = {
        "space": "plane (the plane facing him) or 3-D",
        "arena": "the arena's shape",
        "seed": "the environment's seed (the same all session)",
        "n_zones": "zones in the environment",
        "n_found": "zones found this trial, paid or not (with rewards off none pays)",
        "all_found": "1 = every zone found, 0 = not, blank = a probe or no search",
        "found_order": "the zones in the order found (their index)",
        "t_first_s": "the first zone's reward, from the go cue [s]",
        "t_all_s": "the last zone's reward when all were found, from the go cue [s]",
        "revisits": "entries into a zone already emptied this trial (working-memory errors)",
        "path_m": "the hand's path length during the search [m] (in the plane, or in 3-D)",
        "warm_factor": "the warm radius this trial, as a multiple of the zone radius",
        "warm_brightness": "the warm-zone cue's brightness this trial (0 = off)",
        "warm_on_s": "time the warm-zone cue was lit [s]",
        "probe": "1 = a probe trial (no cue, no rewards)",
        "dwell_s": "the dwell a zone needed to pay [s]",
    }
    settings = ["free_move.rail_axis", "free_move.box.shape", "forage.seed", "forage.n_zones", "forage.zone_radius_m",
                "forage.dwell_sec", "warm.mode", "warm.shrink_trials", "warm.fade_trials", "probe.probability",
                "forage.time_limit_sec", "reward_pulse.pulse_ms"]
    session_columns = {"n_searches": "trials with a search (not probes, not aborted)",
                       "pct_all_found": "searches that found every zone [%]",
                       "t_all_first3_s": "median time to find all, first 3 such trials [s]",
                       "t_all_last3_s": "median time to find all, last 3 such trials [s]",
                       "seed": "the environment's seed"}

    def paradigm(self, tr):
        return {"frontal": "plane", "none": "3-D"}.get(str(tr.param("free_move.rail_axis", "")), "")

    def trial_fields(self, tr):
        plan = tr.meta.get("forage") or {}
        res = tr.meta.get("forage_result") or {}
        times = [t for t in (res.get("t_zone_s") or []) if t is not None]
        probe = bool(plan.get("probe"))
        n_zones = len(plan.get("zones") or []) or res.get("n_zones", "")
        searched = bool(res) and not probe
        return {"space": {"frontal": "plane", "none": "3-D"}.get(plan.get("space"), ""), "arena": plan.get("shape", ""),
                "seed": plan.get("seed", ""), "n_zones": n_zones, "n_found": res.get("n_found", ""),
                "all_found": (1 if tr.has("forage_done") else 0) if searched else "",
                "found_order": " ".join(str(i) for i in res.get("found") or []),
                "t_first_s": times[0] if times else "", "t_all_s": times[-1] if tr.has("forage_done") and times else "",
                "revisits": res.get("revisits", ""), "path_m": res.get("path_m", ""),
                "warm_factor": plan.get("warm_factor", ""), "warm_brightness": plan.get("warm_brightness", ""),
                "warm_on_s": res.get("warm_on_s", ""), "probe": 1 if probe else 0 if plan else "",
                "dwell_s": plan.get("dwell_sec", "")}

    def session_fields(self, trials):
        searched = [r for r in trials if r.get("all_found") in ("0", "1")]
        done = [float(r["t_all_s"]) for r in searched if r.get("t_all_s") not in ("", None)]

        def med(xs):
            xs = sorted(xs)
            return round((xs[(len(xs) - 1) // 2] + xs[len(xs) // 2]) / 2, 2) if xs else ""
        return {"n_searches": len(searched),
                "pct_all_found": round(100.0 * sum(r["all_found"] == "1" for r in searched) / len(searched), 1)
                                 if searched else "",
                "t_all_first3_s": med(done[:3]), "t_all_last3_s": med(done[-3:]),
                "seed": next((r.get("seed") for r in trials if r.get("seed")), "")}


@register("maze_gen")
class MazeTables(TaskTables):
    """The generated maze (actions/maze_monitor.py, helpers/maze_gen.py): the route to the goal, the dead ends
    entered. Within-day learning shows as falling t_goal_s, dead ends and path_m over the session's trials."""
    trial_columns = {
        "seed": "the maze's seed (the same all session unless changed)",
        "turns": "turns on the route",
        "forks": "dead ends off the route",
        "corner_radius_m": "the corners' radius (0 = sharp) [m]",
        "route_len_m": "the route's length, start to goal [m]",
        "goal": "1 = reached the goal (rewarded), 0 = not (time-out), blank = no search (early touch, abort)",
        "t_goal_s": "the goal, from the go cue [s]",
        "n_dead_ends": "dead ends entered this trial (wrong turns)",
        "dead_ends": "the dead ends entered, in order (their number)",
        "path_m": "the hand's path length in the maze [m]",
        "farthest_route_m": "the farthest point reached along the route [m] (progress on a time-out)",
    }
    settings = ["maze.seed", "maze.turns", "maze.forks", "maze.corner_radius_m", "maze.cell_m", "response_timeout_sec",
                "free_move.damping_ns_per_m", "reward_pulse.pulse_ms"]
    session_columns = {"n_searches": "trials with a search (not early touches or aborts)",
                       "pct_goal": "searches that reached the goal [%]",
                       "t_goal_first3_s": "median time to the goal, first 3 such trials [s]",
                       "t_goal_last3_s": "median time to the goal, last 3 such trials [s]",
                       "dead_ends_first3": "mean dead ends entered, first 3 searches",
                       "dead_ends_last3": "mean dead ends entered, last 3 searches",
                       "seed": "the maze's seed (first trial)"}

    def trial_fields(self, tr):
        lay = tr.meta.get("maze") or {}
        res = tr.meta.get("maze_result") or {}
        s = lay.get("settings") or {}
        entered = res.get("branches_entered") or []
        return {"seed": lay.get("seed", ""), "turns": s.get("turns", ""), "forks": len(lay.get("branches") or [])
                if lay else "", "corner_radius_m": s.get("corner_radius_m", ""), "route_len_m": lay.get("route_len_m", ""),
                "goal": (1 if tr.has("goal") else 0) if res else "",
                "t_goal_s": "" if res.get("t_goal_s") is None else res["t_goal_s"],
                "n_dead_ends": len(entered) if res else "", "dead_ends": " ".join(str(k) for k in entered),
                "path_m": res.get("path_m", ""), "farthest_route_m": res.get("farthest_route_m", "")}

    def session_fields(self, trials):
        searched = [r for r in trials if r.get("goal") in ("0", "1")]
        done = [float(r["t_goal_s"]) for r in searched if r.get("t_goal_s") not in ("", None)]
        dead = [float(r["n_dead_ends"]) for r in searched if r.get("n_dead_ends") not in ("", None)]

        def med(xs):
            xs = sorted(xs)
            return round((xs[(len(xs) - 1) // 2] + xs[len(xs) // 2]) / 2, 2) if xs else ""

        def mean(xs):
            return round(sum(xs) / len(xs), 2) if xs else ""
        return {"n_searches": len(searched),
                "pct_goal": round(100.0 * sum(r["goal"] == "1" for r in searched) / len(searched), 1) if searched else "",
                "t_goal_first3_s": med(done[:3]), "t_goal_last3_s": med(done[-3:]),
                "dead_ends_first3": mean(dead[:3]), "dead_ends_last3": mean(dead[-3:]),
                "seed": next((r.get("seed") for r in trials if r.get("seed") not in ("", None)), "")}


@register("free_move", "reach_map")
class LongMoveTables(TaskTables):
    """Free Move, with the Long moves reward (actions/long_move.py), and the Reach Map (its New best reward
    too): one row per movement."""
    paradigm_param = "long_move.reward"
    trial_columns = {
        "min_m": "shortest rewarded movement in force [m] (Long moves)",
        "n_movements": "movements (rest to rest, each at least confirm_m)",
        "n_long_moves": "movements rewarded (Long moves or New best)",
        "n_new_best": "of them, Reach Map New-best rewards",
        "mean_length_m": "mean movement length [m]",
        "max_length_m": "longest movement [m]",
    }
    settings = ["long_move.reward", "long_move.min_m", "long_move.min_straightness", "long_move.min_gap_sec",
                "session_sec", "free_move.damping_ns_per_m", "reward_pulse.pulse_ms"]
    unit_tables = {"movements": {
        "movement": "movement number in the trial",
        "t_confirmed": "when it had gone confirm_m (event move_start) [Unix s]",
        "t_end": "when it ended (event move_end) [Unix s]",
        "length_m": "straight-line distance, where it started to where it ended [m]",
        "straightness": "length over the path travelled (1 = straight)",
        "duration_s": "speed onset to end [s]",
        "peak_speed_mps": "peak speed [m/s]",
        "rewarded": "1 = earned the reward (event long_move, or new_best in the Reach Map)",
        "reach_m": "Reach Map, New best: how far from the start it got, in its direction [m] (rewarded ones only)",
        "direction_deg": "Reach Map, New best: its direction, 0 = right, 90 = up [deg] (rewarded ones only)",
    }}
    session_columns = {"n_movements": "movements in the run", "n_long_moves": "rewarded movements"}

    def _movements(self, tr):
        out, starts = [], [t for t, _ in tr.all("move_start")]
        evs = tr.events
        for i, (t, tok, arg) in enumerate(evs):
            if tok != "move_end":
                continue
            kv = _split_kv(arg)
            nxt = evs[i + 1][1] if i + 1 < len(evs) else ""
            best = _split_kv(evs[i + 1][2]) if nxt == "new_best" else {}
            t_conf = max((s for s in starts if s <= t), default=None)
            out.append({"movement": len(out) + 1, "t_confirmed": _num(t_conf, 3), "t_end": _num(t, 3),
                        "length_m": kv.get("length", ""), "straightness": kv.get("straightness", ""),
                        "duration_s": kv.get("duration", ""), "peak_speed_mps": kv.get("peak_speed", ""),
                        "rewarded": 1 if nxt in ("long_move", "new_best") else 0,
                        "reach_m": best.get("reach", ""), "direction_deg": best.get("deg", "")})
        return out

    def trial_fields(self, tr):
        mv = self._movements(tr)
        lengths = [float(m["length_m"]) for m in mv if m["length_m"] != ""]
        return {"min_m": tr.param("long_move.min_m", "") if tr.param("long_move.reward") == "each_move" else "",
                "n_new_best": sum(1 for m in mv if m["reach_m"] != ""),
                "n_movements": len(mv), "n_long_moves": sum(m["rewarded"] for m in mv),
                "mean_length_m": round(sum(lengths) / len(lengths), 4) if lengths else "",
                "max_length_m": max(lengths) if lengths else ""}

    def units(self, tr):
        return {"movements": self._movements(tr)}

    def session_fields(self, trials):
        return {"n_movements": sum(int(r.get("n_movements") or 0) for r in trials),
                "n_long_moves": sum(int(r.get("n_long_moves") or 0) for r in trials)}

"""Which run folder belongs to which launch: the Start id, written into the folder by the recorder.

The dashboard gives every Start an id and launches with `start_id:=<id>`. TrialRecorder creates the run
folder and, before anything else goes in it, writes `run_launch.json`:

    {"start_id": "3f2a9c0d1e7b", "subject": "M1", "experiment": "free_move",
     "session_id": "20261203_091500", "started": "2026-12-03T09:15:00"}

The dashboard finds its run by that id (find), never by "the newest folder for this monkey and task": a
recording copied or touched after the launch, an older run of the same monkey and task, a launch that
failed before its recorder started, or another launch in the same second can then never be taken for it.
A launch from a terminal has no id (start_id null); older recordings have no file. Neither is ever
matched to a dashboard Start.

Between runs, the newest run of a task is the one that STARTED last (the date and time in the folder
name: latest), not the one modified last, so copying an older recording does not make it the newest.

No ROS here: the recorder and the dashboard both import it.
"""
from __future__ import annotations

import datetime as dt
import json
import os
import re
import uuid
from pathlib import Path
from typing import Iterable, List, Optional

from sinthlab_bringup.helpers import outcome_tables

FILE = "run_launch.json"
START_ID = re.compile(r"^[0-9a-f]{12}$")
_STARTED = re.compile(r"([0-9]{8})_.+_([0-9]{6})(?:-([0-9]+))?")


def launch_text(value: object) -> Optional[str]:
    """A launch argument the recorder keeps as text (the subject), or None when empty. The launch passes
    it typed as a string, so it arrives exactly as typed ("001", "0", "False", "null"). A value that
    arrives as a bool or a number (an older launch file, which let ROS read it as YAML) is kept as its
    text rather than dropped: False is "False", not "no subject"."""
    if value is None:
        return None
    if isinstance(value, bool):
        return str(value)
    return str(value).strip() or None


def new_start_id() -> str:
    """A Start's id: 12 hex characters, unique across dashboard restarts."""
    return uuid.uuid4().hex[:12]


def check_start_id(value: object) -> Optional[str]:
    """The id as launched, or None when there is none (a terminal launch). Anything else is refused,
    so a malformed id can never match a folder."""
    s = str(value or "").strip()
    if not s:
        return None
    if not START_ID.match(s):
        raise ValueError(f"start_id must be 12 lowercase hex characters, got {s!r}")
    return s


def write(folder: Path, start_id: Optional[str], subject: Optional[str], experiment: str,
          session_id: str, started: dt.datetime) -> Path:
    """Write the folder's run_launch.json in one step (a reader never sees half of it)."""
    folder = Path(folder)
    path = folder / FILE
    tmp = folder / f".{FILE}.tmp"
    tmp.write_text(json.dumps({"start_id": start_id, "subject": subject, "experiment": experiment,
                               "session_id": session_id, "started": started.isoformat(timespec="seconds")},
                              indent=1))
    os.replace(tmp, path)
    return path


def read(folder: Path) -> Optional[dict]:
    """The folder's run_launch.json, or None (no file, unreadable, or not an object)."""
    try:
        data = json.loads((Path(folder) / FILE).read_text())
    except (OSError, ValueError):
        return None
    return data if isinstance(data, dict) else None


def matches(folder: Path, start_id: str, experiment: str, subject: Optional[str]) -> bool:
    """Is this the folder of that Start: its name for this task and subject, and its file for this id?"""
    if not start_id or not outcome_tables.is_run_folder(Path(folder), experiment, subject):
        return False
    data = read(folder)
    return bool(data and data.get("start_id") == start_id and data.get("experiment") == experiment
                and (subject is None or data.get("subject") == subject))


def find(parent: Path, start_id: str, experiment: str, subject: Optional[str],
         since: Optional[float] = None) -> List[Path]:
    """Every run folder of this Start (one, normally; none until its recorder has started). `since`, a
    time.time(), skips folders last modified before the launch: the launch's own folder was created after
    it, so this only saves reading the files of older runs."""
    out = []
    for folder in outcome_tables.run_folders(Path(parent), experiment, subject):
        try:
            if since is not None and folder.stat().st_mtime < since - 1.0:
                continue
        except OSError:
            continue
        if matches(folder, start_id, experiment, subject):
            out.append(folder)
    return out


def started_key(folder: Path) -> tuple:
    """When a run started, from its folder name (YYYYMMDD_subject_task_HHMMSS[-NN]): to sort runs by."""
    m = _STARTED.fullmatch(Path(folder).name)
    return (m[1], m[2], int(m[3] or 1), Path(folder).name) if m else ("", "", 0, Path(folder).name)


def latest(folders: Iterable[Path]) -> Optional[Path]:
    """The run that started last (not the one modified last)."""
    folders = list(folders)
    return max(folders, key=started_key) if folders else None

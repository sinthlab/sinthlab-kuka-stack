#!/usr/bin/env python3
"""Build the behavioural outcome tables from the recorded sidecars.

    python3 analysis/outcome_tables.py                          # every run in the data folder
    python3 analysis/outcome_tables.py <run folder> [...]       # these runs
    python3 analysis/outcome_tables.py --data-dir /path/to/analysis

For each run folder (YYYYMMDD_subject_task_HHMMSS/, or an older expt_* folder with sidecars) it rewrites
trials.csv (one row per trial), any task's extra tables, and tables.md (what each column means); then it adds
or replaces each run's row in sessions.csv (one row per run, in the data folder).

A run whose sidecars cannot stand in for its tables in full (a copy still under way, a damaged sidecar, a
trial in trials.csv with no readable sidecar), or whose folder cannot be written, is not rebuilt: its tables
stay as they were, the reason is printed, the other runs go ahead, and the exit status is 1. A sidecar that
cannot be read and whose trial is in no table (the last trial of a run stopped mid-write) is left out and noted.

The recorder writes these live as each trial ends, and the dashboard adds the sessions.csv row when a run
ends. This rebuilds them: for runs recorded before the tables existed, runs started from a terminal,
or after a task's columns change. The tables are views of the sidecars (*.meta.json), which stay the
record; see sinthlab_bringup/helpers/outcome_tables.py for the columns and for how a task adds its own.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "sinthlab_bringup"))
from sinthlab_bringup.helpers import outcome_tables as ot  # noqa: E402


def _listed(names) -> str:
    return ", ".join(names[:3]) + (" ..." if len(names) > 3 else "")


def rebuild(run: Path, sessions: Path) -> str:
    """Rebuild one run's tables and its sessions.csv row; what happened, for the report."""
    n = ot.rebuild_run(run)
    notes = []
    orphans = ot.orphan_recordings(run)
    if orphans:
        notes.append(f"{len(orphans)} trajectory CSV(s) without a sidecar are not in the tables: {_listed(orphans)}")
    unreadable = ot.unreadable_sidecars(run)
    if unreadable:
        notes.append(f"{len(unreadable)} sidecar(s) that cannot be read are not in the tables (a trial cut off "
                     f"by Stop?): {_listed(unreadable)}")
    note = "".join(f" ({x})" for x in notes)
    if not n:
        return f"no trials{note}"
    row = ot.update_sessions(run, sessions)
    return (f"{n} trials -> trials.csv"
            + (f"; {row['n_completed']} completed, {row['n_rewards']} rewards" if row else "") + note)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument("runs", nargs="*", help="run folders (default: every recording folder in the data folder)")
    ap.add_argument("--data-dir", default=None,
                    help=f"the data folder (default: ${ot.DATA_DIR_ENV}, else this workspace's: README §7, \"The data folder\")")
    args = ap.parse_args(argv)
    data = Path(args.data_dir).expanduser() if args.data_dir else ot.data_dir()
    if args.runs:
        runs = list(dict.fromkeys(Path(r).expanduser().resolve() for r in args.runs))   # each folder once
    else:
        runs = sorted(ot.recording_folders(data))
    if not runs:
        print(f"No run folders in {data}.")
        return 1
    sessions = data / ot.SESSIONS_CSV
    refused = 0
    for run in runs:
        try:
            print(f"  {run.name}: {rebuild(run, sessions)}")
        except ot.RebuildRefused as exc:
            refused += 1
            print(f"  {run.name}: NOT rebuilt, its tables are as they were: {exc}")
        except OSError as exc:       # e.g. a read-only copy: report it and go on with the other runs
            refused += 1
            print(f"  {run.name}: NOT rebuilt ({exc.__class__.__name__}: {exc})")
    print(f"sessions.csv: {sessions}")
    if refused:
        print(f"{refused} run(s) not rebuilt: wait for a copy to finish, or fix or move the files named, "
              f"then run this again.")
    return 1 if refused else 0


if __name__ == "__main__":
    sys.exit(main())

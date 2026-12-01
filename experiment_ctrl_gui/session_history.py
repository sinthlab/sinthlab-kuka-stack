"""Read session history from the index and recording folders copied into the data directory."""
from pathlib import Path
from threading import Lock

from sinthlab_bringup.helpers import outcome_tables as ot


def _sidecar_signature(folder: Path) -> tuple:
    # An Explorer copy can create a file before it finishes writing it.
    files = []
    for path in sorted(folder.glob("*.meta.json")):
        stat = path.stat()
        files.append((path.name, stat.st_size, stat.st_mtime_ns, stat.st_ctime_ns))
    return tuple(files)


class SessionHistory:
    def __init__(self, data_dir: Path) -> None:
        self._data_dir = data_dir
        self._lock = Lock()
        self._copied: dict[Path, tuple[tuple, dict | None]] = {}

    def read(self, *, discover: bool) -> list:
        """Return indexed and discovered sessions, oldest first, with one row per folder."""
        with self._lock:
            rows = {row["run"]: row for row in ot.read_sessions(self._data_dir / ot.SESSIONS_CSV) if row.get("run")}
            if discover:
                self._scan(rows)
            for folder, (_, row) in self._copied.items():
                if row is not None:
                    rows.setdefault(folder.name, row)
            return sorted(rows.values(), key=ot.session_order)

    def _scan(self, indexed: dict) -> None:
        # Only immediate children are recordings. Archived subfolders stay out of the history.
        folders = ot.run_folders(self._data_dir)
        folders.extend(p for p in self._data_dir.glob("expt_*") if p.is_dir())
        copied = {}
        for folder in folders:
            if folder.name in indexed:
                continue
            try:
                sig = _sidecar_signature(folder)
                previous = self._copied.get(folder)
                if previous and sig == previous[0]:
                    copied[folder] = previous
                else:
                    row = ot.recorded_session_row(folder) if sig else None
                    copied[folder] = (sig, row)
            except (OSError, TypeError, ValueError, KeyError, AttributeError, OverflowError):
                # The folder may be mid-copy or contain a damaged sidecar. Other sessions remain readable.
                continue
        self._copied = copied

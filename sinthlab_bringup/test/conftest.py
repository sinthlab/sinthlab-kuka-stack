"""Shared test set-up: the import paths, the ROS stand-ins (testkit.py, imported here so they are in place before
any test module), the fake dashboards several test files use (dash: an App ready to post to; dashboard: a factory
for one, to restart it), and the fixture below.

Start refuses a free-move task with no saved tare calibration (experiment_ctrl_gui/tare.py, the default
tare_calibration.source saved). The dashboard tests that press Start are about other things, so by default
the check passes; a test about it is marked `tare_check` and gets the real one (test_tare_store.py).
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
for p in (ROOT / "sinthlab_bringup", ROOT / "experiment_ctrl_gui", ROOT / "analysis", Path(__file__).parent):
    if str(p) not in sys.path:
        sys.path.insert(0, str(p))

import testkit  # noqa: E402,F401  (the ROS stand-ins)
from test_launch_identity import dash  # noqa: E402,F401  (fixtures)
from test_live_edits import dashboard  # noqa: E402,F401


def pytest_configure(config):
    config.addinivalue_line("markers", "tare_check: run Start's real saved-tare-calibration check")


@pytest.fixture(autouse=True)
def _no_tare_start_check(request, monkeypatch):
    if request.node.get_closest_marker("tare_check"):
        yield
        return
    try:
        import tare
    except Exception:          # a test without the dashboard on its path
        yield
        return
    monkeypatch.setattr(tare, "start_problem", lambda *a, **k: None)
    yield

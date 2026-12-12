"""The words the dashboard shows for a trial (experiment_ctrl_gui/trial_text.py, GET /api/trial_text) against the task
declarations and run_stats, and the dashboard's shared scripts (static/common.js).

    python3 -m pytest sinthlab_bringup/test
"""
import re
from pathlib import Path

import trial_text as tt

from sinthlab_bringup.helpers import outcome_tables as ot
from sinthlab_bringup.helpers import run_stats as rs
from sinthlab_bringup.helpers import tasks
from sinthlab_bringup.helpers.tasks.base import COMMON_OUTCOMES

STATIC = Path(__file__).resolve().parents[2] / "experiment_ctrl_gui" / "static"


def test_every_step_a_task_marks_has_a_label():
    for t in tasks.TASKS:
        missing = [s for s in t.trial_steps if s not in tt.STEP_LABEL]
        assert not missing, (t.key, missing)
    assert set(tt.STEP_OF.values()) <= set(tt.STEP_LABEL)


def test_every_outcome_has_a_class_in_the_legend():
    served = tt.served()
    every = set(ot.OUTCOMES) | set(COMMON_OUTCOMES) | {o for t in tasks.TASKS for o in t.outcomes}
    for o in every:
        assert tt.outcome_class(o) in tt.OUTCOME_LABEL, o
        assert o in served["outcome_class"], o
    assert set(tt.OUTCOME_HINT) == set(tt.OUTCOME_LABEL)


def test_the_outcome_classes_follow_run_stats():
    for o in ot.OUTCOMES:
        c = tt.outcome_class(o)
        assert (c == "stop") == (o in rs.OPERATOR), o
        assert (c == "abort") == (o in rs.ABORTED), o
        if c in ("success", "unrewarded", "wrong"):
            assert o in rs.COMPLETE, o                 # a response, right or wrong
        if o in rs.NO_RESPONSE:
            assert c == "none", o


def test_a_smartpad_mismatch_is_not_called_a_safety_abort():
    """Review 2026-12-06, B11: the strip's legend said "Aborted (safety)" for every abort, a SmartPad mismatch too."""
    c = tt.outcome_class("smartpad_mismatch")
    assert "safety" not in tt.OUTCOME_LABEL[c].lower()
    assert "SmartPad" in tt.OUTCOME_HINT[c]


def test_phase_text_is_for_real_tasks():
    assert set(tt.PHASE_TEXT_BY_TASK) <= {t.key for t in tasks.TASKS}



def test_every_phase_text_starts_with_a_capital():
    """Review 2026-12-06, B11: the Reach Map's and Free Move's moves showed a lowercase "moving" as the phase."""
    texts = list(tt.PHASE_TEXT.values()) + [v for by in tt.PHASE_TEXT_BY_TASK.values() for v in by.values()]
    lower = [t for t in texts if t is not None and not t[0].isupper()]
    assert not lower, lower

def test_no_dashboard_script_keeps_its_own_copy():
    """The step labels, phase text and outcome classes come from the server; api, esc, toast and the request header
    are defined once, in common.js."""
    for js in STATIC.glob("*.js"):
        text = js.read_text()
        for table in ("STEP_LABEL", "PHASE_TEXT", "OUTCOME_CLASS", "OUTCOME_LABEL"):
            assert table not in text, (js.name, table)
        if js.name != "common.js":
            for own in (r"function api\(", r"function request\(", r"function toast\(", r"const esc =", r"const \$ =",
                        r"X-Experiment-Ctrl"):
                assert not re.search(own, text), (js.name, own)


def test_every_page_loads_common_js_first():
    for page in STATIC.glob("*.html"):
        scripts = re.findall(r'<script src="([^"]+)"></script>', page.read_text())
        own = [s for s in scripts if s not in ("live_view.js",)]
        if own:
            assert scripts[0] == "common.js", (page.name, scripts)


def test_the_dashboard_loads_every_script_once():
    scripts = re.findall(r'<script src="([^"]+)"></script>', (STATIC / "index.html").read_text())
    assert len(scripts) == len(set(scripts))
    for s in scripts:
        assert (STATIC / s).is_file(), s
    others = {s for p in STATIC.glob("*.html") for s in re.findall(r'<script src="([^"]+)"></script>', p.read_text())}
    unused = {js.name for js in STATIC.glob("*.js")} - others
    assert not unused, unused

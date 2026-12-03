"""The task pages (docs/tasks, experiment_ctrl_gui/task_docs.py): one page per dashboard card, the required
sections, the status line, and the generated settings reference.

    python3 -m pytest sinthlab_bringup/test
"""
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "sinthlab_bringup"))
sys.path.insert(0, str(ROOT / "experiment_ctrl_gui"))

task_docs = pytest.importorskip("task_docs")


def _page(status="Built. Tests only (2026-12-03).", sections=None):
    sections = task_docs.SECTIONS if sections is None else sections
    return f"# T\n\nsummary\n\n**Status:** {status}\n\n" + "".join(f"## {s}\n\nNone.\n\n" for s in sections)


def test_every_card_has_a_page_and_every_experiment_one_card():
    keys = [e.key for _, _, _, exps in task_docs.cards() for e in exps]
    assert sorted(keys) == sorted(e.key for e in task_docs.ex.EXPERIMENTS)
    slugs = [task_docs.slug(card) for card, *_ in task_docs.cards()]
    assert len(slugs) == len(set(slugs))


def test_a_complete_page_has_no_problems():
    assert task_docs.problems_in(_page()) == []


def test_missing_and_misordered_sections_and_bad_status_are_reported():
    assert "missing sections: Training" in task_docs.problems_in(
        _page(sections=[s for s in task_docs.SECTIONS if s != "Training"]))
    swapped = list(task_docs.SECTIONS)
    swapped[0], swapped[1] = swapped[1], swapped[0]
    assert any("out of order" in p for p in task_docs.problems_in(_page(sections=swapped)))
    assert any("status" in p for p in task_docs.problems_in(_page(status="Working on it")))
    assert task_docs.problems_in(_page(status="To confirm.")) == []


def test_replace_block_rewrites_only_between_its_markers():
    begin, end = task_docs._block("reference")
    text = f"before\n{begin}\nold\n{end}\nafter\n"
    assert task_docs.replace_block(text, "reference", "new\n") == f"before\n{begin}\nnew\n{end}\nafter\n"
    assert task_docs.replace_block("no markers here\n", "reference", "new\n") is None


def test_reference_marks_live_per_run_and_tab_only_settings():
    text = task_docs.reference([task_docs.ex.BY_KEY["colour_rule"]])
    assert "| Tabs | **Rail** · No rail" in text
    assert "`rule.criterion_pct` | `80.0` | 50 – 100 | Live |" in text
    assert "*Only in: No rail.*" in text                       # centre_out.free_reach_m
    assert "`centre_out.target`" not in text.split("All live settings")[1]   # hidden: fixed by the task


def test_the_pages_in_the_repo_are_current():
    assert task_docs.main(["--check"]) == 0

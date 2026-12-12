"""The task pages (docs/tasks, experiment_ctrl_gui/task_docs.py): one page per dashboard card, the required
sections, the status line, and the generated settings reference.

    python3 -m pytest sinthlab_bringup/test
"""

import pytest


# Imported directly, not with importorskip: CI runs task_docs.py --check, so an import error must fail here too.
import task_docs


def _page(status="Built. Tests only (2026-12-03).", sections=None):
    sections = task_docs.SECTIONS if sections is None else sections
    return f"# T\n\nsummary\n\n**Status:** {status}\n\n" + "".join(f"## {s}\n\nNone.\n\n" for s in sections)


def test_every_card_has_a_page_and_every_experiment_one_card():
    keys = [e.key for _, _, _, exps in task_docs.cards() for e in exps]
    assert sorted(keys) == sorted(e.key for e in task_docs.ex.EXPERIMENTS)
    slugs = [task_docs.slug(card) for card, *_ in task_docs.cards()]
    assert len(slugs) == len(set(slugs))


def test_every_card_key_is_in_cards_and_no_lone_experiment_shares_a_card_name(monkeypatch):
    ex = task_docs.ex
    assert all(e.card in ex.CARDS for e in ex.EXPERIMENTS if e.card)
    lone = next(e for e in ex.EXPERIMENTS if not e.card)
    monkeypatch.setitem(ex.CARDS, lone.key, ("Clash", "A card named like a lone experiment."))
    with pytest.raises(ValueError):
        task_docs.cards()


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


def test_sections_in_fenced_code_do_not_count_and_duplicates_are_reported():
    fenced = _page(sections=[s for s in task_docs.SECTIONS if s != "Training"]) + "```\n## Training\n```\n"
    assert "missing sections: Training" in task_docs.problems_in(fenced)
    twice = _page(sections=list(task_docs.SECTIONS[:2]) + [task_docs.SECTIONS[1]] + list(task_docs.SECTIONS[2:]))
    assert task_docs.problems_in(twice) == ["duplicate sections: The trial"]


def test_the_status_line_does_not_run_into_the_next_line():
    assert task_docs.status_of("**Status:**\nBuilt.\n") == ""
    assert task_docs.status_of("**Status:** Built. Tests only.\n") == "Built. Tests only."


def test_empty_values_are_shown_as_empty():
    assert task_docs._val("") == "(empty)"
    assert task_docs._val([]) == "(empty)"
    assert task_docs._val(None) == "(empty)"
    assert task_docs._val(0) == "`0`"
    assert task_docs._val(False) == "`false`"


def test_live_changes_wait_for_the_next_session_in_pretraining_and_the_next_trial_elsewhere():
    free = task_docs.reference([task_docs.ex.BY_KEY["free_move"]])
    assert "switches from the next session" in free
    assert "applies from the next session" in free and "**Pause**" in free
    rule = task_docs.reference([task_docs.ex.BY_KEY["colour_rule"]])
    assert "apply from the next trial" in rule
    assert "session" not in task_docs.preamble([task_docs.ex.BY_KEY["colour_rule"]])


def test_replace_block_rewrites_only_between_its_markers():
    begin, end = task_docs._block("reference")
    text = f"before\n{begin}\nold\n{end}\nafter\n"
    assert task_docs.replace_block(text, "reference", "new\n") == f"before\n{begin}\nnew\n{end}\nafter\n"
    assert task_docs.replace_block("no markers here\n", "reference", "new\n") is None


def test_reference_marks_live_per_run_and_tab_only_settings():
    text = task_docs.reference([task_docs.ex.BY_KEY["colour_rule"]])
    assert "| Tabs | **Rail** · No rail" in text
    assert "; park elbow positive. Sent by the dashboard" in text
    assert "`rule.criterion_pct` | `80.0` | 50 – 100 | Live |" in text
    assert "*Only in: No rail.*" in text                       # centre_out.free_reach_m
    assert "`centre_out.target`" not in text.split("All live settings")[1]   # hidden: fixed by the task


def test_a_task_without_tabs_has_no_tabs_row():
    """N-Choice's number of choices is a Task setting (paradigm_tabs False): its page lists it there, not as tabs."""
    text = task_docs.reference([task_docs.ex.BY_KEY["n_choice"]])
    assert "| Tabs |" not in text
    assert "| Number of choices | `free_move.ray_layout` |" in text


def test_the_pages_in_the_repo_are_current():
    assert task_docs.main(["--check"]) == 0

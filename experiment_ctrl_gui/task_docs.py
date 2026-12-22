#!/usr/bin/env python3
"""The task pages in docs/tasks/: write their generated parts, or check that they are up to date.

    python3 experiment_ctrl_gui/task_docs.py           # rewrite every generated block; start missing pages
    python3 experiment_ctrl_gui/task_docs.py --check   # CI: exit 1 if a page is missing, stale or incomplete

One page per dashboard card (docs/tasks/<slug>.md). Each page has two kinds of content (docs/tasks/README.md):

  written    what the task is for, the trial, the outcomes, training, rig checks, the data. People write it.
  generated  the settings reference, between `<!-- BEGIN GENERATED: reference -->` and
             `<!-- END GENERATED: reference -->`: every setting with its default, range, description and
             whether it is live, read from the same places the dashboard reads them (the task YAML and its
             comments, live_params.py, experiments.py, profiles.py, outcome_tables.py). Never edit it by hand:
             change the YAML comment (in sinthlab_bringup/config_source/, then its build.py) or the code,
             then run this script.

The index of tasks in docs/tasks/README.md is generated the same way.
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path
from typing import Dict, List, Optional, Tuple

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import experiments as ex  # noqa: E402
import params as pm  # noqa: E402
import profiles  # noqa: E402
from sinthlab_bringup.helpers import outcome_tables as ot, run_stats  # noqa: E402

DOCS = ex.REPO / "docs" / "tasks"
INDEX = DOCS / "README.md"
TEMPLATE = DOCS / "TEMPLATE.md"
REL = "../.."                      # from docs/tasks/ to the repo root, for links

# The written sections every page has, in this order (docs/tasks/README.md says what goes in each).
SECTIONS = [
    "At a glance",
    "The trial",
    "Outcomes and reward",
    "Variants",
    "Settings to know",
    "Training",
    "Before the first session",
    "Running a session",
    "Data",
    "Code",
    "Open questions and history",
    "Settings reference",
]
# The page's status line, `**Status:** <word> ...`: the first word must be one of these.
STATUSES = ("Design", "Built", "Rig-checked", "In training", "In use", "Retired", "To confirm")
STUB = "<!-- stub -->"             # a page started from the template, its written sections not yet filled in

# Page file names, where the card key does not make a good one.


def _block(name: str) -> Tuple[str, str]:
    return (f"<!-- BEGIN GENERATED: {name} (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->",
            f"<!-- END GENERATED: {name} -->")


# ---------------------------------------------------------------- cards
def cards() -> List[Tuple[str, str, str, List[ex.Experiment]]]:
    """(card key, label, summary, experiments) in dashboard order: by group (GROUPS), then as listed."""
    out: Dict[str, Tuple[str, str, List[ex.Experiment]]] = {}
    for group, _ in ex.GROUPS:
        for e in ex.EXPERIMENTS:
            if e.group != group:
                continue
            if not e.card and e.key in ex.CARDS:
                raise ValueError(f"experiment {e.key!r} has no card but shares its key with a card in CARDS")
            key = e.card or e.key
            if key not in out:
                label, summary = card_info(e)
                out[key] = (label, summary, [])
            out[key][2].append(e)
    return [(k, label, summary, exps) for k, (label, summary, exps) in out.items()]


def card_info(e: ex.Experiment) -> Tuple[str, str]:
    """(label, summary) of the card this experiment is shown on: its CARDS entry, or its own for a lone card."""
    return ex.CARDS.get(e.card, (e.label, e.summary))


def unit(e: ex.Experiment) -> str:
    """What a live change waits for. A session task runs one session per trial, so a change made during a
    session applies from the next session; every other task applies it from the next trial."""
    return e.unit


def slug(card: str) -> str:
    return ex.tasks.docs_page(card)      # declared with the task (helpers/tasks/)


def page_path(card: str) -> Path:
    return DOCS / f"{slug(card)}.md"


# ---------------------------------------------------------------- formatting
def _esc(text: str) -> str:
    """Plain text for a Markdown table cell: no pipes, no HTML, no stray emphasis, one line."""
    text = " ".join(str(text).split())
    return text.replace("|", "\\|").replace("<", "&lt;").replace("*", "\\*")


def _val(v) -> str:
    if v is None or v == "" or (isinstance(v, (list, tuple)) and not v):
        return "(empty)"
    if isinstance(v, bool):
        s = "true" if v else "false"
    elif isinstance(v, (list, tuple)):
        s = "[" + ", ".join(_val_raw(x) for x in v) + "]"
    else:
        s = _val_raw(v)
    return "`" + s.replace("|", "\\|") + "`"


def _val_raw(v) -> str:
    if isinstance(v, bool):
        return "true" if v else "false"
    if isinstance(v, str):
        return f'"{v}"'
    return repr(v)


def _range(row: dict) -> str:
    if row["choices"]:
        return " · ".join(f"`{c}`" for c in row["choices"])
    if row["limits"]:
        lo, hi = row["limits"]
        return f"{lo:g} – {hi:g}"
    return ""


def _when(row: dict) -> str:
    if row["tier"] != "live":
        return "Per-run"
    return "Live, next move" if row["immediate"] else "Live"


def _only(exp: ex.Experiment, row: dict) -> str:
    """'Only in: …' for a parameter that belongs to some of the card's tabs only."""
    if not row["paradigm_only"]:
        return ""
    names = dict(exp.paradigms)
    shown = [names[p] for p in row["paradigm_only"] if p in names]
    return f" *Only in: {', '.join(shown)}.*" if shown else ""


def _while_on(row: dict, by_name: dict) -> str:
    """'Shown while … is on.' for a Task-page setting that shows only with a switch on, or another setting at a value."""
    when = [f"`{name}` is " + ("on" if want is True else f"`{want}`") for name, want in (row["shown_when"] or {}).items()
            if name in by_name]
    return f" *Shown while {' and '.join(when)}.*" if when else ""


def _link(path: str) -> str:
    return f"[`{Path(path).name}`]({REL}/{path})"


# ---------------------------------------------------------------- the reference block of one page
def preamble(exps: List[ex.Experiment]) -> str:
    """The paragraph at the top of the reference: where it comes from and what Live means for this task."""
    if unit(exps[0]) == "session":
        live = ("**Live** settings can change during a run. In this task a trial is a whole session, so a change "
                "applies from the next session: with an untimed session (`session_sec` 0), only after **Pause** "
                "and **Resume**")
    else:
        live = "**Live** settings can change during a run and apply from the next trial"
    return ("Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, "
            "`profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source "
            "in `sinthlab_bringup/config_source/` and run its `build.py` "
            "([Task settings files](../../README.md#task-settings-files)), then "
            f"run `python3 experiment_ctrl_gui/task_docs.py`. {live}; *Live, next move* settings apply from the "
            "arm's next move. **Per-run** settings are fixed from Start to Stop.\n")


def reference(exps: List[ex.Experiment]) -> str:
    lines: List[str] = [preamble(exps)]
    for exp in exps:
        lines += _experiment_reference(exp, several=len(exps) > 1)
    return "\n".join(lines).rstrip() + "\n"


def _experiment_reference(exp: ex.Experiment, several: bool) -> List[str]:
    p = pm.ExperimentParams(exp)
    rows = [r for r in p.describe() if not r["hidden"]]
    by_name = {r["name"]: r for r in p.describe()}
    live = [r for r in rows if r["tier"] == "live"]
    run = [r for r in rows if r["tier"] != "live"]
    head = exp.variant or exp.label
    out = [f"### {head} (`{exp.key}`)" if several else f"### `{exp.key}`", ""]

    # Facts.
    group = "Monkey › Profile…" if exp.group == ex.PROFILE else dict(ex.GROUPS)[exp.group]   # not in the task menu
    card_label = card_info(exp)[0]
    where = f"{group} › {card_label}" + (f" › {exp.variant}" if exp.variant else "")
    out += ["| | |", "|---|---|", f"| Dashboard | {where} |"]
    if exp.paradigms and exp.paradigm_tabs:   # without tabs, paradigm_param is a Task setting, in the tables below
        default = str(p.defaults.get(exp.paradigm_param, ""))
        tabs = " · ".join(f"**{label}**" if str(value) == default else label for value, label in exp.paradigms)
        tier = by_name.get(exp.paradigm_param, {}).get("tier")
        when = (f"live: clicking a tab during a run switches from the next {unit(exp)}" if tier == "live"
                else "per-run: chosen before Start")
        out.append(f"| Tabs | {tabs} (default in bold). They set `{exp.paradigm_param}`, {when}. |")
    sp = exp.smartpad(p.defaults)
    out += [
        f"| Parameter file | {_link('sinthlab_bringup/config/' + exp.params_yaml)} |",
        f"| Launch | {_link('sinthlab_bringup/launch/' + exp.launch_file)} `task:={exp.task}` |",
        f"| Orchestrator node | `{exp.node}` |",
        f"| ROS controller | `{exp.ros_controller}` |",
        f"| SmartPad | {_esc(sp['Cartesian stiffness (K diagonal)'])}; damping {_esc(sp['Damping ratio (D0)'])}; "
        f"elbow {_esc(sp['Null-space (elbow) stiffness'])}; park {_esc(sp.get('Park pose', '').split(' (')[0].lower())}. "
        "Sent by the dashboard; tap **Use** on the SmartPad. |",
        "| Monkey profile | " + ("Applies: the feel, reach, pacing and reward below come from the monkey's profile."
                                 if profiles.applies_to(exp) else
                                 "Does not apply: the YAML and today's edits only.") + " |",
        f"| Settings | {len(live)} live, {len(run)} per-run |",
        "",
    ]

    # The front page (Task tab).
    task = [by_name[n] for n in exp.task_settings if n in by_name]
    if task:
        out += ["#### On the front page (Task tab)", "",
                "| Setting | Name | Default | Range | When | Description |", "|---|---|---|---|---|---|"]
        for r in task:
            out.append(f"| {_esc(r['label'] or r['name'])} | `{r['name']}` | {_val(r['yaml_default'])} | "
                       f"{_range(r)} | {_when(r)} | {_esc(r['help'])}{_only(exp, r)}{_while_on(r, by_name)} |")
        out.append("")

    # The monkey's profile.
    mapped = profiles.mapped(exp, p.defaults)
    if mapped:
        out += ["#### From the monkey's profile", "",
                "These come from the selected monkey's profile, which overrides the YAML default shown here. "
                "The `test` subject uses the YAML.", "",
                "| Profile field | Sets | YAML default | When |", "|---|---|---|---|"]
        for name, field in mapped.items():
            r = by_name[name]
            f = profiles.BY_NAME[field]
            out.append(f"| {_esc(f.label)} (`{field}`) | `{name}` | {_val(r['yaml_default'])} | {_when(r)} |")
        out.append("")

    # Everything, folded.
    for title, group_rows in (("All live settings", live), ("All per-run settings", run)):
        out += ["<details>", f"<summary>{title} ({len(group_rows)})</summary>", "",
                "| Name | Default | Range | Description |", "|---|---|---|---|"]
        for r in group_rows:
            flag = " *Applies from the next move.*" if r["immediate"] else ""
            out.append(f"| `{r['name']}` | {_val(r['yaml_default'])} | {_range(r)} | "
                       f"{_esc(r['help'])}{flag}{_only(exp, r)} |")
        out += ["", "</details>", ""]

    # Outcome tables.
    tables = ot.tables_for(exp.key)
    session_columns = run_stats.session_columns(exp.key, own_only=True)
    if tables.trial_columns or session_columns or tables.unit_tables:
        out += ["<details>", "<summary>Columns this task adds to trials.csv and sessions.csv</summary>", ""]
        for title, cols in [("trials.csv", tables.trial_columns), ("sessions.csv", session_columns),
                            *((f"{n}.csv", c) for n, c in tables.unit_tables.items())]:
            if cols:
                out += [f"**{title}**", ""] + [f"- `{k}`: {_esc(v)}" for k, v in cols.items()] + [""]
        out += ["</details>", ""]
    return out


# ---------------------------------------------------------------- the index
def status_of(text: str) -> str:
    m = re.search(r"^\*\*Status:\*\*[ \t]*(.+)$", text, re.M)
    return m.group(1).strip() if m else ""


def index() -> str:
    lines = []
    for group, group_label in ex.GROUPS:
        lines += [f"**{group_label}**", "", "| Task | Variants (experiment key) | Status | Page |", "|---|---|---|---|"]
        for card, label, summary, exps in cards():
            if exps[0].group != group:
                continue
            path = page_path(card)
            text = path.read_text() if path.exists() else ""
            variants = ", ".join(f"{e.variant or e.label} (`{e.key}`)" for e in exps)
            state = "not started" if not text else ("stub" if STUB in text else "written")
            status = _esc(status_of(text).split(".")[0]) if text else ""
            lines.append(f"| **{label}**: {_esc(summary)} | {variants} | {status} | [{path.name}]({path.name}) ({state}) |")
        lines.append("")
    common = ", ".join(f"`{k}`" for k in ot.COMMON)
    lines += [f"Every task's `trials.csv` has the common columns {common}; each page lists the columns its task adds."]
    return "\n".join(lines) + "\n"


# ---------------------------------------------------------------- reading and writing pages
def replace_block(text: str, name: str, body: str) -> Optional[str]:
    """`text` with the named generated block's contents replaced by `body`, or None if it has no such block."""
    begin, end = _block(name)
    pat = re.compile(r"<!-- BEGIN GENERATED: " + re.escape(name) + r"\b.*?-->\n.*?<!-- END GENERATED: "
                     + re.escape(name) + r" -->", re.S)
    if not pat.search(text):
        return None
    return pat.sub(lambda _: f"{begin}\n{body}{end}", text, count=1)


def new_page(card: str, label: str, summary: str, exps: List[ex.Experiment]) -> str:
    text = TEMPLATE.read_text()
    begin, end = _block("reference")
    text = text.replace("TASK NAME", label).replace("ONE-LINE SUMMARY", summary)
    text = text.replace("<!-- GENERATED REFERENCE -->", f"{begin}\n{end}")
    return text


def problems_in(text: str) -> List[str]:
    """What the standard requires that this page lacks."""
    out = []
    prose = re.sub(r"^```.*?^```[^\n]*$", "", text, flags=re.M | re.S)       # headings in code are not sections
    heads = re.findall(r"^## (.+?)\s*$", prose, re.M)
    missing = [s for s in SECTIONS if s not in heads]
    twice = sorted({h for h in heads if h in SECTIONS and heads.count(h) > 1})
    if missing:
        out.append("missing sections: " + ", ".join(missing))
    if twice:
        out.append("duplicate sections: " + ", ".join(twice))
    if not missing and not twice:
        order = [h for h in heads if h in SECTIONS]
        if order != SECTIONS:
            out.append("sections out of order (see docs/tasks/README.md)")
    status = status_of(text)
    if not status:
        out.append("no **Status:** line")
    elif not any(re.match(re.escape(s) + r"\b", status) for s in STATUSES):
        out.append(f"status must start with one of {', '.join(STATUSES)}")
    return out


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--check", action="store_true", help="change nothing; exit 1 if anything is out of date")
    args = ap.parse_args(argv)

    bad = 0
    known = set()
    for card, label, summary, exps in cards():
        path = page_path(card)
        known.add(path.name)
        if path.exists():
            text = path.read_text()
        elif args.check:
            print(f"MISSING docs/tasks/{path.name} ({label}): run python3 experiment_ctrl_gui/task_docs.py")
            bad += 1
            continue
        else:
            text = new_page(card, label, summary, exps)
            print(f"NEW     docs/tasks/{path.name} (from TEMPLATE.md: fill in the written sections)")
        new = replace_block(text, "reference", reference(exps))
        if new is None:
            print(f"BAD     docs/tasks/{path.name}: no generated reference block")
            bad += 1
            continue
        issues = problems_in(new)
        for issue in issues:
            print(f"BAD     docs/tasks/{path.name}: {issue}")
        bad += len(issues)
        if new != text:
            if args.check:
                print(f"STALE   docs/tasks/{path.name}: run python3 experiment_ctrl_gui/task_docs.py")
                bad += 1
            else:
                path.write_text(new)
                print(f"WROTE   docs/tasks/{path.name}")
        elif not issues:
            print(f"OK      docs/tasks/{path.name}" + (" (stub)" if STUB in new else ""))

    for path in sorted(DOCS.glob("*.md")):
        if path.name not in known | {INDEX.name, TEMPLATE.name}:
            print(f"BAD     docs/tasks/{path.name}: no dashboard task by this name (renamed or removed?)")
            bad += 1

    text = INDEX.read_text()
    new = replace_block(text, "index", index())
    if new is None:
        print("BAD     docs/tasks/README.md: no generated index block")
        bad += 1
    elif new != text:
        if args.check:
            print("STALE   docs/tasks/README.md: run python3 experiment_ctrl_gui/task_docs.py")
            bad += 1
        else:
            INDEX.write_text(new)
            print("WROTE   docs/tasks/README.md")
    return 1 if bad else 0


if __name__ == "__main__":
    sys.exit(main())

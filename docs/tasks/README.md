# Task pages

One page per task on the dashboard. Read a task's page before you run it for the first time. It says what the monkey does, what earns juice, which settings matter and which can change during a run, what to check on the rig first, and what gets recorded.

What every task shares (installing the stack, starting the dashboard, the quiet window, the response time-out, the floor, the reward cue, Pause and Stop, the recording format) is in the [root README](../../README.md). The task pages link to it rather than repeat it.

## The tasks

<!-- BEGIN GENERATED: index (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
**Experiments**

| Task | Variants (experiment key) | Status | Page |
|---|---|---|---|
| **Apple Pluck**: Pull the apple past the displacement threshold. The default threshold is 10 cm. | Apple Pluck (`apple_pluck`) | To confirm | [apple-pluck.md](apple-pluck.md) (written) |
| **Restricted Plane**: Move within a virtual fixture. The default is a sinusoidal rail. | Restricted Plane (`restricted_plane`) | To confirm | [restricted-plane.md](restricted-plane.md) (written) |
| **Maze**: Push the apple along felt rails to the goal. Generated: a new maze each day, one reward. | Generated (`maze_gen`), Fixed rails (`maze`) | To confirm | [maze.md](maze.md) (written) |
| **Cued Reaches**: One reach per trial: along a rail, or free in 3-D with jumps and bumps. | Horizontal (`move_horizontal`), Vertical (`move_vertical`), Rails (switchable) (`move_rails`), Free (3-D) (`move_free`) | To confirm | [cued-reaches.md](cued-reaches.md) (written) |
| **Chained Reaches**: Two cued reaches per trial at a right angle: the second cue lights at the corner. | Chained Reaches (`chained_reach`) | Built | [chained-reaches.md](chained-reaches.md) (written) |
| **Color Rule**: Ring color cues left or right. The rule reverses without warning at criterion. | Color Rule (`colour_rule`) | Built | [color-rule.md](color-rule.md) (written) |
| **N-Choice**: Reward probability drops for the chosen rail and recovers for the others. | N-Choice (`n_choice`) | Built | [n-choice.md](n-choice.md) (written) |
| **Foraging**: Search the arena for hidden rewards. One environment per session, new each day. | Foraging (`forage`) | Built | [foraging.md](foraging.md) (written) |

**Pre-training**

| Task | Variants (experiment key) | Status | Page |
|---|---|---|---|
| **Free Move**: Move freely within the workspace. Reward the session or individual movements. | Free Move (`free_move`) | To confirm | [free-move.md](free-move.md) (written) |
| **Reach Map**: Measure reach in each direction and save the results to the monkey’s profile. | Reach Map (`reach_map`) | Built | [reach-map.md](reach-map.md) (written) |
| **Restricted Move**: Move freely along one rail. Completing the timed session earns a reward. | Horizontal (`restricted_move_horizontal`), Vertical (`restricted_move_vertical`) | To confirm | [restricted-move.md](restricted-move.md) (written) |

Every task's `trials.csv` has the common columns `run`, `session_id`, `subject`, `experiment`, `paradigm`, `trial`, `t_start`, `t_go`, `t_outcome`, `t_end`, `outcome`, `success`, `outcome_latency_s`, `n_rewards`, `reward_ms`, `reward_pulses`, `reward_bursts`, `reward_gap_ms`, `partial`, `git_sha`, `git_dirty`; each page lists the columns its task adds.
<!-- END GENERATED: index -->

*Status* is the page's own status line. *Stub* means the page has its generated settings reference, but its written sections are not filled in yet.

Each task is described here only; the root README links to these pages. How the shared machinery works (the start-up and park poses, the SmartPad link, the free-move node and its guards, the cue ring) is in the root README's [Software Architecture](../../README.md#6-software-architecture).

## What a page contains

Each page covers one dashboard card. A card with several variants (Cued Reaches: Horizontal, Vertical, Rails, Free) gets one page, with the differences under **Variants**. Every page has the same sections in the same order, so you know where to look. Write "None." under a section that has nothing to say; don't drop the heading.

| Section | What goes in it |
|---|---|
| Title, summary, **Status** | The dashboard name, its one-line summary, and a status line (below). |
| At a glance | Five to eight bullets: what the monkey learns, one trial in a sentence, what earns juice, the variants, where it sits in training, the arm set-up, anything unusual. |
| The trial | Park to park, numbered, from the monkey's side, with event names. Link to the root README for the shared parts (quiet window, time-out, reward cue). |
| Outcomes and reward | A table: each way a trial ends, when, juice or not, ring and tone, and whether it counts as success, failure or aborted. |
| Variants | The tabs: what each changes, per-run or live, and when to use it. |
| Settings to know | The few settings an operator changes, grouped by when (before the first session, between sessions, live), with why and what goes wrong if set badly. Not the full list. |
| Training | Prerequisites, the suggested progression, the criterion for moving on, what to try when he is stuck. |
| Before the first session | Rig checks without a monkey, each with what you should see, dated once done. |
| Running a session | What to watch, problems seen so far and their fixes, Pause or Stop. |
| Data | The task's events, sidecar blocks and learning measure. The table columns are in the reference. |
| Code | The orchestrator, actions, helpers and tests that make the task. |
| Open questions and history | Dated decisions and who made them, known issues (link the GitHub issue), ideas not yet built. |
| Settings reference | **Generated**. Never edit it by hand (below). |

### Status

The line `**Status:** <word>. <date and one sentence>` near the top. The first word is one of:

| Status | Meaning |
|---|---|
| Design | Described, not built. |
| Built | In `main`, with tests and demo mode, but not yet run on the rig. |
| Rig-checked | Run on the rig without a monkey; the page's **Before the first session** checks are done. |
| In training | Run with a monkey; settings still being worked out. |
| In use | Run routinely; settings settled. |
| Retired | Kept for old recordings; not to be run. |
| To confirm | Not yet stated (new pages start here). |

## The generated settings reference

The last section of every page is generated by `python3 experiment_ctrl_gui/task_docs.py`, from the same places the dashboard reads, so the page and the dashboard always agree:

| What | Where it comes from |
|---|---|
| Each setting, its default and its one-line description | The task's YAML in `sinthlab_bringup/config/`: the comment on the key's own line ([parameter documentation](../../experiment_ctrl_gui/README.md#parameter-documentation)) |
| Live or per-run, and *next move* | `LIVE_PARAMS` and `IMMEDIATE` in `sinthlab_bringup/sinthlab_bringup/helpers/live_params.py` |
| Ranges and choices | `LIMITS` and `CHOICES` in `live_params.py` |
| Settings only some tabs use | `PARADIGM_ONLY` in `live_params.py` |
| The front page (Task tab) and its labels | `task_settings` in `experiment_ctrl_gui/experiments.py`, and `LABELS` there |
| What the monkey's profile sets | `FIELDS` in `experiment_ctrl_gui/profiles.py` |
| Tabs, YAML, launch file, node, controller, SmartPad | the task's `Experiment` entry in `experiments.py`, and `smartpad.*` in the YAML |
| Columns added to `trials.csv` and `sessions.csv` | the task's class in `sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py` |

To change what the reference says, change the source, then run the script. A wrong description is fixed in the YAML comment, where the dashboard's help reads it too.

The script also writes the task list above, and starts a page from [TEMPLATE.md](TEMPLATE.md) for any card that has none. CI runs `python3 experiment_ctrl_gui/task_docs.py --check`. It fails when a card has no page, a page lacks a section or a valid status, a reference is out of date, or a page names a task the dashboard no longer has.

## When to update a page

In the same pull request as the change:

- **A new task.** Run the script to start its page, and fill in at least **At a glance**, **The trial**, **Outcomes and reward** and **Before the first session** before it is run on the rig. Remove the `<!-- stub -->` marker once every section is written.
- **A change in what the monkey experiences** (the trial, the outcomes, the cues, a new tab). Update the written sections. The PR template asks.
- **A new or changed setting.** Run the script; CI fails until you do. If it is a setting operators will change, add it to **Settings to know**.
- **A rig check done, a decision made, a problem found.** Update the status, **Before the first session**, or **Open questions and history**, with the date.

## How to write a page

- Write for a lab member who knows the rig and the dashboard but has never run this task.
- Use the dashboard's own words in **bold** (**Cued, one choice**, **Pause**) and YAML names in code (`centre_out.end_tol_m`), with units.
- Use full dates (2026-12-03), never "yesterday" or "last week".
- Put each paragraph and each list item on one line; don't wrap lines by hand.
- This repository is public. Describe tasks by what they do. Don't name grants, applications or unpublished results.
- Keep the design reasoning that matters to an operator (why the cue is white, why a setting is per-run). Longer reasoning about a single setting belongs in its YAML notes, which the dashboard shows.

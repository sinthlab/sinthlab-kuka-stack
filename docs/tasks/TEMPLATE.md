# TASK NAME

ONE-LINE SUMMARY

**Status:** To confirm. <!-- One of: Design, Built, Rig-checked, In training, In use, Retired. Then the date and one sentence: "Built. Tests and demo mode only, not yet run on the rig (2026-12-03)." -->

<!-- stub -->
<!-- Delete the stub marker above once every written section is filled in. The comments below say what goes in each
section (docs/tasks/README.md has the full standard); delete them as you go. Write "None." under a section that has
nothing to say rather than removing it. -->

## At a glance

<!-- Five to eight bullets a new person reads first:
- What the monkey learns or what the task measures.
- One trial in one sentence, from the monkey's side.
- What earns juice.
- The variants (dashboard tabs), in a few words.
- Where it sits in training: what comes before it, what it leads to.
- Arm and SmartPad set-up in one line (rail / box / free; stiffness profile).
- Anything that makes this task unusual or easy to get wrong. -->

## The trial

<!-- A numbered list from park to park, as the monkey experiences it, with the event names in code
(`target`, `reach`). Link to the root README for what every task shares (the quiet window and its guard, the
response time-out, the reward cue, the floor, Pause and Stop) instead of repeating it. -->

## Outcomes and reward

<!-- A table, one row per way a trial can end:
| Outcome (event) | When | Juice | Ring and tone | Counts as |
"Counts as" is success, failure or aborted, as in trials.csv. -->

## Variants

<!-- The card's tabs, and the variant tabs above them if the card has several experiments: what each changes,
whether it is chosen per run or switchable live, and when to use each. -->

## Settings to know

<!-- Not the full list (that is generated at the end of the page). The few settings an operator actually changes,
grouped by when: before the first session, between sessions as he learns, live during a run. For each, why
you would change it and what goes wrong if it is set badly. Say which come from the monkey's profile. -->

## Training

<!-- Prerequisites (tasks he should already do), the suggested progression of settings or tabs, what counts as
learned (criterion) before moving on, and what to try when he is stuck. -->

## Before the first session

<!-- Rig checks to do without a monkey, each with what you should see. Arm feel, cue visibility from the chair,
reach limits, start-up checks. Write "Done YYYY-MM-DD" against a check once it has been done on the rig. -->

## Running a session

<!-- What to watch on the dashboard during a run, the problems seen so far and what to do about each, and when to
Pause rather than Stop. -->

## Data

<!-- The task's own events and their arguments, the sidecar blocks it adds, and how to read its learning measure.
The trials.csv and sessions.csv columns are generated in the reference below; link to it rather than repeating
them. -->

## Code

<!-- The files that make this task: orchestrator, actions, helpers, tests. The YAML and launch file are in the
reference below. -->

## Open questions and history

<!-- Dated decisions (who decided, why), known issues with links to GitHub issues, and ideas not yet built. Newest
first. -->

## Settings reference

Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To
change a description, edit the comment on the key's line in the YAML, then run
`python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next
trial; **Per-run** settings are fixed from Start to Stop.

<!-- GENERATED REFERENCE -->

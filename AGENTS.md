# Instructions for coding agents

This repository controls a KUKA arm that works next to people and animals. A mistake here can move the arm when nobody expects it, give the wrong reward, or leave a recording that can't be aligned.

If your checkout has a `CLAUDE.local.md` at its root and it isn't in your context yet, read it before you start.

## Checks

- While you work, run `tools/check.sh --quick`. Before you open or update a PR, run `tools/check.sh`, which adds a demo run of every task. CI runs the same script.
- The checks need no ROS and no robot, so they can't tell you whether the arm moves as intended. Say in the PR's "Rig check" section what has to be tried on the rig.

## Where things go

- Task logic goes in ROS-free helpers (`sinthlab_bringup/sinthlab_bringup/helpers/`) with pytest tests, so it can be tested without ROS.
- The task settings in `sinthlab_bringup/config/` are generated from `sinthlab_bringup/config_source/`. Edit the source and run `python3 sinthlab_bringup/config_source/build.py`. To give one task its own value of a shared setting, or to add a task, edit `config/` and run it with `--from-config`.
- Every setting needs a one-line comment, because the dashboard shows it as help. Settings that can change during a run are registered in `helpers/live_params.py` if every task shares them, and otherwise in the task's own file in `helpers/tasks/`.
- In `docs/tasks/`, `python3 experiment_ctrl_gui/task_docs.py` rewrites the settings tables. Update the written sections by hand when the trial, the outcomes or the cues change.
- `README.md` is over 2,000 lines. Search it for the section you need instead of reading it through.

## Branches and pull requests

- One branch per change, from `main`, merged through a PR with the template filled in. When a branch falls behind, merge `main` into it. Don't rebase or force-push a branch that has a PR.
- Worktrees share branches and stashes. Delete only branches you created, by name, never by pattern.

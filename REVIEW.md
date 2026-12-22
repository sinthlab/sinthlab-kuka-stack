# Reviewing a pull request

## What counts as a failure

1. The arm moves when it shouldn't, goes faster or further than its settings allow, or doesn't stop when it is told to.
2. A trial is scored wrongly, or a reward is wrongly given, withheld or sized.
3. A recording can't be aligned or reconstructed later, because a sync pulse, event, timestamp or settings copy is missing, late or mislabeled.
4. The dashboard shows something other than what is running.

Anything else is a minor remark.

## How to report it

- Give the file and line, and the sequence of events that leads to the failure. If you can't describe that sequence, ask it as a question instead.
- Say which findings only the rig can confirm.
- Leave out what `tools/check.sh` already checks: failing tests, unused names, syntax, missing setting descriptions, outdated task pages and unbuilt settings.
- List at most five minor remarks.
- One round is enough. The author fixes or answers each finding, and then the PR is decided.

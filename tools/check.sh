#!/usr/bin/env bash
# Everything CI runs (.github/workflows/tests.yml), in one command, from anywhere in the checkout:
#
#   tools/check.sh           all of it (the demo smoke run adds about half a minute)
#   tools/check.sh --quick   without the demo smoke run
#
# Each check prints one line, and its output only when it fails. A tool that is missing here (ruff, node) is
# skipped with a note; in CI it is a failure.
set -u
cd "$(dirname "$0")/.." || exit 1
PY=${PYTHON:-python3}
failed=()

run() {
    local name=$1 out
    shift
    if out=$("$@" 2>&1); then
        echo "ok    $name"
    else
        echo "FAIL  $name"
        echo "$out" | tail -60
        failed+=("$name")
    fi
}

skip() {
    echo "skip  $1 ($2 is not installed)"
    if [ -n "${CI:-}" ]; then failed+=("$1"); fi
}

js_syntax() {
    local f
    for f in experiment_ctrl_gui/static/*.js; do node --check "$f" || return 1; done
}

run "unit tests" "$PY" -m pytest -q sinthlab_bringup/test analysis
run "every YAML parameter has a description" "$PY" experiment_ctrl_gui/check_param_docs.py
run "every task has a current page in docs/tasks" "$PY" experiment_ctrl_gui/task_docs.py --check
run "the task settings files are what config_source/ builds" "$PY" sinthlab_bringup/config_source/build.py --check
run "the cue ring firmware's tests" "$PY" end_effector_metro_code/test_code.py
run "orchestrators, launch files and diagnostics compile" \
    "$PY" -m compileall -q sinthlab_bringup/orchestrators sinthlab_bringup/launch sinthlab_bringup/diagnostics
if "$PY" -m ruff --version >/dev/null 2>&1; then
    run "ruff (unused and undefined names)" "$PY" -m ruff check .
else
    skip "ruff (unused and undefined names)" ruff
fi
if command -v node >/dev/null 2>&1; then
    run "the dashboard's JavaScript parses" js_syntax
else
    skip "the dashboard's JavaScript parses" node
fi
if [ "${1:-}" != "--quick" ]; then
    run "demo smoke run: every task started, two trials, stopped" "$PY" experiment_ctrl_gui/demo_smoke.py
fi

if [ ${#failed[@]} -gt 0 ]; then
    echo
    echo "${#failed[@]} failed: ${failed[*]}"
    exit 1
fi

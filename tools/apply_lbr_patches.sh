#!/usr/bin/env bash
# Apply this repo's fixes to the upstream lbr_fri_ros2_stack (patches/lbr_fri_ros2/*.patch) in one workspace, then
# rebuild lbr_fri_ros2. Safe to run again: a patch already in place is left alone. README, "Building the Stack", step 4.
#
#   tools/apply_lbr_patches.sh ~/lbr-stack          production (kuka main)
#   tools/apply_lbr_patches.sh ~/lbr-test-full      the test workspace (kuka test)
#   tools/apply_lbr_patches.sh <ws> --no-build      apply only
#   tools/apply_lbr_patches.sh <ws> --revert        undo them (upstream again) and rebuild
#
# The dashboard refuses Start while the lbr_fri_ros2 library it would run lacks the fix (experiment_ctrl_gui/
# install_check.py, lbr_guard_problem). After --revert, start the dashboard with SINTHLAB_ALLOW_UNPATCHED_LBR=1
# (e.g. SINTHLAB_ALLOW_UNPATCHED_LBR=1 kuka test <branch>) to run without them.
set -euo pipefail
ws=${1:?usage: tools/apply_lbr_patches.sh <workspace> [--no-build]}
mode=${2:-}
case "$mode" in ""|--no-build|--revert) ;; *) echo "unknown option: $mode" >&2; exit 2 ;; esac
ws=$(cd "$ws" && pwd)
stack="$ws/src/lbr_fri_ros2_stack"
patches="$(cd "$(dirname "$0")/.." && pwd)/patches/lbr_fri_ros2"
[ -d "$stack" ] || { echo "No $stack: is $ws an lbr-stack workspace?" >&2; exit 1; }
for p in "$patches"/*.patch; do
    name=$(basename "$p")
    if [ "$mode" = "--revert" ]; then
        if git -C "$stack" apply --reverse --check "$p" 2>/dev/null; then
            git -C "$stack" apply --reverse "$p"
            echo "reverted: $name"
        else
            echo "not applied, nothing to revert: $name"
        fi
    elif git -C "$stack" apply --reverse --check "$p" 2>/dev/null; then
        echo "already applied: $name"
    elif git -C "$stack" apply --check "$p" 2>/dev/null; then
        git -C "$stack" apply "$p"
        echo "applied: $name"
    else
        echo "DOES NOT APPLY: $name (is $stack at the version in sinthlab_lbr_stack.repos?)" >&2
        exit 1
    fi
done
if [ "$mode" != "--no-build" ]; then
    set +u                         # ROS's setup scripts read variables that may be unset
    # shellcheck disable=SC1091
    source "${KUKA_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"   # as kuka.sh
    set -u
    (cd "$ws" && colcon build --symlink-install --packages-select lbr_fri_ros2)
    echo "Rebuilt lbr_fri_ros2 in $ws. The next Start uses it (no dashboard restart needed)."
fi

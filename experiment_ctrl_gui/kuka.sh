#!/usr/bin/env bash
# kuka: bring a rig workspace up to date, rebuild it and start its dashboard -- one command for every
# workspace. The target sets where, which branch, which port and where recordings go; the steps are the
# same for all of them. Install and examples: README, "Rig shortcuts".
#
#   kuka main                 ~/lbr-stack on main, dashboard on :8080, recordings in the real data folder
#   kuka test                 ~/lbr-test-full on zach_testing, dashboard on :8081, recordings in its test-recordings/
#   kuka test <branch>        the test workspace on another branch (a PR's branch, say): fetched, switched to, pulled
#   kuka <target> --no-pull   skip the git step: rebuild and start what is checked out
#   kuka <target> --build-all build every package in the workspace, not only sinthlab_bringup
#   kuka <target> -- <opts>   anything after -- goes to run_gui.sh / server.py (e.g. -- --port 8082)
#
# It stops at the first step that fails, before the dashboard starts: uncommitted edits in the checkout, a
# pull that is not a fast-forward, a failed build. The main target only ever runs main.
#
# ADDING A TARGET: one line in the case below -- workspace, default branch, port, data folder (empty = the
# real one), and whether its branch is fixed. Workspaces can be moved with KUKA_<TARGET>_WS.
#
# Everything runs inside kuka(), so bash has read the whole script before a pull can replace this file.

usage() { sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

kuka() {
  set -eo pipefail
  local target="${1:-}"
  [[ -n "$target" && "$target" != -h && "$target" != --help ]] || { usage; return 0; }
  shift

  local ws branch port data fixed
  case "$target" in
    #     workspace                                     default branch  port  data folder ("" = real)        branch fixed
    main) ws="${KUKA_MAIN_WS:-$HOME/lbr-stack}";      branch=main;           port=8080; data="";                       fixed=1 ;;
    test) ws="${KUKA_TEST_WS:-$HOME/lbr-test-full}";  branch=zach_testing;   port=8081; data="$ws/test-recordings";    fixed=0 ;;
    *) echo "kuka: unknown target '$target' (main | test). kuka --help for the options." >&2; return 1 ;;
  esac

  local pull=1 build_all=0 extra=()
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --no-pull) pull=0 ;;
      --build-all) build_all=1 ;;
      --) shift; extra=("$@"); break ;;
      -*) echo "kuka: unknown option '$1'. kuka --help for the options." >&2; return 1 ;;
      *) if (( fixed )) && [[ "$1" != "$branch" ]]; then
           echo "kuka: the $target target only runs $branch. Try other branches with: kuka test $1" >&2; return 1
         fi
         branch="$1" ;;
    esac
    shift
  done
  [[ ${#extra[@]} -gt 0 ]] || extra=(--port "$port")

  local repo="$ws/src/sinthlab-kuka-stack"
  [[ -e "$repo/.git" ]] || { echo "kuka: no checkout at $repo (set KUKA_$(echo "$target" | tr a-z A-Z)_WS?)" >&2; return 1; }

  # colcon needs ROS loaded to build (without it: "No module named 'ament_package'").
  source "${KUKA_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"

  if (( pull )); then
    if [[ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]]; then
      echo "kuka: stopping, $repo has uncommitted edits (git -C $repo status). The rig only pulls." >&2
      return 1
    fi
    echo "kuka $target: $branch -> $repo"
    git -C "$repo" fetch origin "$branch"
    [[ "$(git -C "$repo" rev-parse --abbrev-ref HEAD)" == "$branch" ]] || git -C "$repo" switch "$branch"
    git -C "$repo" pull --ff-only origin "$branch"
  fi

  echo "kuka $target: building $ws"
  cd "$ws"
  if (( build_all )); then
    colcon build --symlink-install
  else
    colcon build --symlink-install --packages-select sinthlab_bringup
  fi

  echo "kuka $target: dashboard ($(git -C "$repo" rev-parse --abbrev-ref HEAD) $(git -C "$repo" log -1 --format='%h %s'))"
  if [[ -n "$data" ]]; then
    mkdir -p "$data"
    export SINTHLAB_DATA_DIR="$data"
  else
    unset SINTHLAB_DATA_DIR             # the real data folder, whatever this terminal had set
  fi
  LBR_WS="$ws" exec bash "$repo/experiment_ctrl_gui/run_gui.sh" "${extra[@]}"
}
kuka "$@"
exit

#!/usr/bin/env bash
# kuka: bring a rig workspace up to date, rebuild it and start its dashboard -- one command for every
# workspace. The target sets where, which branch, which port and where recordings go; the steps are the
# same for all of them. Install and examples: README, "Rig shortcuts".
#
#   kuka main                 ~/lbr-stack on main, dashboard on :8080, recordings in the real data folder
#   kuka test                 ~/lbr-test-full on the branch it has (the last one tried), dashboard on :8081, recordings in test-recordings/
#   kuka test <branch>        the test workspace on another branch (a PR's branch, say): fetched, switched to, pulled
#   kuka open main|test       another window on that target's running dashboard (closed it by mistake: the run goes on)
#   kuka <target> --no-pull   skip the git step: rebuild and start what is checked out (main: only unedited main)
#   kuka <target> --build-all build every package in the workspace, not only this repo's
#   kuka <target> -- <opts>   anything after -- goes to run_gui.sh / server.py (-- --demo; -- --port 8082;
#                             -- --no-open: no window, only the address)
#
# It builds every ROS package in this repo (sinthlab_bringup, sinthlab_description and the vendored
# controllers, the CLIK among them, which is compiled), so a pull that changes any of them is never run
# stale. It stops at the first step that fails, before the dashboard starts: uncommitted edits in the
# checkout, a pull that is not a fast-forward, a failed build. The main target only ever runs main as on
# GitHub (no uncommitted edits, no local commits), with or without --no-pull. The target's port is always passed first, so options after -- keep it unless they set
# their own --port (the server takes the last one).
#
# ADDING A TARGET: one line in the case below -- workspace, default branch, port, data folder (set for every
# target, so the dashboard never falls back to a guess: helpers/outcome_tables.data_dir), and whether its branch is fixed. Workspaces can be moved with KUKA_<TARGET>_WS.
#
# Everything runs inside kuka(), so bash has read the whole script before a pull can replace this file.

usage() { sed -n '2,13p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//'; }

kuka() {
  local target="${1:-}"
  [[ -n "$target" && "$target" != -h && "$target" != --help ]] || { usage; return 0; }
  shift
  local open_only=0
  if [[ "$target" == open ]]; then
    open_only=1; target="${1:-}"
  fi

  local ws branch port data fixed
  case "$target" in
    #     workspace                                     default branch ("" = the one checked out)  port  data folder               branch fixed
    main) ws="${KUKA_MAIN_WS:-$HOME/lbr-stack}";      branch=main;           port=8080; data="$ws/src/sinthlab-kuka-stack/analysis"; fixed=1 ;;
    test) ws="${KUKA_TEST_WS:-$HOME/lbr-test-full}";  branch="";             port=8081; data="$ws/test-recordings";    fixed=0 ;;
    *) echo "kuka: unknown target '$target' (main | test). kuka --help for the options." >&2; return 1 ;;
  esac
  if (( open_only )); then
    exec python3 "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/app_window.py" "http://localhost:$port"
  fi

  local pull=1 build_all=0 extra=() branch_given=0
  while [[ $# -gt 0 ]]; do
    case "$1" in
      --no-pull) pull=0 ;;
      --build-all) build_all=1 ;;
      --) shift; extra=("$@"); break ;;
      -*) echo "kuka: unknown option '$1'. kuka --help for the options." >&2; return 1 ;;
      *) if (( fixed )) && [[ "$1" != "$branch" ]]; then
           echo "kuka: the $target target only runs $branch. Try other branches with: kuka test $1" >&2; return 1
         fi
         branch="$1"; branch_given=1 ;;
    esac
    shift
  done
  extra=(--port "$port" ${extra[@]+"${extra[@]}"})   # a later --port in the options wins (argparse)
  if (( branch_given && ! pull )); then
    echo "kuka: --no-pull starts what is checked out, so it takes no branch (drop '$branch' or --no-pull)." >&2
    return 1
  fi

  local repo="$ws/src/sinthlab-kuka-stack"
  [[ -e "$repo/.git" ]] || { echo "kuka: no checkout at $repo (set KUKA_$(echo "$target" | tr a-z A-Z)_WS?)" >&2; return 1; }
  local current
  current="$(git -C "$repo" symbolic-ref --short -q HEAD || true)"   # empty on a detached HEAD
  if (( fixed && ! pull )) && [[ "$current" != "$branch" ]]; then    # --no-pull builds what is checked out
    echo "kuka: the $target target only runs $branch, but $repo has ${current:-a detached HEAD} checked out." \
         "Switch back (git -C $repo switch $branch) or drop --no-pull. Try other branches with: kuka test" >&2
    return 1
  fi
  if [[ -z "$branch" ]]; then                     # no branch given: the one the workspace has, pulled again
    branch="$current"
    if [[ -z "$branch" ]]; then
      echo "kuka: $repo is not on a branch. Name one: kuka $target <branch> (kuka $target main for main)." >&2
      return 1
    fi
  fi

  # colcon needs ROS loaded to build (without it: "No module named 'ament_package'"). Sourced before the
  # strict mode below: ROS's setup scripts are not written for set -e / pipefail.
  local ros="${KUKA_ROS_SETUP:-/opt/ros/jazzy/setup.bash}"
  [[ -f "$ros" ]] || { echo "kuka: ROS not found at $ros" >&2; return 1; }
  source "$ros"
  set -eo pipefail

  if (( pull || fixed )); then                     # the fixed target never runs local edits, --no-pull or not
    if [[ -n "$(git -C "$repo" status --porcelain --untracked-files=no)" ]]; then
      echo "kuka: stopping, $repo has uncommitted edits (git -C $repo status). The rig only pulls." >&2
      return 1
    fi
  fi
  if (( pull )); then
    echo "kuka $target: $branch -> $repo"
    if ! git -C "$repo" fetch origin "$branch"; then
      echo "kuka: no branch '$branch' on GitHub (deleted after its PR merged?). Name another: kuka $target <branch>, or kuka $target main." >&2
      return 1
    fi
    [[ "$(git -C "$repo" rev-parse --abbrev-ref HEAD)" == "$branch" ]] || git -C "$repo" switch "$branch"
    git -C "$repo" pull --ff-only origin "$branch"
  fi
  if (( fixed )); then        # exactly GitHub's $branch as last fetched (--no-pull fetches nothing)
    local head upstream
    head="$(git -C "$repo" rev-parse HEAD)"
    upstream="$(git -C "$repo" rev-parse -q --verify "refs/remotes/origin/$branch" || true)"
    if [[ "$head" != "$upstream" ]]; then
      if [[ -n "$upstream" ]] && git -C "$repo" merge-base --is-ancestor "$head" "$upstream"; then
        echo "kuka: $repo is behind origin/$branch. Update it: kuka $target (without --no-pull)." >&2
      else
        echo "kuka: the $target target only runs $branch as on GitHub, but $repo has commits that are not on" \
             "origin/$branch. Push them on a branch and try it with kuka test <branch>; to drop them:" \
             "git -C $repo reset --keep origin/$branch" >&2
      fi
      return 1
    fi
  fi

  cd "$ws"
  if (( build_all )); then
    echo "kuka $target: building every package in $ws"
    colcon build --symlink-install
  else
    local pkgs
    pkgs=($(colcon list --base-paths "$repo" --names-only))      # listed after the pull: new packages count
    [[ ${#pkgs[@]} -gt 0 ]] || { echo "kuka: colcon found no packages in $repo" >&2; return 1; }
    echo "kuka $target: building ${pkgs[*]}"
    colcon build --symlink-install --packages-select "${pkgs[@]}"
  fi

  echo "kuka $target: dashboard ($(git -C "$repo" rev-parse --abbrev-ref HEAD) $(git -C "$repo" log -1 --format='%h %s'))"
  mkdir -p "$data"
  export SINTHLAB_DATA_DIR="$data"       # whatever this terminal had set
  # For server.py, in the environment and not as options: a branch from before they existed ignores them.
  export KUKA_TARGET="$target" KUKA_BRANCH="$branch" KUKA_OPEN=1
  LBR_WS="$ws" exec bash "$repo/experiment_ctrl_gui/run_gui.sh" "${extra[@]}"
}
kuka "$@"
exit

# Archived tasks

Apple Pluck, Restricted Plane, Maze · Fixed rails and Restricted Move were retired on 2026-12-05. Their code, settings and pages are kept here for reference. Nothing in this folder is built, installed, tested, shown on the dashboard or maintained.

## What they were

The first three were designed and built by Navin Modi, each with its own orchestrator node and its own way of holding the arm.

- **Apple Pluck** (`apple_pluck_orchestrator`, `apple_pluck_impedance.yaml`). The monkey pulls the apple 10 cm from where it rests, in any direction, against the cabinet's Cartesian spring, streamed as joint setpoints. The pull (`disp_m`) was the measure, with the felt stiffness softened in software (`resistance_softener`). Paradigms: **normal**; **perturb** (the apple is displaced after the go cue, `perturb_initial_position`); **perturb bump** (displaced the moment he grasps it, `grasp_detector`); **random start** (the start moves among nine positions in a plane, `diagnostics/solve_start_grid.py`). It is the only task whose recording was verified on hardware (2026-09-23). Page: [docs/tasks/apple-pluck.md](docs/tasks/apple-pluck.md).
- **Restricted Plane** (`restricted_plane_orchestrator`, `virtual_fixtures_params.yaml`). A pull of 12 cm along a path the arm imposes: the CLIK controller's equilibrium is the measured pose projected onto a virtual fixture (`move_restricted_on_a_plane`), by default a sinusoidal rail that swings the hand sideways as he pulls down; other fixtures were a plane, a box, a flat table and a tube. Page: [docs/tasks/restricted-plane.md](docs/tasks/restricted-plane.md).
- **Maze · Fixed rails** (`maze_orchestrator`, `maze_params.yaml`, `clik_nullspace_maze.yaml`). Navin's six-rail maze in the frontal plane on the same projection fixture (`move_in_maze`): two forks, a reward at each fork the first time it is reached (`checkpoint_monitor`) and at the goal, then a wait for the hand to let go before parking (`force_release_waiter`). `diagnostics/check_maze.py` checked its reach; `analysis/maze_drag.py` measured the drag that led to the faster CLIK tracking. Page: [docs/tasks/maze.md](docs/tasks/maze.md) (both maze variants, as the page stood before the fixed rails were archived).
- **Restricted Move** (`restricted_move_horizontal` and `restricted_move_vertical`, `pretrain_restricted_move_*.yaml`). Free Move held to one rail, horizontal or vertical, with no target: one free-movement session per trial, paid only at the end of a timed session. It ran on `free_move_orchestrator`, which still supports it (`free_move.rail_axis` `y` or `z` with no `centre_out` block). Page: [docs/tasks/restricted-move.md](docs/tasks/restricted-move.md).

## Why they were archived

Every remaining task runs on one node, `free_move_orchestrator`, and one control scheme, the admittance: ROS moves the cabinet spring's equilibrium at a speed proportional to the hand's force. Keeping three more nodes and two more ways of holding the arm meant every shared change (cues, reward, park, SmartPad settings, the dashboard) had to be made and tested four times.

- The cued centre-out reach on the object is Cued Reaches Free; the spring pull was pilot data.
- The generated maze (`maze_gen`, on the admittance) replaces the fixed one, with a new layout each day and the difficulty set from the dashboard.
- Restricted Move was archived separately: tasks with trials and rewards matter more, and Free Move covers getting the monkey used to the arm (Zach). Its rail without a target is Cued Reaches with `centre_out.enabled` false.
- The spring pull can be rebuilt on the admittance if an experiment needs it, as a virtual spring: speed = (F − k·x) / b, where k is the spring stiffness, x the displacement from the start and b the damping. Nothing of that is built yet.

## What is here

The files sit at the paths they had in the repository, under this folder:

| Folder | Contents |
|---|---|
| `sinthlab_bringup/orchestrators/` | Navin's three orchestrator nodes |
| `sinthlab_bringup/sinthlab_bringup/actions/` | the eight actions only those three used |
| `sinthlab_bringup/config/` | their six YAMLs (two for Restricted Move) |
| `sinthlab_bringup/launch/` | their five launch files (two for Restricted Move) |
| `sinthlab_bringup/diagnostics/` | `check_maze.py`, `solve_start_grid.py` |
| `sinthlab_bringup/test/` | `test_apple_pluck_snatch.py`, `test_force_release_waiter.py` |
| `analysis/` | `maze_drag.py` and its figure |
| `docs/tasks/` | the four task pages |

The files are those of `main` at 79ed71b (2026-12-05), the last commit where these tasks ran from the dashboard. The task pages' links to the root README point at its version at that commit, which still has these tasks' sections.

## Reading old recordings

The analysis readers still accept these tasks' recordings: `analysis/validate_recording.py`, `analysis/nwb_export.py`, `analysis/plot_trajectory.py` (which falls back on this folder's `maze_params.yaml` for maze runs without the geometry in their sidecar) and the outcome tables (the outcomes `snap` and `timeout`). Columns only these tasks wrote are `disp_m` (the pull) and, in the fixed maze, `rel_a` and `rel_b` (the position in the maze plane).

## Running one again

The simplest way is to check out 79ed71b in a separate workspace (`git worktree add ../kuka-legacy 79ed71b`), build it and run the task from that commit's dashboard. Everything it needs is there, including the shared code this archive no longer has: the legacy settings in `helpers/live_params.py`, `VisualCue.show_reward` and `standard_cues.reward_ring_path`, the dashboard cards and status steps.

Bringing one back into `main` means moving its files back, restoring that shared code, and adding the task to `experiment_ctrl_gui/experiments.py`, `CMakeLists.txt` and the tests. A better route for a new pulling or fixture task is to build it on `free_move_orchestrator` as a new rail shape or admittance term.

The SmartPad app (`LbrImpedanceControlServer`) still offers what these tasks used: the stiffness profile "Uniform 400" and the elbow-negative park `[0, −55, 0, −95, 0, 10, 0]`. No current task selects either.

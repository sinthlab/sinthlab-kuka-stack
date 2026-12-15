# Maze

Push the apple along felt rails to the goal. A new maze each day, one reward.

**Status:** To confirm. In `main` since 2026-12-01; no monkey sessions are recorded in the repository and the checks below are not yet dated (2026-12-05).

## At a glance

- **What it measures:** finding the way through a maze by touch alone. He pushes the apple along rails in the plane facing him, from the start at the top to the goal below, and chooses a way at each fork. Nothing shows the layout.
- **One trial:** after the go cue he pushes the apple along the rails, sideways and down, to the goal.
- **Juice:** once, at the goal, with the reward cue: the 800 Hz tone and the whole ring white.
- **Variants:** none. One maze, drawn from a few numbers in the `maze` block, new each day, on the free-move node.
- **Where it sits:** under Routes in the task menu. It starts with the feel saved in the monkey's profile, so tune it in Free Move first.
- **Arm:** the end effector starts at about (0.38, 0.01, 1.03) m, the apple level toward him; the maze hangs below. SmartPad "Z lock 2500, X/Y 1000, rot 120", damping 0.7, elbow 30. It parks with the elbow positive: start the SmartPad app with the maze selected on the dashboard, or the run refuses its first move.
- **After the outcome:** the snatch: the arm holds 0.5 s, then leaves for park whether or not he lets go.

## The trial

Before trial 1, the SmartPad app has left the arm at the maze's park (elbow positive), and ROS checks the arm's measured elbow (A4) before its first move. If the elbow bends the other way, or is within 10° of straight, the move is refused and no trial starts ([Running a session](#running-a-session)).

1. **Park, then the start.** The arm waits at park for `move_to_park.hold_sec` (2 s), moves to the start pose (`at_start`) and hands over to the CLIK (`fixture_active`).
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s; guarded, see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch tone (220 Hz, 0.8 s), yellow flashes, no juice, a quick park and a penalty wait. The window counts only fresh, valid robot-state readings; without them it waits (`quiet_state_wait`, then `quiet_state_ok`).
3. **The go.** The whole ring lights green, then the go tone plays (`cue_go`; 1500 Hz, 0.8 s, the same in every task: root README, [The cues](../../README.md#the-cues-the-same-in-every-task)). The green stays lit until the arm has moved 1 cm (`cue_off`; `ring_cue.off_at: move`, as in every task but Foraging). The response clock starts (`armed`).
4. **The search.** The free-move admittance holds the arm to the maze's rails. The arm moves at the push, but along a rail only the force along it counts, so leaning on a wall does nothing. Within 2 cm of a junction or a sharp corner the whole push in the plane counts, and at a junction the arm carries on into the branch he pushes toward. Every vertical leg goes down, never up.
5. **A fork** is a T: the leg he comes down ends in a wall and he must push left or right. A push straight into the head of the T is held there. With `maze.junction_room` the head of the T is an open area he can move about in. Entering dead end k marks `maze_branch` k, reaching its end `dead_end` k (at least 5 mm further in than where he entered it), and coming back out `maze_route` k. A dead end costs time; nothing else.
6. **The goal**, within `maze.end_tol_m` (1 cm) of the route's end: `goal`. The reward pulse, the reward tone (800 Hz, 0.8 s) and the whole ring white. The arm holds where it is for `force_release.snatch_after_sec` (0.5 s; `snatch_wait`), then leaves for park at the quick-retreat speed (`move_to_park.early_touch_speed_scale`, 1.25), taking the apple from his hand whether or not he lets go (`snatch`). The ring goes dark as the arm leaves; the reward tone plays on.
7. **No goal** within `response_timeout_sec` (30 s) of the go: `response_timeout`, no tone, ring dark; then the same 0.5 s hold and snatch.

The runaway stop (speed above 1.5 m/s for 5 samples, the floor, no robot state for 0.5 s) ends the trial as `safety_trip` and parks at once, with no cue and no hold. The [floor](../../README.md#the-floor--a-height-the-end-effector-never-goes-below) (0.88 m) is about 3 cm below the apple at the bottom of the area (`maze.depth_m`, 0.105 m). **Stop** cancels every reward pulse not yet sent (the rest of a burst) and no reward is given after it; **Pause** lets an earned reward finish while the arm parks.

### The layout and the rails

- **The route** is a staircase on the grid (`maze.cell_m`): straight legs alternately sideways and down, never up, because climbing fights the arm's gravity residual. So it cannot cross itself. Every fork is a T: where the route comes down and turns sideways, a dead end goes sideways the other way.
- **The head of a rounded T** has a straight bar joining the two exits through the grid point, so coming back out of a dead end he carries straight on without going back round the curve. With `maze.junction_room` (on by default) the area the two arcs and the bar enclose is open: inside it the apple goes wherever it is pushed, and it leaves by whichever rail it is pushed across. It is exactly the area between rails already there, so it adds no way through the maze, and its size follows the corner radius (none at radius 0). While the arm is in it, the `maze_branch` and `maze_route` marks stay with the path it came from. The Task view shades each room.
- **Dead ends long enough to count.** Reaching a dead end's end must take at least 5 mm more than entering it, measured from where it can be entered (with a corner radius, where the T's bar meets it; at radius 0, the junction). The generator draws the shortest dead end long enough for `maze.end_tol_m`, and redraws a route too short for it. A tolerance too long for the longest dead end the settings allow (`maze.branch_cells`) is refused, with the largest that would work, both before Start and live. The trial itself counts an end only 5 mm past where the arm came onto that path.
- **Holding the arm to it** (`free_move.rail_axis: maze`): the equilibrium is projected onto the edge of the maze the arm is on, near where it was, never onto the whole maze, so a push cannot jump the arm through a wall onto a neighbouring corridor. Dead ends, the start and the goal are walls.
- **The area** (`maze.left_m`, `right_m`, `depth_m`) is checked at start-up with Free Move's box posture check, and its lowest row against the floor, so any maze drawn inside it is safe without solving it again.
- **`maze.seed` 0** is today's maze for this monkey, from the date and the monkey, like Foraging's environment. The node and the dashboard's drawing use the same monkey ID, as typed.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `goal` | Within `maze.end_tol_m` of the end of the route | Yes | Reward cue, with the juice only: reward tone (800 Hz, 0.8 s); whole ring white until the arm leaves | Success; then the snatch |
| `response_timeout` | No goal within `response_timeout_sec` of the go | No | Ring dark; no tone | Failure; then the snatch |
| `early_touch` | Hand on the apple before the go | No | Early-touch tone (220 Hz, 0.8 s); yellow flashes | Failure; a quick park and a penalty wait |
| `smartpad_mismatch` | The cabinet does not report the required stiffness profile, checked before the go | No | | Aborted; the arm holds at park until **Stop** |
| `safety_trip`, `stop_requested`, `paused`, `arm_lost` | A runaway limit, **Stop**, **Pause** or [the arm lost](../../README.md#arm-lost) | No; **Stop** also cancels pulses not yet sent | | Aborted |
| `go_cue_failed` | The ring or the tone not confirmed within 0.25 s | No | | Aborted; the arm stays at the start |
| `park_mismatch` (a phase, before trial 1) | The run's first move refused: the measured elbow bends the other way from the maze's park, or is within 10° of straight | No | | No trial starts; the arm holds where the SmartPad app left it until **Stop** |

## Variants

None. There is one maze, generated from the `maze` block (`free_move_orchestrator`, `free_move.rail_axis: maze`); its layout is set from the front page, live between trials, and with `maze.seed` 0 it changes with the day. The fixed six-rail maze that was once a second tab is archived, with its page: [archive/legacy_tasks/docs/tasks/maze.md](../../archive/legacy_tasks/docs/tasks/maze.md).

## Settings to know

**Before the first session**

- Start the SmartPad app with the maze selected on the dashboard. Its dialog must show **Park: Elbow positive** (the dashboard's checklist calls it **Park pose**; it is the app's one park, so **Choose manually** does not ask). The app stays alive across runs (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)): if it holds other settings, **Start** waits for **Use** on the SmartPad. An older app, or one the dashboard cannot hear, makes the run refuse its first move instead.
- The monkey's profile sets the feel, the timing and the reward. Tune the feel in Free Move and save it to the profile first. The area the maze may use (`maze.left_m`, `maze.right_m`, 0.12 m; `maze.depth_m`, 0.105 m) is per run and checked at start-up; 0.105 m down keeps the apple about 3 cm above the floor. The Per-run tab offers only the SmartPad profile the trial guard requires ("Z lock 2500, X/Y 1000, rot 120").

**Between sessions, as he learns** (all live, from the next trial)

- **Turns on the route** (`maze.turns`, 0 = one straight rail) and **Forks (T junctions)** (`maze.forks`, at most (turns + 1) / 2): the maze's complexity. A setting that cannot make a maze in the area is refused with the reason.
- **Corner radius** (`maze.corner_radius_m`, 0.015 m; 0 = sharp corners) and **Room at the head of each T** (`maze.junction_room`, needs a radius above 0).
- **Maze (0 = today's)** (`maze.seed`): 0 is today's maze for this monkey, the same all day. **New maze** and **Today's maze** on the Task view set it; the number shown repeats a maze later.
- **Grid cell** (`maze.cell_m`, 0.035 m) and **Longest dead end** (`maze.branch_cells`, 2 cells).
- **Elastic** (`free_move.spring.enabled`, `stiffness_n_per_m`, off): harder to push the farther the apple is from the start, measured along the path (a dead end through its junction). With a return speed, a let-go apple goes back along the path and stops at the first fork behind it, in the middle of the T's bar under the stem, where both exits are open and equally hard to push into. With `maze.junction_room` a let-go anywhere in the open area goes there too. With the room off, a let-go on one of the two curves goes back up to the end of the stem instead, and coming out of a dead end on to the bar marks `maze_route`, as when he pushes it there himself. At corner radius 0 the fork is a single point and it stops there. See [The elastic](free-move.md#the-elastic).

**Live, during a run**

- The layout settings above, **Goal tolerance** (`maze.end_tol_m`, 0.01 m; refused if too long for the dead ends), the feel, the quiet window, **Time to respond** and the hold before the snatch (`force_release.snatch_after_sec`, 0.5 s). The area is not live.
- The tones and the go, reward and early-touch colours are the standard cues, shown read-only under **Fixed**; `audio_cue.enabled` (live) mutes every tone.

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move (handling, the feel tuned and saved to the profile), then Cued Reaches on a rail, so that pushing the apple along a rail is familiar.
2. **First sessions,** with `maze.turns` 0 or 1 and `maze.forks` 0: a route with no choice.
3. **More turns, then forks,** between sessions or live, as he reaches the goal reliably.
4. **Learning within a day:** with a new maze each day, compare the first and last three searches in `sessions.csv` (`t_goal_first3_s` against `t_goal_last3_s`, `dead_ends_first3` against `dead_ends_last3`).

No criterion is set. If he stalls, `farthest_route_m` on time-outs shows where along the route he stops.

## Before the first session

Do these without a monkey, from `kuka test`, with the chair empty.

- [ ] The tool's load data are current for the mounted end effector (root README, [Tool Load Data](../../README.md#tool-load-data-payload-calibration)): wrong load data bias the force the arm reads from his push, and can get the handover at the maze's park refused (next check).
- [ ] Start the SmartPad app with the maze selected: its dialog shows **Park: Elbow positive**, the arm goes to the maze's park in position control, and ROS takes over there with no external-torque refusal. The log says "First move: the arm is on this task's side of the elbow", and the first move is short.
- [ ] With the app holding other settings (e.g. Free Move's Uniform 1000), select the maze and **Start**: nothing launches until **Use** on the SmartPad; nothing moves, and the run starts by itself. **Keep current** instead: nothing moves or launches.
- [ ] The cues: the go tone 1500 Hz, the reward tone 800 Hz and the early-touch tone 220 Hz, each 0.8 s; the reward ring solid white, not the board's saved pattern; a time-out silent with the ring dark.
- [ ] With `reward_pulse.count` 3, press **Stop** just after a reward: the remaining pulses do not fire, the trial's sidecar shows `issued` and `cancelled`, and `trials.csv` shows `reward_bursts` `1/3`. With **Pause** instead, all three fire while the arm parks.
- [ ] **Calibrate** (chair empty) completes and is saved, then at **Start** the area passes the start-up check and session 1 starts with that calibration (the log names it).
- [ ] With `maze.turns` 1 to 2, try `maze.corner_radius_m` 0, 0.01, 0.02 and 0.03 (live, between trials) and compare how the corners feel.
- [ ] At a fork, the head of the T is felt and both sides are easy to take, with `maze.junction_room` off and on.
- [ ] With `maze.forks` 1 and the room on, push along the T's bar into the dead end: `maze_branch` is marked on entry and `dead_end` only near its end.
- [ ] Leaning on a wall moves nothing, and an untouched apple stays where it is.
- [ ] The maze drawn on the Task view matches what you feel; the goal gives the reward tone, the white ring and the reward pulse; 0.5 s later the arm leaves for park at the quick-retreat speed, whether or not you hold on, and the ring goes dark as it leaves.
- [ ] A time-out: no tone, the ring dark, then the same 0.5 s hold and snatch.

## Running a session

- **Before Start**, with the chair empty: **Calibrate** in the top bar's Set-up step measures the resting force at this start pose (the arm goes there, holds still about 4 s and parks: the [tare calibration](free-move.md#the-pre-task-calibration)). Keep hands off. One calibration serves every task with the same start pose and stiffness profile for 12 h (the work day), so tasks can then be switched with the monkey in. **Start** refuses without one.
- **The Task view** draws the maze in force, as he faces it, with its route length, turns, forks, corners and maze number, and any change queued for the next trial. The Arm view draws it with the arm in it.
- **The status card** reads **In the maze**, **In a dead end**, **At the end of a dead end**, then **Goal reached and rewarded** or **Time up**, then **Outcome cue. The arm leaves in a moment** and **Moving to park (snatch)**.
- **First move refused** (phase `park_mismatch`; pill **Refused**): the arm's elbow bends the other way from the maze's park, or is nearly straight, so the run's first move would cross a straight elbow. No trial starts and the arm stays where the SmartPad app left it. Press **Stop**, restart the SmartPad app with the maze selected on the dashboard, then **Start** again. (The current app normally asks for **Use** at **Start** instead, so this means an older app or one the dashboard cannot hear.) A **Stop** or **Pause** before the first move also holds the arm there.
- **SmartPad profile wrong** (`smartpad_mismatch`): the arm holds at park with the reason in the log. Press **Stop**, select the profile on the SmartPad, and start again.
- **No valid robot state. Quiet window waiting (check FRI)** (`quiet_state_wait`): the quiet window counts only fresh, valid readings and waits until they come back (`quiet_state_ok`). Check FRI; **Stop** or **Pause** ends the trial.
- **Go cue not confirmed** (`go_cue_failed`): the log says which part (the ring or the tone) and at which stage, with what to check, and the arm stays at the start: press **Stop**.
- **Pause**, not **Stop**, for a break. A Stop and a new Start the same day still give the same maze with `maze.seed` 0. **Stop** cancels any reward pulse not yet sent; **Pause** lets an earned reward finish while the arm parks.

No problems recorded yet with a monkey.

## Data

Events: `armed`, then `maze_branch` k, `dead_end` k and `maze_route` k for each dead end visited, then `goal` or `response_timeout`, `snatch_wait` (the hold, s), `snatch`. Recordings made before 2026-12-04 have `release_wait`, `released` in place of the last two. A quiet window that lost the robot state adds `quiet_state_wait` and `quiet_state_ok`.

Per sample: the equilibrium's offset and the force that moved it (`eq_dx`, `eq_dy`, `eq_dz`, `f_adm_x`, `f_adm_y`, `f_adm_z`), `maze_path` (0 = the route, k = dead end k) and `maze_s` (how far along it, m), and the apple's force sensor (`end_effector.fsr_rate_hz` 100).

The sidecar's `maze` holds the layout the trial ran on (the settings, the seed, the route and the dead ends); `maze_result` holds what he did (goal, time to it from the go, dead ends entered and reached, path length, the farthest point along the route). Each reward in the sidecar's `rewards` keeps its scheduled `count` and a `burst` id; a burst that **Stop** cut short also gets `issued` (pulses sent) and `cancelled`, written back to the trial that earned it.

In `trials.csv`, `reward_pulses`, `reward_ms` and `n_rewards` count pulses actually sent, `reward_bursts` gives sent/scheduled per reward (for example `1/3` when **Stop** cut a three-pulse reward after its first pulse), and `reward_gap_ms` the gap between pulses. The `trials.csv` and `sessions.csv` columns the maze adds are in the reference below.

## Code

- [`helpers/maze_gen.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/maze_gen.py): the layout from the settings, and holding the arm to it (no ROS; tested in [`test_maze_gen.py`](../../sinthlab_bringup/test/test_maze_gen.py)).
- [`actions/maze_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/maze_monitor.py): the trial's events and result.
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py) and [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the motion and the trial.
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `MazeTables`: the table columns.
- [`test_end_tolerance.py`](../../sinthlab_bringup/test/test_end_tolerance.py): the dead ends and the goal against `maze.end_tol_m`.
- [`helpers/standard_cues.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the go, reward and early-touch cues, the same in every task (checked in [`test_standard_cues.py`](../../sinthlab_bringup/test/test_standard_cues.py)).
- [`actions/park_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/park_move.py) and [`helpers/smartpad_link.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/smartpad_link.py), `first_move_check`: the run's first move and the elbow check before it.
- [`helpers/experiment_control.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/experiment_control.py): the reward scheduler (bursts, **Stop** cancelling), tested in [`test_reward_burst.py`](../../sinthlab_bringup/test/test_reward_burst.py).

### Why the maze sits where it does

The start is the end-effector pose at about (0.38, 0.01, 1.03) m (`move_to_start.target_joint_position`), and the maze hangs below it.

- **The start posture.** The arm holds the tool's orientation while the apple moves, and translating while holding orientation costs far more in some arm postures than others. The start reaches its end-effector pose with the elbow flipped from the obvious solution, which puts the cost of sideways motion at ‖q̇‖ about 2.5 instead of 19.8 (6-D condition number 10 instead of 45). In the other posture the maze is heavy exactly where it should be free.
- **Reach.** Holding the tool's orientation, the arm covers −0.40 to +0.40 m sideways and −0.35 to +0.20 m up and down from the start, but as a trapezoid: full width low down, only ±0.10 m sideways at +0.20 m. Vertical room is scarce; sideways room is plentiful.
- **Below the start.** Climbing is hard twice over. The gravity compensation leaves a constant residual of about 5.5 N downward, so climbing fights it; and the cost of vertical motion is 3.4 low down (0.15 m below the start) but 8.6 near the top (0.15 m above it), 2.5 times the sideways cost there. So the maze hangs below the start and every vertical leg goes down. The area's depth (`maze.depth_m`, 0.105 m) keeps the apple about 3 cm above the 0.88 m floor.
- **The runaway stop** (`free_move_safety`) is a backstop: the FRI velocity guard only neutralises the command and does not end the trial. It does not remove the need for correct gravity compensation.

## Open questions and history

- Open: the tool's load data. On 2026-12-02, ROS taking over at the elbow-positive park read 2.2 Nm on A2 at rest, over the StateGuard's external-torque limit of 2 Nm at the time, and was refused. Since #39 every maze run hands over there, and since 2026-12-04 both stacks run the limit at 4.0 Nm ([install step](../../README.md#fri-torque-limit)), so the handover passes. Whether the tool's load data explain the 2.2 Nm at rest is for Navin to check.
- Open: where the maze sits in training, and the criterion for adding turns and forks.
- 2026-12-11 (Zach, 2026-12-07): the go cue stays lit until the reach starts, in every task but Foraging (`ring_cue.off_at: move`, now a standard cue: fixed, and checked by CI in every task YAML), so a monkey who looked away still sees it and green comes to mean go. It used to go dark at the go tone here.
- 2026-12-05: **Fixed rails** (`maze`, Navin Modi's six-rail maze on the CLIK fixture) archived with Apple Pluck and Restricted Plane; the generated maze is the only maze (Zach). The full earlier page, both variants, is [archive/legacy_tasks/docs/tasks/maze.md](../../archive/legacy_tasks/docs/tasks/maze.md).
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04, #40: the reward tone starts with the reward pulse in every task: the reward itself starts it, just before it sends the pulse, so the tone and the valve's click come together (Zach).
- 2026-12-04: page updated for the merges below.
- 2026-12-04, #25: the snatch in every free-move task (Zach). The maze no longer waits for release: it holds `force_release.snatch_after_sec` (0.5 s) after the outcome, then parks at the quick-retreat speed, a time-out included. `snatch_wait` and `snatch` replace `release_wait` and `released`; `force_release.snatch` and the release settings are gone.
- 2026-12-04, #37: the standard cues in every task (Zach): go 1500 Hz, 0.8 s, green (it was 0.5 s in the maze); reward 800 Hz, 0.8 s, the whole ring white; early touch 220 Hz, 0.8 s, yellow flashes. A time-out is silent.
- 2026-12-04, #29: reaching a dead end's end takes at least 5 mm more than entering it. Dead ends are drawn long enough for `maze.end_tol_m`, a tolerance too long is refused, and `maze.end_tol_m` is checked live.
- 2026-12-04, #39: the SmartPad app hands over at the task's own park, with the park as a sixth setting (**Park pose**); the maze's is elbow positive (design approved by Zach). Before the first move ROS compares the measured A4 with the park and refuses the move (`park_mismatch`) when the arm is on the other side or within 10° of straight.
- 2026-12-04, #34: **Stop** cancels every pending reward pulse, through one scheduler; **Pause** does not cancel (Zach, 2026-12-03). `trials.csv` gains `reward_bursts` and `reward_gap_ms`.
- 2026-12-04, #30: the quiet window counts only fresh, valid robot-state readings (`quiet_state_wait`, `quiet_state_ok`).
- 2026-12-04, #32: the Per-run tab offers only the SmartPad profile the trial guard requires.
- 2026-12-04, #33: the monkey ID is passed to ROS as typed, so today's maze on the node uses the same ID as the dashboard's drawing.
- 2026-12-03: page written from the README and the code.
- 2026-12-01: the generated maze added, on the free-move node (Zach). Every fork made a T, after a first version whose dead ends left a straight leg tangentially and could not be felt on the rig; a bar across the head of each rounded T, and `maze.junction_room`; the apple's force sensor recorded.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `maze_gen`

| | |
|---|---|
| Dashboard | Routes › Maze |
| Parameter file | [`maze_gen.yaml`](../../sinthlab_bringup/config/maze_gen.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=maze_gen` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 56 live, 67 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Turns on the route | `maze.turns` | `2` | 0 – 8 | Live | how many times the route to the goal turns: its complexity (0 = one straight rail) |
| Forks (T junctions) | `maze.forks` | `0` | 0 – 6 | Live | how many dead ends: each fork is a T where the route turns from down to sideways and the dead end goes the other way (at most (turns + 1) / 2) |
| Corner radius [m] (0 = sharp) | `maze.corner_radius_m` | `0.015` | 0 – 0.05 | Live | every corner and branch is an arc of this radius; 0 = sharp corners and T junctions; below cell_m [m] |
| Room at the head of each T | `maze.junction_room` | `true` |  | Live | true = the head of each T (the area its two arcs and the bar enclose) is open to move about in, so neither choice feels constrained; needs corner_radius_m > 0 |
| Maze (0 = today's) | `maze.seed` | `0` | 0 – 1e+12 | Live | which maze: 0 = today's (from the date and the monkey); any other number always gives the same maze |
| Grid cell [m] | `maze.cell_m` | `0.035` | 0.02 – 0.08 | Live | the grid the rails run on: every straight leg is a whole number of cells [m] |
| Longest dead end [cells] | `maze.branch_cells` | `2` | 1 – 4 | Live | a dead end is at most this many cells long |
| Goal tolerance [m] | `maze.end_tol_m` | `0.01` | 0.003 – 0.03 | Live | this close to the end of the route counts as the goal (and to a dead end's end as reaching it) [m] |
| Elastic: harder farther from the start | `free_move.spring.enabled` | `false` |  | Live | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| Elastic stiffness [N/m] | `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| Elastic return speed [m/s] | `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | Live | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go *Shown while `free_move.spring.enabled` is on.* |

#### From the monkey's profile

These come from the selected monkey's profile, which overrides the YAML default shown here. The `test` subject uses the YAML.

| Profile field | Sets | YAML default | When |
|---|---|---|---|
| Damping (`feel.damping_ns_per_m`) | `free_move.damping_ns_per_m` | `50.0` | Live |
| Force threshold (`feel.deadband_n`) | `free_move.deadband_n` | `2.5` | Live |
| Top speed (`feel.max_speed_mps`) | `free_move.max_speed_mps` | `0.35` | Live |
| Acceleration limit (`feel.accel_limit_mps2`) | `free_move.accel_limit_mps2` | `4.0` | Live |
| Light-push range (`feel.low_force_n`) | `free_move.low_force_n` | `10.0` | Live |
| Light-push damping (`feel.low_force_damping_ns_per_m`) | `free_move.low_force_damping_ns_per_m` | `100.0` | Live |
| Quiet window (`pacing.quiet_window_sec`) | `quiet_window_sec` | `0.5` | Live |
| Guard the quiet window (`pacing.quiet_gate_enabled`) | `quiet_gate.enabled` | `true` | Live |
| Guard: movement (`pacing.quiet_move_m`) | `quiet_gate.move_m` | `0.03` | Live |
| Guard: force (`pacing.quiet_force_n`) | `quiet_gate.force_n` | `5.0` | Live |
| Guard: time-out (`pacing.quiet_penalty_sec`) | `quiet_gate.penalty_sec` | `5.0` | Live |
| Time to respond (`pacing.response_timeout_sec`) | `response_timeout_sec` | `30.0` | Live |
| Valve open (`reward.pulse_ms`) | `reward_pulse.pulse_ms` | `500` | Live |
| Pulses (`reward.count`) | `reward_pulse.count` | `1` | Live |
| Gap between pulses (`reward.gap_ms`) | `reward_pulse.gap_ms` | `300` | Live |

<details>
<summary>All live settings (56)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `quiet_gate.enabled` | `true` |  | End the trial if an early touch crosses the movement or force threshold |
| `quiet_gate.move_m` | `0.03` | 0.005 – 0.2 | Displacement that ends the trial during the quiet window [m] |
| `quiet_gate.force_n` | `5.0` | 1 – 50 | Change in force that ends the trial during the quiet window [N] |
| `quiet_gate.penalty_sec` | `5.0` | 0 – 120 | Extra wait at park after an early touch [s], in addition to move_to_park.hold_sec |
| `quiet_gate.flashes` | `2` | 0 – 5 | how many flashes on an early touch, with the low tone; 0 = no visual cue |
| `quiet_gate.flash_sec` | `0.15` | 0.05 – 1 | each flash is on this long, then off this long [s] |
| `quiet_ramp.enabled` | `false` |  | on = after_trials trials in a row that reach the go cue add step_sec; an early touch takes back_sec off |
| `quiet_ramp.step_sec` | `0.1` | 0.01 – 2 | how much the window grows after each streak [s] |
| `quiet_ramp.after_trials` | `3` | 1 – 50 | trials in a row without an early touch before it grows |
| `quiet_ramp.back_sec` | `0.1` | 0 – 2 | how much an early touch shortens it [s]; 0 = never shorter |
| `quiet_ramp.min_sec` | `0.3` | 0 – 60 | never shorter than this [s] |
| `quiet_ramp.max_sec` | `2.0` | 0.1 – 60 | never longer than this [s] |
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Use 0 to run until Stop. With a timed session, the next session starts automatically. |
| `maze.turns` | `2` | 0 – 8 | how many times the route to the goal turns: its complexity (0 = one straight rail) |
| `maze.forks` | `0` | 0 – 6 | how many dead ends: each fork is a T where the route turns from down to sideways and the dead end goes the other way (at most (turns + 1) / 2) |
| `maze.corner_radius_m` | `0.015` | 0 – 0.05 | every corner and branch is an arc of this radius; 0 = sharp corners and T junctions; below cell_m [m] |
| `maze.cell_m` | `0.035` | 0.02 – 0.08 | the grid the rails run on: every straight leg is a whole number of cells [m] |
| `maze.branch_cells` | `2` | 1 – 4 | a dead end is at most this many cells long |
| `maze.seed` | `0` | 0 – 1e+12 | which maze: 0 = today's (from the date and the monkey); any other number always gives the same maze |
| `maze.junction_room` | `true` |  | true = the head of each T (the area its two arcs and the bar enclose) is open to move about in, so neither choice feels constrained; needs corner_radius_m > 0 |
| `maze.end_tol_m` | `0.01` | 0.003 – 0.03 | this close to the end of the route counts as the goal (and to a dead end's end as reaching it) [m] |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, 118.5]` |  | park pose A1..A7 [deg] (live: first used at the next park); A7 close to the start's 120, so the cable hangs at the bottom at park too (Zach, at the rig 2026-12-15); must equal PARK_DEG in LbrImpedanceControlServer.java |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch, a snatch or a cued wrong end only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
| `free_move.damping_ns_per_m` | `50.0` | 3 – 200 | Damping [N s/m]. Lower values make the arm easier to move. Below about 40 N s/m, it can oscillate. |
| `free_move.deadband_n` | `2.5` | 0 – 15 | Forces below this threshold are ignored [N]. Use 0 to disable the threshold. |
| `free_move.max_speed_mps` | `0.35` | 0.02 – 0.5 | cap on how fast the arm can be moved [m/s] |
| `free_move.accel_limit_mps2` | `4.0` | 0 – 10 | the arm's speed may change at most this fast [m/s^2] (0 -> 0.3 m/s in 0.08 s) |
| `free_move.force_filter_tau_sec` | `0.03` | 0 – 0.5 | low-pass on the force reading [s]; larger = smoother, but its lag destabilises the loop |
| `free_move.trail_m` | `0.005` | 0 – 0.03 | while pushed harder than low_force_n, the equilibrium is never more than this behind the arm along the push (spring &lt;= K \* trail) [m] |
| `free_move.low_force_n` | `10.0` | 0 – 30 | below this force the damping rises toward low_force_damping_ns_per_m [N] |
| `free_move.low_force_damping_ns_per_m` | `100.0` | 40 – 300 | the damping at the threshold (deadband_n) [N s/m]; = damping_ns_per_m turns this off |
| `free_move.tare_sec` | `1.0` | 0.2 – 5 | resting force is measured this long at the start of each session, then subtracted [s] |
| `free_move.tare_tol_n` | `2.0` | 0 – 10 | a resting force this far from the run's usual one (the median of the last tares) is a hand on the apple: use the usual one instead; 0 = off [N] |
| `free_move.spring.enabled` | `false` |  | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | the trial's time limit from the go cue [s] (the monkey's profile sets it); no goal by then: no reward, then the snatch to park (force_release.snatch_after_sec) |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.lit` | `["all"]` |  | the whole ring; all, or directions (up, right, down, left) |

</details>

<details>
<summary>All per-run settings (67)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Z lock 2500, X/Y 1000, rot 120"` | `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `experiment` | `"maze_gen"` |  | Maze, generated: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `maze.left_m` | `0.12` | 0 – 0.25 | the area: how far the maze may reach to the left of the start (base -Y) [m]. Per-run |
| `maze.right_m` | `0.12` | 0 – 0.25 | the area: how far to the right (base +Y) [m]. Per-run |
| `maze.depth_m` | `0.105` | 0.02 – 0.15 | the area: how far below the start [m]. Per-run |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 118.5]` |  | start pose, joint angles A1..A7 [deg]; A7 118.5 hangs the end effector's wires at 6 o'clock, seen from the chair (Zach, at the rig 2026-12-15) |
| `move_to_start.joint_move_tolerance` | `0.03` |  | Maximum joint error at the target [rad] |
| `move_to_start.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_start.cartesian_move_tolerance` | `0.03` |  | EE within this of the target counts as physically arrived [m] |
| `move_to_start.move_to_pos_v_max` | `[40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]` | 5 – 90 | peak joint speed [deg/s] |
| `move_to_start.move_to_pos_a_max` | `2.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_start.move_to_pos_j_max` | `5.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_start.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_start.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_start.physical_arrival_timeout_sec` | `0.0` |  | Wait this long for the measured arm position to reach the target [s]. Use 0 for no timeout. |
| `move_to_park.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_park.joint_move_tolerance` | `0.15` |  | Maximum joint error at the target [rad] |
| `move_to_park.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_park.cartesian_move_tolerance` | `0.05` |  | Maximum distance from the park target at arrival [m] |
| `move_to_park.move_to_pos_v_max` | `[60.0, 60.0, 60.0, 60.0, 60.0, 60.0, 60.0]` | 5 – 90 | peak joint speed, per joint [deg/s] |
| `move_to_park.move_to_pos_a_max` | `4.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_park.move_to_pos_j_max` | `20.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from where the SmartPad app left the arm (per-run); a first move across the straight elbow is refused, not slowed |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `free_move.jacobian_damping` | `0.1` |  | damping of the Jacobian inverse: larger = steadier, but reads a push weaker and more bent |
| `free_move.tare_max_n` | `10.0` |  | a resting force above this means someone touched it: keep the previous tare [N] |
| `free_move.leash_m` | `0.03` |  | the equilibrium never runs more than this ahead of the arm (force &lt;= K \* leash) [m] |
| `free_move.smartpad_stiffness_n_per_m` | `1000.0` |  | X stiffness of the required six-axis SmartPad profile; 0 disables the check [N/m] |
| `free_move.rail_axis` | `"maze"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | the generated maze's rails in the frontal plane (helpers/maze_gen.py). Per-run |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the maze bounds the motion) |
| `free_move_safety.max_speed_mps` | `1.5` |  | abort if the EE moves faster than this [m/s]: about twice the fastest hand push recorded (0.79 m/s, 5 samples in a row), so a monkey pushing harder still passes |
| `free_move_safety.speed_trip_samples` | `5` |  | consecutive over-speed samples needed to trip (filters single-sample noise) |
| `free_move_safety.state_timeout_sec` | `0.5` |  | Stop if no robot state arrives within this time [s]. Normally lbr_state arrives every 10 ms. Use 0 to disable. |
| `free_move_safety.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `free_move_safety.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `tare_calibration.enabled` | `true` |  | false = measure it in each trial's quiet window instead (checked with free_move.tare_tol_n) |
| `tare_calibration.source` | `"saved"` | `saved` · `saved_or_here` · `here` | saved = the newest Calibrate for this start pose and stiffness profile, and refuse to start without one; saved_or_here = else calibrate at Start; here = always calibrate at Start |
| `tare_calibration.max_age_h` | `12.0` | 0.1 – 24 | a saved calibration counts for this long after it was measured: one per work day [h] |
| `tare_calibration.hold_sec` | `4.0` | 1 – 30 | how long the arm holds at the start pose, untouched [s] |
| `tare_calibration.settle_sec` | `1.0` | 0 – 10 | the first part of the hold, while the arm settles, is not used [s] |
| `tare_calibration.steady_n` | `1.5` | 0.3 – 10 | every 0.25 s of the reading must stay this close to its mean, else it was touched: pause, Resume redoes it [N] |
| `tare_calibration.wait_for_resume` | `true` |  | after a calibration at Start: true = hold at park until Resume (bring the monkey in first); false = start the first trial at once |
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |
| `ring_cue.led0_deg` | `266.5` | -360 – 360 | the ring map, seen from the chair at the start pose: the angle of pixel 0's leading edge, where the pixel numbers start (0 = his right, 90 = up; helpers/ring_map.py; docs/tasks/cued-reaches.md, "The rails and the ring"); 150 at A7 2, turned +116.5 with A7 to 118.5 |
| `ring_cue.clockwise` | `true` |  | the ring map: true when the pixel numbers run clockwise as he sees the ring |
| `ring_cue.arc_deg` | `90.0` | 6 – 180 | the ring map: how wide a direction's arc is, centred on its direction [deg] (90 = a quarter of the ring; 6-180) |

</details>

<details>
<summary>Columns this task adds to trials.csv and sessions.csv</summary>

**trials.csv**

- `seed`: the maze's seed (the same all session unless changed)
- `turns`: turns on the route
- `forks`: dead ends off the route
- `corner_radius_m`: the corners' radius (0 = sharp) [m]
- `route_len_m`: the route's length, start to goal [m]
- `goal`: 1 = reached the goal (rewarded), 0 = not (time-out), blank = no search (early touch, abort)
- `t_goal_s`: the goal, from the go cue [s]
- `n_dead_ends`: dead ends entered this trial (wrong turns)
- `dead_ends`: the dead ends entered, in order (their number)
- `path_m`: the hand's path length in the maze [m]
- `farthest_route_m`: the farthest point reached along the route [m] (progress on a time-out)

**sessions.csv**

- `t_goal_first3_s`: median, from the go cue to the goal, the run's first 3 [s]
- `t_goal_last3_s`: median, from the go cue to the goal, the run's last 3 [s]
- `dead_ends_first3`: mean dead ends entered per search, the run's first 3
- `dead_ends_last3`: mean dead ends entered per search, the run's last 3
- `pct_goal`: searches that reached the goal [%]
- `n_searches`: trials with a search (not early touches or aborts)
- `seed`: the maze's seed (first trial)

</details>
<!-- END GENERATED: reference -->

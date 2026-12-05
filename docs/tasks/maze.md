# Maze

Push the apple along felt rails to the goal. Generated: a new maze each day, one reward.

**Status:** To confirm. Fixed rails was developed on the rig by Navin Modi from 2026-06; Generated is in `main` since 2026-12-01; no monkey sessions are recorded in the repository and the checks below are not yet dated (2026-12-04).

## At a glance

- **What it measures:** finding the way through a maze by touch alone. He pushes the apple along rails in the plane facing him, from the start at the top to the goal below, and chooses a way at each fork. Nothing shows the layout.
- **One trial:** after the go cue he pushes the apple along the rails, sideways and down, to the goal.
- **Juice:** **Generated**: once, at the goal. **Fixed rails**: at the goal, and at the first visit to each of the two forks (`reward_pulse.maze_checkpoints`). Every reward comes with the reward cue: the 800 Hz tone and the whole ring white.
- **Variants:** **Generated** (`maze_gen`, the default tab): a maze drawn from a few numbers, new each day, on the free-move node. **Fixed rails** (`maze`, Navin Modi's): one six-rail maze, on its own node. Chosen per run.
- **Where it sits:** a task of its own under Experiments. **Generated** starts with the feel saved in the monkey's profile, so tune it in Free Move first.
- **Arm:** both start with the end effector at about (0.38, 0.01, 1.03) m, the apple level toward him; the maze hangs below. SmartPad "Z lock 2500, X/Y 1000, rot 120", damping 0.7, elbow 30. Both park with the elbow positive: start the SmartPad app with the maze selected on the dashboard, or the run refuses its first move.
- **After the outcome:** **Generated** snatches: the arm holds 0.5 s, then leaves for park whether or not he lets go. **Fixed rails** is the one task that still waits for the hand to let go before it parks.

## The trial

Before trial 1, the SmartPad app has left the arm at the maze's park (elbow positive), and ROS checks the arm's measured elbow (A4) before its first move. If the elbow bends the other way, or is within 10° of straight, the move is refused and no trial starts ([Running a session](#running-a-session)).

1. **Park, then the start.** The arm waits at park for `move_to_park.hold_sec` (2 s), moves to the start pose (`at_start`) and hands over to the CLIK (`fixture_active`).
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s; guarded, see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch tone (220 Hz, 0.8 s), yellow flashes, no juice, a quick park and a penalty wait. The window counts only fresh, valid robot-state readings; without them it waits (`quiet_state_wait`, then `quiet_state_ok`).
3. **The go.** The whole ring lights green for about 0.3 s, then goes dark as the go tone plays (`cue_go`; 1500 Hz, 0.8 s, the same in every task: root README, [The cues](../../README.md#the-cues-the-same-in-every-task)). The response clock starts: `armed` in **Generated**, `maze_armed` in **Fixed rails**.

**Generated** (the free-move admittance on the maze's rails):

4. **The search.** The arm moves at the push, but along a rail only the force along it counts, so leaning on a wall does nothing. Within 2 cm of a junction or a sharp corner the whole push in the plane counts, and at a junction the arm carries on into the branch he pushes toward. Every vertical leg goes down, never up.
5. **A fork** is a T: the leg he comes down ends in a wall and he must push left or right. A push straight into the head of the T is held there. With `maze.junction_room` the head of the T is an open area he can move about in. Entering dead end k marks `maze_branch` k, reaching its end `dead_end` k (at least 5 mm further in than where he entered it), and coming back out `maze_route` k. A dead end costs time; nothing else.
6. **The goal**, within `maze.end_tol_m` (1 cm) of the route's end: `goal`. With the reward pulse on (`reward_pulse.enabled`), the reward pulse, the reward tone (800 Hz, 0.8 s) and the whole ring white. The arm holds where it is for `force_release.snatch_after_sec` (0.5 s; `snatch_wait`), then leaves for park at the quick-retreat speed (`move_to_park.early_touch_speed_scale`, 1.25), taking the apple from his hand whether or not he lets go (`snatch`). The ring goes dark as the arm leaves; the reward tone plays on.
7. **No goal** within `response_timeout_sec` (30 s) of the go: `response_timeout`, no tone, ring dark; then the same 0.5 s hold and snatch.

**Fixed rails** (the CLIK fixture, Navin's):

4. **The rails come on at the go.** For `virtual_fixtures.anchor_settle_sec` (3 s) the fixture follows the arm, so it can settle under its own weight; it then anchors the whole maze on where the arm rests. The rails, the forks and the goal all hang off that anchor.
5. **The rails.** Six zero-width rails in the plane facing him (a = sideways, b = up and down, offsets from the anchor in metres). He slides along a rail and can only turn where two rails meet; a push off a rail stretches the cabinet spring back onto it.

   ```
   a (m):    -0.150    -0.075    0.000     +0.075
   b  0.000                        S---------+
                                             |
   b -0.055    +---------1-------------------+
               |         |
   b -0.110    +---------2-------------------G
   ```

   S is the start, G the goal, 1 and 2 the forks. The choice is where to go down: at fork 1 (the short route, 0.49 m) or at the far left (0.64 m). There are no dead ends.
6. **A fork** reached for the first time this trial (within 2 cm): `checkpoint` k (0 = fork 1, 1 = fork 2). With `reward_pulse.maze_checkpoints` (on by default) and the reward pulse on, the reward pulse, the reward tone (800 Hz, 0.8 s) and the whole ring white for 1 s; with either off, the fork is only marked. Fork and goal rewards are queued so their pulses never overlap, and each reward tone starts with its own pulse: a fork then the goal soon after play two tones, one after the other, each with its drop. From the go, the apple buzzes harder as it nears a fork not yet passed or the goal (`haptic.*`, from 6 cm).
7. **The goal**, within 1.5 cm of G: `goal`. With the reward pulse on, the reward pulse, the reward tone and the whole ring white for 1 s. The fixture stops, the arm holds, and it parks once the hand force stays below 3 N for 1 s (`release_wait`, `released`).
8. **No goal** within `response_timeout_sec` (30 s) of `maze_armed`: `response_timeout`, no tone, ring dark; then the same release wait and park.

In both, the runaway stop (speed above 1.5 m/s for 5 samples, the floor, no robot state for 0.5 s; **Fixed rails** also more than 0.3 m from the start) ends the trial as `safety_trip` and parks at once, with no cue, no hold and no release wait. The [floor](../../README.md#the-floor--a-height-the-end-effector-never-goes-below) (0.88 m) is about 3 cm below the lowest row. **Stop** cancels every reward pulse not yet sent (the rest of a burst, a queued fork reward) and no reward is given after it; **Pause** lets an earned reward finish while the arm parks.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `goal` | The end of the route (**Generated**: within `maze.end_tol_m`; **Fixed rails**: within `goal_radius`) | Yes, with `reward_pulse.enabled` | Reward cue, with the juice only: reward tone (800 Hz, 0.8 s); whole ring white (**Generated**: until the arm leaves; **Fixed rails**: 1 s) | Success; then the snatch (**Generated**) or the release wait (**Fixed rails**) |
| `checkpoint` (**Fixed rails**) | First visit to a fork in the trial | Yes, with `reward_pulse.maze_checkpoints` | Reward cue, with the juice only: reward tone; whole ring white for 1 s | Not an outcome: the trial goes on |
| `response_timeout` | No goal within `response_timeout_sec` of the go | No | Ring dark; no tone | Failure; then the snatch (**Generated**) or the release wait (**Fixed rails**) |
| `early_touch` | Hand on the apple before the go | No | Early-touch tone (220 Hz, 0.8 s); yellow flashes | Failure; a quick park and a penalty wait |
| `smartpad_mismatch` (**Generated**) | The cabinet does not report the required stiffness profile, checked before the go | No | | Aborted; the arm holds at park until **Stop** |
| `safety_trip`, `stop_requested`, `paused` | A runaway limit, **Stop** or **Pause** | No; **Stop** also cancels pulses not yet sent | | Aborted |
| `go_cue_failed` | The ring or the tone not confirmed within 0.25 s | No | | Aborted; the arm stays at the start |
| `park_mismatch` (a phase, before trial 1) | The run's first move refused: the measured elbow bends the other way from the maze's park, or is within 10° of straight | No | | No trial starts; the arm holds where the SmartPad app left it until **Stop** |

## Variants

| Tab | Node | How the arm is held to the rails | The layout | Juice | After the outcome | Monkey profile |
|---|---|---|---|---|---|---|
| **Generated** (default) | `free_move_orchestrator`, `free_move.rail_axis: maze` | The admittance moves the equilibrium along the rail he is on, at the push | From the `maze` block, live between trials; with `maze.seed` 0 a new maze each day | Goal | Holds 0.5 s, then the snatch | Applies |
| **Fixed rails** | `maze_orchestrator` | The equilibrium is his position projected onto the rail; off it, the cabinet spring pulls him back | Six rails in `maze_params.yaml`, per run; 22.5 × 11 cm | Each fork, and the goal | Waits for the hand to let go | Does not apply |

The tab is chosen before **Start** and holds for the run. Use **Generated** for daily sessions: the layout's complexity is set from the front page and it changes with the day. **Fixed rails** is the same maze every day. Its **Fixture** (`virtual_fixture_profile`) also offers two diagnostic rungs, `free_plane` and `single_line`, for working out why the maze feels heavy ([Diagnostic ladder](#diagnostic-ladder)).

### Generated: the layout and the rails

- **The route** is a staircase on the grid (`maze.cell_m`): straight legs alternately sideways and down, never up, because climbing fights the arm's gravity residual. So it cannot cross itself. Every fork is a T: where the route comes down and turns sideways, a dead end goes sideways the other way.
- **The head of a rounded T** has a straight bar joining the two exits through the grid point, so coming back out of a dead end he carries straight on without going back round the curve. With `maze.junction_room` (on by default) the area the two arcs and the bar enclose is open: inside it the apple goes wherever it is pushed, and it leaves by whichever rail it is pushed across. It is exactly the area between rails already there, so it adds no way through the maze, and its size follows the corner radius (none at radius 0). While the arm is in it, the `maze_branch` and `maze_route` marks stay with the path it came from. The Task view shades each room.
- **Dead ends long enough to count.** Reaching a dead end's end must take at least 5 mm more than entering it, measured from where it can be entered (with a corner radius, where the T's bar meets it; at radius 0, the junction). The generator draws the shortest dead end long enough for `maze.end_tol_m`, and redraws a route too short for it. A tolerance too long for the longest dead end the settings allow (`maze.branch_cells`) is refused, with the largest that would work, both before Start and live. The trial itself counts an end only 5 mm past where the arm came onto that path.
- **Holding the arm to it** (`free_move.rail_axis: maze`): the equilibrium is projected onto the edge of the maze the arm is on, near where it was, never onto the whole maze, so a push cannot jump the arm through a wall onto a neighbouring corridor. Dead ends, the start and the goal are walls.
- **The area** (`maze.left_m`, `right_m`, `depth_m`) is checked at start-up with Free Move's box posture check, and its lowest row against the floor, so any maze drawn inside it is safe without solving it again.
- **`maze.seed` 0** is today's maze for this monkey, from the date and the monkey, like Foraging's environment. The node and the dashboard's drawing use the same monkey ID, as typed.

## Settings to know

**Before the first session**

- **Both:** start the SmartPad app with the maze selected on the dashboard. Its dialog must show **Park: Elbow positive (maze, rails, Free Move, other tasks)** (the dashboard's checklist calls it **Park pose**; with **Choose manually** it is the sixth question). The app stays alive across runs (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)): if it holds the elbow-negative park (it last served Apple Pluck or Restricted Plane), **Start** waits for **Use** on the SmartPad, which moves the arm to the maze's park first. An older app, or one the dashboard cannot hear, makes the run refuse its first move instead.
- **Generated:** the monkey's profile sets the feel, the timing and the reward. Tune the feel in Free Move and save it to the profile first. The area the maze may use (`maze.left_m`, `maze.right_m`, 0.12 m; `maze.depth_m`, 0.105 m) is per run and checked at start-up; 0.105 m down keeps the apple about 3 cm above the floor. The Per-run tab offers only the SmartPad profile the trial guard requires ("Z lock 2500, X/Y 1000, rot 120").
- **Fixed rails:** the geometry is per run, in `maze_params.yaml`. After any edit run `check_maze.py` ([Changing or extending the maze](#changing-or-extending-the-maze)), and keep `config/clik_nullspace_maze.yaml` equal to the start pose. `reward_pulse.maze_checkpoints` (per run) turns the juice at the forks, and with it the reward cue there, on or off.

**Between sessions, as he learns** (**Generated**; all live, from the next trial)

- **Turns on the route** (`maze.turns`, 0 = one straight rail) and **Forks (T junctions)** (`maze.forks`, at most (turns + 1) / 2): the maze's complexity. A setting that cannot make a maze in the area is refused with the reason.
- **Corner radius** (`maze.corner_radius_m`, 0.015 m; 0 = sharp corners) and **Room at the head of each T** (`maze.junction_room`, needs a radius above 0).
- **Maze (0 = today's)** (`maze.seed`): 0 is today's maze for this monkey, the same all day. **New maze** and **Today's maze** on the Task view set it; the number shown repeats a maze later.
- **Grid cell** (`maze.cell_m`, 0.035 m) and **Longest dead end** (`maze.branch_cells`, 2 cells).

**Live, during a run**

- **Generated:** the layout settings above, **Goal tolerance** (`maze.end_tol_m`, 0.01 m; refused if too long for the dead ends), the feel, the quiet window, **Time to respond** and the hold before the snatch (`force_release.snatch_after_sec`, 0.5 s). The area is not live.
- **Fixed rails:** **Rail assist (+) / drag (−)** (`virtual_fixtures.rail_lead_sec`, 0.03 s): above 0 makes moving along a rail lighter, below 0 adds a drag that grows with speed; the walls are unchanged. Also `haptic.*`, the quiet window and **Time to respond**. The rails, the forks and the goal are not live.
- **Both:** the tones and the go, reward and early-touch colours are the standard cues, shown read-only under **Fixed**; `audio_cue.enabled` (live) mutes every tone.

### Fixed rails: tuning the feel

The aim is effortless movement along a rail and a firm wall across it. Along a rail the spring exerts no force by design (the equilibrium is his position projected onto the rail), so what he feels there is lag, damping and the orientation lock. The levers, in the order worth trying:

1. **`virtual_fixtures.rail_lead_sec`** (**Rail assist (+) / drag (−)**, live): aims the equilibrium slightly ahead of the arm along its rail, cancelling the tracking lag that reads as drag (stiffness × speed × lag pulls back). +0.01 to +0.03 is lighter (at 0.2 m/s, +0.03 is about 6 N of assist); the cap is +0.05, beyond which the arm starts to pull itself along; below 0 adds a drag that grows with speed. It never acts across a rail and never leads by more than 2 cm.
2. **Damping ratio** (SmartPad: 0.1, 0.2, 0.3, 0.7, 1.0): felt as a drag that grows with speed. Lower is lighter; check that the walls and the return do not ring. At 0.1 and 0.2 the elbow's damping stays at 0.3, Sunrise's minimum for it.
3. **Rotational stiffness** (rot 120 in the maze profile): the biggest lever on how heavy guiding feels even when moving slowly. The rails are all translational, so it costs nothing in fixture fidelity, only a little more tool twist (watch the apple's angle). Holding the orientation while translating is the expensive motion. To try another value, add a profile to `LbrImpedanceControlServer.java` and `helpers/stiffness_profiles.py`.
4. **Null-space (elbow) stiffness** (SmartPad: 30, 15, 5 Nm/rad): moving the flange moves the elbow too, so this is felt as a steady resistance. Lower is lighter, but watch that the elbow does not swing.
5. **Y/Z stiffness:** how firmly he is held on a rail. Raise it if the rails feel mushy.

What is left at the lightest settings is the arm's own inertia and drive friction (about 23 kg of links) and the walls catching the part of a push that is not exactly along the rail. To tell them apart, move along one rail at a steady speed and watch `ros2 topic echo /lbr/force_torque_broadcaster/wrench --field wrench.force` (it reads 0 below 2 N): a drag that grows with speed is lag or damping; a push-back even when moving slowly is the orientation lock or gravity. `analysis/maze_drag.py` makes the same split from a recording, and the [Diagnostic ladder](#diagnostic-ladder) shows which part of the maze adds it. If a free direction feels heavy whatever you do, suspect the start posture ([Why the maze sits where it does](#why-the-maze-sits-where-it-does)).

The profile's axes are the flange's, not the base's: Sunrise refers the impedance to the commanded frame. At the start the flange Z (the tool axis) points along base +X, so Z 2500 locks the axis toward him and the cabinet holds the plane in hardware, while flange X and Y (about vertical and sideways) at 1000 hold the arm on the rails. No uniform profile works: 400 made the walls mushy, 3000 made everything heavy.

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move (handling, the feel tuned and saved to the profile), then a rail task such as Restricted Move, so that pushing the apple along a rail is familiar.
2. **First sessions, Generated,** with `maze.turns` 0 or 1 and `maze.forks` 0: a route with no choice.
3. **More turns, then forks,** between sessions or live, as he reaches the goal reliably.
4. **Learning within a day:** with a new maze each day, compare the first and last three searches in `sessions.csv` (`t_goal_first3_s` against `t_goal_last3_s`, `dead_ends_first3` against `dead_ends_last3`).

No criterion is set. If he stalls, `farthest_route_m` on time-outs shows where along the route he stops.

## Before the first session

Do these without a monkey, from `kuka test`, with the chair empty.

**Both**

- [ ] The tool's load data are current for the mounted end effector (root README, [Tool Load Data](../../README.md#tool-load-data-payload-calibration)): wrong load data make the arm sink further on the free axes, shift the whole **Fixed rails** maze, and can get the handover at the maze's park refused (next check).
- [ ] Start the SmartPad app with the maze selected: its dialog shows **Park: Elbow positive**, the arm goes to the maze's park in position control, and ROS takes over there with no external-torque refusal. The log says "First move: the arm is on this task's side of the elbow", and the first move is short.
- [ ] After an Apple Pluck run (the app holds the elbow-negative park), select the maze and **Start**: nothing launches until **Use** on the SmartPad; the arm then crosses to the maze's park high over the base, and the run starts by itself. **Keep current** instead: nothing moves or launches.
- [ ] The cues: the go tone 1500 Hz, the reward tone 800 Hz and the early-touch tone 220 Hz, each 0.8 s; the reward ring solid white, not the board's saved pattern; a time-out silent with the ring dark.
- [ ] With `reward_pulse.count` 3, press **Stop** just after a reward: the remaining pulses do not fire, the trial's sidecar shows `issued` and `cancelled`, and `trials.csv` shows `reward_bursts` `1/3`. With **Pause** instead, all three fire while the arm parks.

**Generated**

- [ ] **Calibrate** (chair empty) completes and is saved, then at **Start** the area passes the start-up check and session 1 starts with that calibration (the log names it).
- [ ] With `maze.turns` 1 to 2, try `maze.corner_radius_m` 0, 0.01, 0.02 and 0.03 (live, between trials) and compare how the corners feel.
- [ ] At a fork, the head of the T is felt and both sides are easy to take, with `maze.junction_room` off and on.
- [ ] With `maze.forks` 1 and the room on, push along the T's bar into the dead end: `maze_branch` is marked on entry and `dead_end` only near its end.
- [ ] Leaning on a wall moves nothing, and an untouched apple stays where it is.
- [ ] The maze drawn on the Task view matches what you feel; the goal gives the reward tone, the white ring and the reward pulse; 0.5 s later the arm leaves for park at the quick-retreat speed, whether or not you hold on, and the ring goes dark as it leaves.
- [ ] A time-out: no tone, the ring dark, then the same 0.5 s hold and snatch.

**Fixed rails**

- [ ] `check_maze.py` passes on the YAML in use.
- [ ] Up the diagnostic ladder (`free_plane`, `single_line`, `maze`), the feel gets heavier only where expected.
- [ ] Each fork gives the reward tone, the whole ring white for 1 s and the reward pulse, once per trial; with `reward_pulse.maze_checkpoints` off, none of the three.
- [ ] Reach fork 2 and the goal in quick succession: both reward tones play, one after the other, and the pulses do not overlap.
- [ ] After the go, leave the apple for 3 s, then follow the route: the forks and the goal fire where the diagram puts them.
- [ ] After the goal or a time-out, the arm holds until you let go, then parks.

## Running a session

**Generated**

- **Before Start**, with the chair empty: **Calibrate** in the top bar (under the monkey) measures the resting force at this start pose (the arm goes there, holds still about 4 s and parks: the [tare calibration](free-move.md#the-pre-task-calibration)). Keep hands off. One calibration serves every task with the same start pose and stiffness profile for 12 h (the work day), so tasks can then be switched with the monkey in. **Start** refuses without one.
- **The Task view** draws the maze in force, as he faces it, with its route length, turns, forks, corners and maze number, and any change queued for the next trial. The Arm view draws it with the arm in it.
- **The status card** reads **In the maze**, **In a dead end**, **At the end of a dead end**, then **Goal reached and rewarded** or **Time up**, then **Outcome cue. The arm leaves in a moment** and **Moving to park (snatch)**.
- **SmartPad profile wrong** (`smartpad_mismatch`): the arm holds at park with the reason in the log. Press **Stop**, select the profile on the SmartPad, and start again.
- **Pause**, not **Stop**, for a break. A Stop and a new Start the same day still give the same maze with `maze.seed` 0.

**Fixed rails**

- **At Start**, the arm makes one short move to park, from where the SmartPad app left it (`move_to_park.first_move_speed_scale`, 0.5), then trial 1 begins at once (no calibration, no wait for **Resume**): have the monkey in place first, or **Pause** until he is.
- **The status card** reads **Navigating maze**, then **Waiting for release** after the goal or a time-out: the arm parks only once the apple is let go.
- **Where he is on the rails:** set `virtual_fixtures.debug_log_enabled` for a line per half second (a, b, on which rail, or how far off it). The checkpoint monitor's own log (`checkpoint_monitor.debug_log_enabled`, on) gives the distance to each fork and the goal.
- **Heavy along the rails:** the levers, in order, are under [Fixed rails: tuning the feel](#fixed-rails-tuning-the-feel): `rail_lead_sec` first.

**Both**

- **First move refused** (phase `park_mismatch`; pill **Refused**): the arm's elbow bends the other way from the maze's park, or is nearly straight, so the run's first move would cross a straight elbow. No trial starts and the arm stays where the SmartPad app left it. Press **Stop**, restart the SmartPad app with the maze selected on the dashboard, then **Start** again. (The current app normally asks for **Use** at **Start** instead, so this means an older app or one the dashboard cannot hear.) A **Stop** or **Pause** before the first move also holds the arm there.
- **No valid robot state. Quiet window waiting (check FRI)** (`quiet_state_wait`): the quiet window counts only fresh, valid readings and waits until they come back (`quiet_state_ok`). Check FRI; **Stop** or **Pause** ends the trial.
- **Go cue not confirmed** (`go_cue_failed`): the log says so and the arm stays at the start: press **Stop**.
- **Stop** cancels any reward pulse not yet sent, including a queued fork reward; **Pause** lets an earned reward finish while the arm parks.

No problems recorded yet with a monkey.

### Diagnostic ladder

If **Fixed rails** feels wrong, change **Fixture** (`virtual_fixture_profile`, per run) to isolate the cause. No code change is needed: a rail spanning the whole workspace has no walls, and a long thin one is a line.

| Fixture | What it is | What it tests |
|---|---|---|
| `free_plane` | One huge corridor, no reachable wall | The plane lock, the stiffness and the tracking, with the maze removed |
| `single_line` | One corridor, long in Y, ±2 cm in Z | Adds one pair of walls |
| `maze` | The real maze | The full geometry |

Work up the ladder and stop at the first rung that feels wrong.

## Data

**Generated.** Events: `armed`, then `maze_branch` k, `dead_end` k and `maze_route` k for each dead end visited, then `goal` or `response_timeout`, `snatch_wait` (the hold, s), `snatch`. Recordings made before 2026-12-04 have `release_wait`, `released` in place of the last two. Per sample: the equilibrium's offset and the force that moved it (`eq_dx`, `eq_dy`, `eq_dz`, `f_adm_x`, `f_adm_y`, `f_adm_z`), `maze_path` (0 = the route, k = dead end k) and `maze_s` (how far along it, m), and the apple's force sensor (`end_effector.fsr_rate_hz` 100). The sidecar's `maze` holds the layout the trial ran on (the settings, the seed, the route and the dead ends); `maze_result` holds what he did (goal, time to it from the go, dead ends entered and reached, path length, the farthest point along the route). `trials.csv` and `sessions.csv` columns are in the reference below.

**Fixed rails.** Events: `fixture_active`, `cue_go`, `maze_armed`, `checkpoint` k, then `goal` or `response_timeout`, `release_wait`, `released` (root README, [Maze](../../README.md#maze)). Per sample: `rel_a`, `rel_b` (offsets from the anchor), `corridor`, `off_rail`, `rail_dist` and `rail_nearest` ([Maze only](../../README.md#maze-only)). The sidecar's `maze_geometry` keeps the rails as they were. This variant adds no columns to `trials.csv`: time to the goal is `outcome_latency_s`. `analysis/maze_drag.py` splits the resistance felt along a rail into lag, damping and inertia, from a recording.

**Both.** A quiet window that lost the robot state adds `quiet_state_wait` and `quiet_state_ok`. Each reward in the sidecar's `rewards` keeps its scheduled `count` and a `burst` id; a burst that **Stop** cut short also gets `issued` (pulses sent) and `cancelled`, written back to the trial that earned it. In `trials.csv`, `reward_pulses`, `reward_ms` and `n_rewards` count pulses actually sent, `reward_bursts` gives sent/scheduled per reward (for example `1/1 1/1 1/1` for two forks and the goal), and `reward_gap_ms` the gap between pulses.

## Code

**Generated**

- [`helpers/maze_gen.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/maze_gen.py): the layout from the settings, and holding the arm to it (no ROS; tested in [`test_maze_gen.py`](../../sinthlab_bringup/test/test_maze_gen.py)).
- [`actions/maze_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/maze_monitor.py): the trial's events and result.
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py) and [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the motion and the trial.
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `MazeTables`: the table columns.
- [`test_end_tolerance.py`](../../sinthlab_bringup/test/test_end_tolerance.py): the dead ends and the goal against `maze.end_tol_m`.

**Fixed rails**

- [`orchestrators/maze_orchestrator.py`](../../sinthlab_bringup/orchestrators/maze_orchestrator.py): the trial.
- [`actions/move_in_maze.py`](../../sinthlab_bringup/sinthlab_bringup/actions/move_in_maze.py): the rails, built on Restricted Plane's fixture.
- [`actions/checkpoint_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/checkpoint_monitor.py): the forks and the goal.
- [`actions/haptic_guidance.py`](../../sinthlab_bringup/sinthlab_bringup/actions/haptic_guidance.py): the buzz.
- [`diagnostics/check_maze.py`](../../sinthlab_bringup/diagnostics/check_maze.py): checks the geometry, offline.
- [`actions/force_release_waiter.py`](../../sinthlab_bringup/sinthlab_bringup/actions/force_release_waiter.py): the wait for the hand to let go.

**Both**

- [`helpers/standard_cues.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the go, reward and early-touch cues, the same in every task (checked in [`test_standard_cues.py`](../../sinthlab_bringup/test/test_standard_cues.py)).
- [`actions/park_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/park_move.py) and [`helpers/smartpad_link.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/smartpad_link.py), `first_move_check`: the run's first move and the elbow check before it.
- [`helpers/experiment_control.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/experiment_control.py): the reward scheduler (bursts, the fork queue, **Stop** cancelling), tested in [`test_reward_burst.py`](../../sinthlab_bringup/test/test_reward_burst.py).

### Why the maze sits where it does

This is **Fixed rails**; **Generated** uses the same start and the same reasoning.

- **The start posture.** The rails hold the tool's orientation, and translating while holding orientation costs far more in some arm postures than others. The start reaches its end-effector pose with the elbow flipped from the obvious solution, which puts the cost of sideways motion at ‖q̇‖ about 2.5 instead of 19.8 (6-D condition number 10 instead of 45). In the other posture the maze is heavy exactly where it should be free.
- **Reach.** Holding the tool's orientation, the arm covers a = −0.40 to +0.40 m sideways and b = −0.35 to +0.20 m up and down from the start, but as a trapezoid: full width low down, only a = ±0.10 m at b = +0.20. Vertical room is scarce; sideways room is plentiful.
- **Below the start.** Climbing is hard twice over. The gravity compensation leaves a constant residual of about 5.5 N downward, so climbing fights it; and the cost of vertical motion is 3.4 low down (b = −0.15) but 8.6 near the top (b = +0.15), 2.5 times the sideways cost there. So the rows are at b = 0, −0.055 and −0.11 m, every vertical leg is descended, and the maze is 22.5 × 11 cm. Across it every joint stays at least 18 deg from its limit (A6 nearest), σ_min stays at least 0.12, and guiding costs up to 3.4 sideways and 7.7 vertically. The lowest row puts the apple bottom at about 0.91 m, above the 0.88 m floor.
- **Relative to the start, anchored on the settled pose.** The rails, forks and goal are offsets from the start (`corridor_frame: relative`, `relative_to_start: true`), so changing `move_to_start` moves the whole maze. They hang off the measured pose once the arm has settled (`anchor_on_measured: true`, `anchor_settle_sec` 3 s): a free axis carries no restoring force, so the arm sinks under its own weight (about 4 cm on the bare flange, then it stops); anchored on the command, the maze would sit that far overhead and the forks would be missed. Wrong tool load data make the sink larger and bias every vertical leg.
- **The walls hold.** The fixture latches onto the rail being travelled and hands over only to a rail that touches it, so a hard push mid-rail cannot make an unrelated rail nearest and drag the arm through a wall. A fork is cued only where a turn is a real choice: forced corners, and the middle of the single rail down from fork 1 to fork 2, get none. The gap on the b = 0 row between a = −0.075 and 0 is what stops a straight run to the goal.
- **The runaway stop** (`maze_safety`) is a backstop: the FRI velocity guard only neutralises the command and does not end the trial. It does not remove the need for correct gravity compensation.

### Changing or extending the maze

**Fixed rails** is configuration only: everything is in `sinthlab_bringup/config/maze_params.yaml`, relative to the start. The rails are four parallel arrays under the `maze` profile, one entry per rail (a = Y sideways, b = Z up and down, offsets from the start in metres; `restricted_axis: x`):

```yaml
#                R1     R2     R3   ...
corridor_a_min: [ 0.00,  0.15, -0.30, ...]
corridor_a_max: [ 0.30,  0.15,  0.30, ...]
corridor_b_min: [ 0.00, -0.15, -0.15, ...]
corridor_b_max: [ 0.00,  0.00, -0.15, ...]
```

| Rule | Why |
|---|---|
| No key twice in one block | YAML keeps the last one, so the file says one thing and ROS loads another |
| Every rail a line: `b_min == b_max` (horizontal) or `a_min == a_max` (vertical) | Width in both is an open box, not a rail |
| The four `corridor_*` arrays the same length, and `checkpoint_x/y/z/radius` too | They are read by position |
| The start (0, 0) on a rail | Otherwise the arm begins pinned against a wall |
| Rails touch to form junctions | Rails that don't touch can't be crossed between |
| Every checkpoint and the goal on a rail, with X offset 0 (on the locked plane) | Off the rails it can never be reached |
| `maze_safety.max_displacement_m` beyond the farthest rail point | Otherwise the runaway stop fires mid-trial |
| Within the reach above | Otherwise the arm cannot get there holding the tool's orientation |

Keep two things in step. `config/clik_nullspace_maze.yaml`'s `nullspace_desired_configuration` must equal `move_to_start.target_joint_position`: the CLIK matches only the end-effector pose and resolves the arm's redundant seventh joint toward that posture, so a mismatch holds the right pose in the wrong arm shape. And `checkpoint_monitor.relative_to_start` and the fixture's `corridor_frame` must both be relative, or both absolute, or the forks land in the wrong place relative to the walls. After moving the start, re-check the reach and the orientation-constrained cost of the free directions: a bad posture makes guiding heavy, and reach alone does not show it.

Check the geometry before touching the robot:

```bash
# reach checks need a generated URDF (once per shell)
xacro $(ros2 pkg prefix lbr_description)/share/lbr_description/urdf/iiwa7/iiwa7.xacro > /tmp/iiwa7.urdf
export IIWA7_URDF=/tmp/iiwa7.urdf
ros2 run sinthlab_bringup check_maze.py
```

It checks every rule above, duplicate keys first (a duplicate parses cleanly, so every other check would pass on values ROS does not load). It then solves points along each rail holding the tool's orientation and reports the sideways cost (the shipped maze: median 2.7, max 2.8). It exits non-zero on a failure, so it works in CI; without the URDF or `optas` the kinematic checks are skipped with a note.

To make it harder, add rails (junctions, dead ends, loops), not width. Length is cheap along a and expensive along b. A deliberate gap between two collinear rails, as on the b = 0 row, forces the long way round; without gaps a grid of rails is an open field.

## Open questions and history

- Open (Navin): in **Fixed rails** the rails come on at the go and anchor 3 s later. Until then the fixture follows the arm, so a monkey who pushes at once is not on rails, and the maze anchors wherever he has moved the apple. Earlier documentation described the settle as coming before the go cue. Which is intended?
- Open: should **Fixed rails** snatch too? It is now the only task that waits for the hand to let go (`ForceReleaseWaiter`); #25 kept it and asked.
- Open: the tool's load data. On 2026-12-02, ROS taking over at the elbow-positive park read 2.2 Nm on A2 at rest, over the StateGuard's external-torque limit of 2 Nm at the time, and was refused. Since #39 every maze run hands over there, and since 2026-12-04 both stacks run the limit at 4.0 Nm ([install step](../../README.md#fri-torque-limit)), so the handover passes. Whether the tool's load data explain the 2.2 Nm at rest is for Navin to check.
- Open: **Fixed rails** has no `trials.csv` columns of its own (forks passed, path length); they are only in the trial files.
- Open: where the maze sits in training, and the criterion for adding turns and forks.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04, #40: the reward tone starts with the reward pulse in every task: the reward itself starts it, just before it sends the pulse, so the tone and the valve's click come together (Zach). In **Fixed rails** a goal reached while a fork's reward is still running gets its tone when its own pulse goes.
- 2026-12-04: page updated for the merges below.
- 2026-12-04, #25: the snatch in every free-move task (Zach). **Generated** no longer waits for release: it holds `force_release.snatch_after_sec` (0.5 s) after the outcome, then parks at the quick-retreat speed, a time-out included. `snatch_wait` and `snatch` replace `release_wait` and `released`; `force_release.snatch` and the release settings are gone. **Fixed rails** still waits for release.
- 2026-12-04, #37: the standard cues in every task (Zach): go 1500 Hz, 0.8 s, green (it was 0.5 s in **Generated**, 1.5 s in **Fixed rails**); reward 800 Hz, 0.8 s, the whole ring white; early touch 220 Hz, 0.8 s, yellow flashes. In **Fixed rails** the reward tone and a 1 s white ring replace the fork tone (1800 Hz) and the goal tone (2200 Hz), and play only when the reward is given; the time-out tone (800 Hz) is gone, so a time-out is silent in both. This settles the earlier question of 800 Hz being the goal tone in one variant and the time-out tone in the other. Reward tones are never dropped.
- 2026-12-04, #29: reaching a dead end's end takes at least 5 mm more than entering it. Dead ends are drawn long enough for `maze.end_tol_m`, a tolerance too long is refused, and `maze.end_tol_m` is checked live.
- 2026-12-04, #39: the SmartPad app hands over at the task's own park, with the park as a sixth setting (**Park pose**); the maze's is elbow positive (design approved by Zach). Before the first move ROS compares the measured A4 with the park and refuses the move (`park_mismatch`) when the arm is on the other side or within 10° of straight, in both variants.
- 2026-12-04, #34: **Stop** cancels every pending reward pulse, through one scheduler that also spaces the fork rewards of **Fixed rails**; **Pause** does not cancel (Zach, 2026-12-03). `trials.csv` gains `reward_bursts` and `reward_gap_ms`.
- 2026-12-04, #30: the quiet window counts only fresh, valid robot-state readings (`quiet_state_wait`, `quiet_state_ok`), in both variants.
- 2026-12-04, #32: **Generated**'s Per-run tab offers only the SmartPad profile its trial guard requires.
- 2026-12-04, #33: the monkey ID is passed to ROS as typed, so today's maze on the node uses the same ID as the dashboard's drawing.
- 2026-12-03: page written from the README and the code.
- 2026-12-01: **Generated** added, on the free-move node (Zach). Every fork made a T, after a first version whose dead ends left a straight leg tangentially and could not be felt on the rig; a bar across the head of each rounded T, and `maze.junction_room`; the apple's force sensor recorded.
- 2026-11-25: haptic guidance and the force sensor in **Fixed rails** (Navin).
- 2026-11-24: juice at the forks (`reward_pulse.maze_checkpoints`) and synchronized go cues; one reward cue in every task, the whole ring white (Zach).
- 2026-10-20: the current, smaller maze (six rails, two forks), a new start height, and the CLIK's `clik_dt` changed to reduce resistance along the rails (Navin).
- 2026-09-30: `rail_lead_sec`, the ease of moving along a rail (Navin).
- 2026-08-28: the rails made lines rather than corridors; the maze anchored on the arm's settled, measured pose (Navin).
- 2026-08-24: back to the CLIK controller; the diagnostic profiles `free_plane` and `single_line` (Navin).
- 2026-07-15: the maze made relative to the start; the runaway stop added (Navin).
- 2026-06-10: first version of the maze (Navin).

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML, then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### Generated (`maze_gen`)

| | |
|---|---|
| Dashboard | Experiments › Maze › Generated |
| Parameter file | [`maze_gen.yaml`](../../sinthlab_bringup/config/maze_gen.yaml) |
| Launch file | [`iiwa7_maze_gen.launch.py`](../../sinthlab_bringup/launch/iiwa7_maze_gen.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 55 live, 64 per-run |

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
<summary>All live settings (55)</summary>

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
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]` |  | park pose A1..A7 [deg] (live: first used when the next trial ends) |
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
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | the trial's time limit from the go cue [s] (the monkey's profile sets it); no goal by then: no reward, then the snatch to park (force_release.snatch_after_sec) |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | Cabinet address for pulse commands (UDP port 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | Time each pulse stays high [ms], from 10 to 5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse at the goal (event goal); a time-out, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"go"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[0, 1, 2, 3]` | 0 – 3 | the whole ring, 0-3 |

</details>

<details>
<summary>All per-run settings (64)</summary>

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
| `move_to_start.target_joint_position` | `[1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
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

- `n_searches`: trials with a search (not early touches or aborts)
- `pct_goal`: searches that reached the goal [%]
- `t_goal_first3_s`: median time to the goal, first 3 such trials [s]
- `t_goal_last3_s`: median time to the goal, last 3 such trials [s]
- `dead_ends_first3`: mean dead ends entered, first 3 searches
- `dead_ends_last3`: mean dead ends entered, last 3 searches
- `seed`: the maze's seed (first trial)

</details>

### Fixed rails (`maze`)

| | |
|---|---|
| Dashboard | Experiments › Maze › Fixed rails |
| Parameter file | [`maze_params.yaml`](../../sinthlab_bringup/config/maze_params.yaml) |
| Launch file | [`iiwa7_maze.launch.py`](../../sinthlab_bringup/launch/iiwa7_maze.launch.py) |
| Orchestrator node | `maze_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Does not apply: the YAML and today's edits only. |
| Settings | 40 live, 93 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Time to respond [s] | `response_timeout_sec` | `30.0` | 2 – 600 | Live | maze not solved within this long after the go cue -> the trial ends [s] |
| Quiet window [s] | `quiet_window_sec` | `0.5` | 0 – 60 | Live | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| Rail assist (+) / drag (−) [s] | `virtual_fixtures.rail_lead_sec` | `0.03` | -0.15 – 0.05 | Live | along-rail lead [s]: + easier (assist), - harder (drag), 0 off. 0.03 cancels most of the ~70 ms CLIK + FRI latency |
| Fixture | `virtual_fixture_profile` | `"maze"` | `free_plane` · `maze` · `single_line` | Per-run | which block under virtual_fixtures is active |

<details>
<summary>All live settings (40)</summary>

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
| `response_timeout_sec` | `30.0` | 2 – 600 | maze not solved within this long after the go cue -> the trial ends [s] |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[-3.6, 45.0, -3.6, 95.0, 0.7, 90.0, -15.7]` |  | park pose A1..A7 [deg] (live: first used when the next trial ends) |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at experiment start and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.enabled` | `true` |  | Enable juice at the goal and at checkpoints if configured |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `haptic.enabled` | `true` |  | off = no buzz |
| `haptic.min_pct` | `30` | 0 – 100 | strength as the goal comes within ramp_start_m [%] -- a coin ERM needs some drive to spin at all |
| `haptic.max_pct` | `100` | 0 – 100 | strength at ramp_full_m and closer [%] |
| `haptic.ramp_start_m` | `0.06` | 0.005 – 0.3 | the buzz starts this far from the goal [m] |
| `haptic.ramp_full_m` | `0.0` | 0 – 0.1 | full strength this close to the goal [m] |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = no visual cues at all |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `visual_cue.colours.timeout` | `[0, 0, 0, 0]` | 0 – 255 | timed out (end) -- dark: no reward, so no reward cue |
| `virtual_fixtures.rail_lead_sec` | `0.03` | -0.15 – 0.05 | along-rail lead [s]: + easier (assist), - harder (drag), 0 off. 0.03 cancels most of the ~70 ms CLIK + FRI latency |

</details>

<details>
<summary>All per-run settings (93)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Z lock 2500, X/Y 1000, rot 120"` | `Uniform 100` · `Uniform 400` · `Uniform 1000` · `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the fixture works in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link the fixture constrains |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.4, 45.1, 1.1, 49.2, 0.6, 90.5, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
| `move_to_start.joint_move_tolerance` | `0.03` |  | Maximum joint error at the target [rad] |
| `move_to_start.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_start.cartesian_move_tolerance` | `0.03` |  | EE position tolerance [m] to consider the move arrived |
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
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `reward_pulse.maze_checkpoints` | `true` |  | Deliver juice once per checkpoint on its first visit each trial |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |
| `checkpoint_monitor.update_rate` | `100` |  | Action loop rate [Hz] |
| `checkpoint_monitor.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `checkpoint_monitor.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `checkpoint_monitor.relative_to_start` | `true` |  | checkpoint and goal coordinates are offsets from the anchored start |
| `checkpoint_monitor.checkpoint_x` | `[0.0, 0.0]` |  | checkpoint X, one entry per checkpoint [m] |
| `checkpoint_monitor.checkpoint_y` | `[-0.075, -0.075]` |  | checkpoint Y, one entry per checkpoint [m] |
| `checkpoint_monitor.checkpoint_z` | `[-0.055, -0.11]` |  | checkpoint Z, one entry per checkpoint [m] |
| `checkpoint_monitor.checkpoint_radius` | `[0.02, 0.02]` |  | reward when the EE comes within this of the checkpoint [m] |
| `checkpoint_monitor.goal_x` | `0.0` |  | goal X [m] |
| `checkpoint_monitor.goal_y` | `0.075` |  | goal Y [m] |
| `checkpoint_monitor.goal_z` | `-0.11` |  | goal Z [m] |
| `checkpoint_monitor.goal_radius` | `0.015` |  | the goal is reached within this distance [m] |
| `checkpoint_monitor.debug_log_enabled` | `true` |  | Enable periodic debug logging for this action |
| `checkpoint_monitor.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `maze_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `maze_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `maze_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `maze_safety.max_displacement_m` | `0.3` |  | abort if the EE gets farther than this from the trial start [m] |
| `maze_safety.max_speed_mps` | `1.5` |  | abort if the EE moves faster than this [m/s]: as Free Move, about twice the fastest hand push recorded (0.79 m/s), so a monkey pushing hard still passes |
| `maze_safety.speed_trip_samples` | `5` |  | consecutive over-speed samples needed to trip (filters single-sample noise) |
| `maze_safety.state_timeout_sec` | `0.5` |  | Stop if no robot state arrives within this time [s]. Normally lbr_state arrives every 10 ms. Use 0 to disable. |
| `maze_safety.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `maze_safety.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `force_release.update_rate` | `100` |  | Action loop rate [Hz] |
| `force_release.release_force_threshold_newton` | `3.0` |  | released when the external force stays below this [N] |
| `force_release.release_duration_sec` | `1.0` |  | ... continuously for this long [s] |
| `force_release.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `force_release.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `virtual_fixture_profile` | `"maze"` | `free_plane` · `maze` · `single_line` | which block under virtual_fixtures is active |
| `virtual_fixtures.max_target_step_m` | `0.05` |  | max move of the commanded equilibrium per tick [m] -- a jerk guard |
| `virtual_fixtures.anchor_settle_sec` | `3.0` |  | wait this long after the fixture starts before anchoring it [s] |
| `virtual_fixtures.anchor_on_measured` | `true` |  | anchor on the measured pose (true) rather than the commanded one |
| `virtual_fixtures.debug_log_enabled` | `false` |  | print where the arm is on the rails (a, b, which rail) periodically |
| `virtual_fixtures.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `virtual_fixtures.free_plane.type` | `"maze"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.free_plane.restricted_axis` | `"x"` | `x` · `y` · `z` | locked base axis (x \| y \| z); the other two stay free |
| `virtual_fixtures.free_plane.corridor_frame` | `"relative"` | `relative` · `absolute` | relative = offsets from the anchored start; absolute = base frame |
| `virtual_fixtures.free_plane.corridor_a_min` | `[-0.2]` |  | a (1st free axis) lower bound, per rail [m] |
| `virtual_fixtures.free_plane.corridor_a_max` | `[0.2]` |  | a (1st free axis) upper bound, per rail [m] |
| `virtual_fixtures.free_plane.corridor_b_min` | `[-0.18]` |  | b (2nd free axis) lower bound, per rail [m] |
| `virtual_fixtures.free_plane.corridor_b_max` | `[0.14]` |  | b (2nd free axis) upper bound, per rail [m] |
| `virtual_fixtures.single_line.type` | `"maze"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.single_line.restricted_axis` | `"x"` | `x` · `y` · `z` | locked base axis (x \| y \| z); the other two stay free |
| `virtual_fixtures.single_line.corridor_frame` | `"relative"` | `relative` · `absolute` | relative = offsets from the anchored start; absolute = base frame |
| `virtual_fixtures.single_line.corridor_a_min` | `[-0.06]` |  | a (1st free axis) lower bound, per rail [m] |
| `virtual_fixtures.single_line.corridor_a_max` | `[0.19]` |  | a (1st free axis) upper bound, per rail [m] |
| `virtual_fixtures.single_line.corridor_b_min` | `[-0.02]` |  | b (2nd free axis) lower bound, per rail [m] |
| `virtual_fixtures.single_line.corridor_b_max` | `[0.02]` |  | b (2nd free axis) upper bound, per rail [m] |
| `virtual_fixtures.maze.type` | `"maze"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.maze.restricted_axis` | `"x"` | `x` · `y` · `z` | locked base axis (x \| y \| z); the other two stay free |
| `virtual_fixtures.maze.corridor_frame` | `"relative"` | `relative` · `absolute` | corridor coords are OFFSETS from the start EE (a=Y, b=Z) |
| `virtual_fixtures.maze.corridor_a_min` | `[0.0, 0.075, -0.15, -0.075, -0.15, -0.15]` |  | a (1st free axis) lower bound, per rail [m] |
| `virtual_fixtures.maze.corridor_a_max` | `[0.075, 0.075, 0.075, -0.075, 0.075, -0.15]` |  | a (1st free axis) upper bound, per rail [m] |
| `virtual_fixtures.maze.corridor_b_min` | `[0.0, -0.055, -0.055, -0.11, -0.11, -0.11]` |  | b (2nd free axis) lower bound, per rail [m] |
| `virtual_fixtures.maze.corridor_b_max` | `[0.0, 0.0, -0.055, -0.055, -0.11, -0.055]` |  | b (2nd free axis) upper bound, per rail [m] |

</details>
<!-- END GENERATED: reference -->

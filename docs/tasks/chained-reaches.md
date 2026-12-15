# Chained Reaches

Two cued reaches per trial at a right angle: the second cue lights at the corner.

**Status:** Built. Tests and demo mode only, not yet run on the rig (2026-12-05).

## At a glance

- **What it trains:** linking two cued reaches into one movement with a turn: the step between [Cued Reaches](cued-reaches.md) (one cued reach per trial) and the [Maze](maze.md) (a felt route with turns and forks, no cues).
- **One trial:** the ring lights one quarter with the go cue; he pushes the apple 5 cm that way, to the corner; there the ring lights a second quarter, a quarter turn from the first; he pushes 5 cm that way to the goal.
- **Juice:** once, at the goal. The reward cue is the 800 Hz tone and the whole ring white; a wrong arm or a wrong leg gets the 400 Hz wrong-choice tone and a dark ring ([standard cues](../../README.md#the-cues-the-same-in-every-task)).
- **Tabs (live):** **Felt L** (an L-shaped rail, one way to go), **Felt T, can correct** (the second leg is the head of a T; the wrong arm does nothing), **Felt T, one choice** (the wrong arm ends the trial), **Free** (no rail; each leg is judged by its direction).
- **Where it sits:** after Cued Reaches (cued reaches on both rails, or Free with **Cued**), before the Maze. The felt T is the Maze's own T junction, with a cue added.
- **Arm:** the free-move node on the CLIK, SmartPad "Z lock 2500, X/Y 1000, rot 120", damping 0.7, elbow 30; the apple held to the plane facing him (`free_move.rail_axis: chain`), in Cued Reaches Free's box, from the same start (5 cm below the maze start); the elbow-positive park. The feel comes from the monkey's profile.
- **Unusual:** the felt track is drawn per trial (the pair decides its shape), so in the felt tabs the apple is held to a different L or T each trial. Climbing legs are included (up, then sideways; sideways, then up), unlike the Maze, which only descends.

## The trial

1. **Park, then the start.** As every free-move task: `trial_start`, the move to the start pose (`at_start`), the admittance (`fixture_active`).
2. **The quiet window**, guarded, as in every task ([The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch is `early_touch`.
3. **The pair.** The first direction and the second (a quarter turn either way) are drawn from the schedule: `target`, e.g. `up-right`. In a felt tab the trial's L or T is built now and the apple is held to it from the go.
4. **The go.** The first direction's arc lights green with the go tone (`cue_go`, then `armed`). With `ring_cue.off_at: move` (the standard in every task but Foraging) it stays lit until the arm has moved 1 cm (`cue_off`).
5. **Leg 1.** Felt: he pushes along the rail. Free: the apple goes `chain.leg_m` (5 cm) from the start; inside `chain.cone_deg` (20°) of the first direction it counts, outside it the trial ends as `reach_wrong`.
6. **The corner.** The second direction's arc lights green (`corner`, its name), and stays lit until the outcome. Felt: this comes 5 mm before the end of leg 1's straight, so in a T he has the cue before he reaches the head. Free: this comes as leg 1 ends.
7. **Leg 2.** Felt L: round the rounded corner and along to the goal. Felt T: the head of the T is open both ways (the Maze's T with its room); he pushes into one arm. Free: leg 2 is measured from the ideal corner (`chain.leg_m` along the first direction), not from where leg 1 ended, so the goal is the same point whatever leg 1's error and always inside the box.
8. **The outcome.** The goal (felt: within `chain.end_tol_m`, 1 cm, of the rail's end; free: leg 2 inside its cone) is `reach`: the reward pulse, the reward tone and the whole ring white. **Felt T, one choice:** the other arm's end is `reach_wrong`. **Felt T, can correct:** the other arm's end is `wrong_end` and nothing else; he can come back along the T's bar and go on to the goal.
9. **Back to park.** The snatch, as every free-move task: the arm holds `force_release.snatch_after_sec` (0.5 s), then parks.
10. **No goal** within `response_timeout_sec` (30 s) of `armed` is `response_timeout`: no tone, the ring dark, then the snatch.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `reach` | The goal, at the end of leg 2 | Yes | Reward tone (800 Hz, 800 ms); whole ring white until the arm leaves | Success |
| `reach_wrong` | **Felt T, one choice:** the other arm's end. **Free:** either leg outside its cone | No | Wrong-choice tone (400 Hz, 800 ms); ring dark; holds 0.5 s, then the snatch; then `wrong_timeout_sec` at park (0 s by default) | Failure |
| `response_timeout` | No goal within `response_timeout_sec` of `armed` | No | No tone; ring dark; holds 0.5 s, then the snatch | Failure |
| `early_touch` | Hand on the apple in the quiet window or during the cue | No | Early-touch tone and flashes; quick park, then `quiet_gate.penalty_sec` | Failure |
| `smartpad_mismatch`, `go_cue_failed`, `safety_trip`, `stop_requested`, `paused`, `arm_lost` | As in every free-move task ([cued-reaches.md](cued-reaches.md#outcomes-and-reward)) | No | Ring dark; the arm parks | Aborted |

`corner` and `wrong_end` are marks, not outcomes: the trial goes on. The argument of `reach` and `reach_wrong` is where the trial ended: the second direction at the goal, the other arm's name in a T, or in Free the direction the wrong leg went: the nearest of the three other than its cue, so a leg 25° off an up cue toward the right is `right`.

## Variants

One experiment, four tabs (`chain.mode`, live: a click applies from the next trial). The legs, the directions and the box are the same in every tab.

| Tab (`chain.mode`) | The apple is held to | At the corner | Wrong way | Use it |
|---|---|---|---|---|
| **Felt L** (`felt_l`, default) | An L: leg 1, a rounded corner, leg 2 | The second cue lights; there is one way on | Not possible | Learning that a reach goes on after the first cue, and that the second cue comes at the corner |
| **Felt T, can correct** (`felt_t_retry`) | Leg 1, then the head of a T open both ways | The second cue says which arm | `wrong_end`, nothing else: he can go back and on to the goal | The first real choice, with the cost of a mistake small |
| **Felt T, one choice** (`felt_t`) | The same T | The same | `reach_wrong`: no juice, the trial ends | A real choice, as Cued Reaches' **Cued, one choice** |
| **Free** (`free`) | The plane facing him, in the box: no rail | The second cue lights once leg 1 has gone `chain.leg_m` inside its cone | Either leg outside `chain.cone_deg`: `reach_wrong` | Both legs from the cues alone, with no felt guide |

Each direction lights its arc of the ring, placed by the ring map every task shares ([The rails and the ring](cued-reaches.md#the-rails-and-the-ring)).

## Settings to know

**Before the first session**

- The monkey's profile sets the feel, pacing and reward. Tune the feel in Free Move first.
- The box (`free_move.box.*`, per-run) is Cued Reaches Free's. Every trial needs the apple `chain.leg_m` from the start both sideways and up or down at once, so with all four first directions and this box a leg is at most 5.5 cm (the box goes 6 cm up). The dashboard and the node refuse a leg the box cuts off, before a run and on every live change.

**Between sessions, as he learns**

- The tab (above).
- `chain.first` (all four): the first-leg directions. Each is followed by both quarter turns, balanced in shuffled blocks (every allowed pair once per block). Fewer first directions make shorter blocks; `["down"]` gives a maze-like descend-then-turn only.
- `chain.leg_m` (5 cm, live): longer legs make each reach clearer, within the box.
- **Elastic** (`free_move.spring.enabled`, `stiffness_n_per_m`, off): harder to push the farther the apple is from the start, along the felt track's path (Free: in the plane); see [The elastic](free-move.md#the-elastic).
- `chain.corner_radius_m` (1.5 cm, felt tabs): the corner's arc, as the Maze's `maze.corner_radius_m`. The second cue lights 5 mm before the arc starts, so a larger radius lights it earlier; the leg must keep at least 2 cm of straight before the cue.
- `chain.cone_deg` (20°, Free): how far off its direction a leg may end and still count. Wider than Cued Reaches Free's 15°, since leg 1's error carries into where leg 2 starts.

## Training

Suggested, not yet tried with a monkey.

1. **Before this task:** Cued Reaches, through **Cued, one choice** on both rails (so he follows a lit arc up, down, left and right), or Free with **Cued**.
2. **Felt L**, until he goes round the corner without stopping for long (the **Corner reached** and **Goal** tiles, and `end_s` in trials.csv).
3. **Felt T, can correct**, then **Felt T, one choice**: the second cue now decides the arm.
4. **Free**, to drop the felt guide. From here the [Maze](maze.md) (felt routes, no cues) or longer chains (not built).

No criterion is set in the code. The measure in the T tabs is **Goal · last 20** on the Run pane (in **can correct**, `wrong_ends` 0 in trials.csv is a clean choice). A monkey who always turns the same way at the T shows it in `went`.

## Before the first session

Do these without a monkey, from `kuka test`, hand on the E-stop, after Cued Reaches Free's checks ([cued-reaches.md](cued-reaches.md#before-the-first-session)): this task uses its start, box and park.

- [ ] **Felt L.** Push the apple along leg 1 for each first direction (Diagnostics, or a few trials with `chain.first` set to one direction): it follows the rail, turns at the corner and stops at the goal. Up then sideways is the hardest posture; the arm must not sag off the rail.
- [ ] **Second cue.** The second arc lights just before the corner, from the chair, on the side the second leg goes.
- [ ] **Felt T.** Pushing straight into the head of the T holds the apple there; pushing into either side takes it into that arm; backing out of the wrong arm carries it along the bar to the goal side.
- [ ] **Free.** The apple is held to the plane (no depth), and the box stops it at its walls.
- [ ] **Recording.** One trial of each tab passes `python3 analysis/validate_recording.py` on the test recordings.

## Running a session

The Run pane shows **Corner reached · last 20** and **Goal · last 20**, over the current tab's trials only (Felt L cannot fail, so it would inflate them after a switch). A felt trial where he stops at the corner and does not go on, trial after trial, may mean the second cue is not seen (check the arc from the chair) or comes too late (a larger `chain.corner_radius_m` lights it earlier). Use Pause, not Stop, to change tabs or settings: everything in `chain.*` is live.

## Data

Events: `target` (the pair, `first-second`), `cue_go`, `armed`, `cue_off`, `corner` (the second direction), `wrong_end` (the other arm, **Felt T, can correct**), then `reach` or `reach_wrong` (where it ended) or `response_timeout`.

The trial's sidecar has `chain` (first, second, block, mode, leg, and in a felt tab the corner radius, tolerance, route and arm lengths and the goal) and `chain_result` (`corner`, each leg's direction and error in Free, `wrong_ends`, `other_arm_entered`, `t_corner_s` and `t_end_s` from the go). On a felt trial the samples also carry `maze_path` (0 = the route, 1 = the other arm) and `maze_s` (how far along it), as the Maze's; they are blank in Free. The trials.csv and sessions.csv columns are in the reference below.

## Code

- `sinthlab_bringup/sinthlab_bringup/helpers/chain_reach.py`: settings and their checks, the schedule, the felt track (a `maze_gen.Maze` with one corner and, in a T, one dead end) and the trial's judge. No ROS.
- `sinthlab_bringup/sinthlab_bringup/actions/chain_reach.py`: the monitor on the free-move node.
- `sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py`: `free_move.rail_axis: chain` and `set_track()`.
- `sinthlab_bringup/orchestrators/free_move_orchestrator.py`: the first cue at the go, the second at the corner.
- Tests: `sinthlab_bringup/test/test_chain_reach.py`.

## Open questions and history

- 2026-12-05: built at Zach's request as the step between Cued Reaches and the Maze. Open: whether to also show both cues before the go (a remembered sequence, closer to planning a maze route), and chains of more than two legs.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `chained_reach`

| | |
|---|---|
| Dashboard | Cued reaching › Chained Reaches |
| Tabs | **Felt L** · Felt T, can correct · Felt T, one choice · Free (default in bold). They set `chain.mode`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`chained_reach.yaml`](../../sinthlab_bringup/config/chained_reach.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=chained_reach` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 54 live, 71 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| First-leg directions | `chain.first` | `["right", "left", "down", "up"]` | `right` · `left` · `down` · `up` | Live | first-leg directions, from the monkey's side; each is followed by either quarter turn, balanced in each block |
| Leg length [m] | `chain.leg_m` | `0.05` | 0.03 – 0.1 | Live | each leg's length, in the plane facing him [m]; the box must hold the apple this far sideways and up or down at once |
| Corner radius [m] | `chain.corner_radius_m` | `0.015` | 0 – 0.03 | Live | felt: the corner's arc, as the maze's corners [m]; the second cue lights 5 mm before the arc starts *Only in: Felt L, Felt T, can correct, Felt T, one choice.* |
| Goal tolerance [m] | `chain.end_tol_m` | `0.01` | 0.003 – 0.03 | Live | felt: the goal, and a T's other end, count this close to the end of the rail [m] *Only in: Felt L, Felt T, can correct, Felt T, one choice.* |
| Target cone [deg] | `chain.cone_deg` | `20.0` | 1 – 44 | Live | free: each leg is correct if it ends within this angle of its cued direction [deg] *Only in: Free.* |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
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
<summary>All live settings (54)</summary>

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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Unused: every trial is one chained reach |
| `chain.first` | `["right", "left", "down", "up"]` | `right` · `left` · `down` · `up` | first-leg directions, from the monkey's side; each is followed by either quarter turn, balanced in each block |
| `chain.leg_m` | `0.05` | 0.03 – 0.1 | each leg's length, in the plane facing him [m]; the box must hold the apple this far sideways and up or down at once |
| `chain.corner_radius_m` | `0.015` | 0 – 0.03 | felt: the corner's arc, as the maze's corners [m]; the second cue lights 5 mm before the arc starts *Only in: Felt L, Felt T, can correct, Felt T, one choice.* |
| `chain.end_tol_m` | `0.01` | 0.003 – 0.03 | felt: the goal, and a T's other end, count this close to the end of the rail [m] *Only in: Felt L, Felt T, can correct, Felt T, one choice.* |
| `chain.cone_deg` | `20.0` | 1 – 44 | free: each leg is correct if it ends within this angle of its cued direction [deg] *Only in: Free.* |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | longest time from the go to the goal, both legs [s]; shorten over training |
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Felt T, one choice, Free.* |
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
| `ring_cue.lit` | `["all"]` |  | unused here: the trial's cue lights its direction's arc |

</details>

<details>
<summary>All per-run settings (71)</summary>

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
| `experiment` | `"chained_reach"` |  | Chained Reaches: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 118.5]` |  | start pose, joint angles A1..A7 [deg]; A7 118.5 hangs the end effector's wires at 6 o'clock, seen from the chair (Zach, at the rig 2026-12-15) |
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
| `free_move.rail_axis` | `"chain"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | chain = held to the plane facing the monkey, in the box, and in the felt modes to each trial's L or T rail. Per-run |
| `free_move.box.preset` | `"custom"` | `standard` · `more_x` · `most_x` · `centred` · `custom` | standard \| more_x \| most_x \| centred \| custom (the six values below) |
| `free_move.box.x_min_m` | `-0.05` |  | (custom) back: how far toward -X from the start [m], &lt;= 0 |
| `free_move.box.x_max_m` | `0.03` |  | (custom) forward: how far toward +X, toward the subject, from the start [m], >= 0 |
| `free_move.box.y_min_m` | `-0.15` |  | (custom) how far toward -Y from the start [m], &lt;= 0 |
| `free_move.box.y_max_m` | `0.15` |  | (custom) how far toward +Y from the start [m], >= 0 |
| `free_move.box.z_min_m` | `-0.07` |  | (custom) down: how far below the start [m], &lt;= 0 |
| `free_move.box.z_max_m` | `0.06` |  | (custom) up: how far above the start [m], >= 0 |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the box bounds the motion) |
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

- `target`: the trial's pair, first-second (e.g. up-right)
- `first`: the first leg's cued direction
- `second`: the second leg's cued direction, a quarter turn from the first
- `corner`: 1 = leg 1 done and the second cue lit, 0 = not reached, blank = the trial never got past the go cue
- `went`: where the trial ended: the second direction at the goal, else the wrong arm or the direction a free leg went
- `correct`: 1 = the goal (rewarded), 0 = a wrong arm (felt T, one choice) or a leg outside its cone (free), blank = no outcome
- `wrong_ends`: felt T, can correct: times the other arm's end was reached before the goal
- `other_arm_entered`: felt T: times the arm went into the other arm of the T after the corner
- `corner_s`: the corner (the second cue), from the go cue [s]
- `end_s`: the outcome, from the go cue [s]
- `first_error_deg`: free: how far leg 1 ended from its cued direction [deg], + = counter-clockwise
- `second_error_deg`: free: the same for leg 2 [deg]
- `block`: the schedule's block (every allowed pair once per block)

**sessions.csv**

- `pct_corner`: trials that got round to the second cue, of those past the go cue [%]
- `median_end_s`: median, from the go cue to the goal [s]
- `pct_clean`: felt T, can correct: goals with no wrong end first, over goals [%]

</details>
<!-- END GENERATED: reference -->

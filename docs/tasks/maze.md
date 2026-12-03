# Maze

Push the apple along felt rails to the goal. Generated: a new maze each day, one reward.

**Status:** To confirm. <!-- One of: Design, Built, Rig-checked, In training, In use, Retired. Then the date and one sentence: "Built. Tests and demo mode only, not yet run on the rig (2026-12-03)." -->

<!-- stub -->
<!-- Delete the stub marker above once every written section is filled in. The comments below say what goes in each
section (docs/tasks/README.md has the full standard); delete them as you go. Write "None." under a section that has
nothing to say rather than removing it. -->

## At a glance

> **Not written yet.** Until it is, the description of this task is in the root README: [Scenario 9 — Maze, generated](../../README.md#scenario-9-maze-generated-curved-rails-a-new-maze-each-day), [Scenario 4 — Maze (fixed rails)](../../README.md#scenario-4--maze). The settings reference at the end of this page is complete and current.

<!-- Five to eight bullets a new person reads first:
- What the monkey learns or what the task measures.
- One trial in one sentence, from the monkey's side.
- What earns juice.
- The variants (dashboard tabs), in a few words.
- Where it sits in training: what comes before it, what it leads to.
- Arm and SmartPad set-up in one line (rail / box / free; stiffness profile).
- Anything that makes this task unusual or easy to get wrong. -->

## The trial

<!-- A numbered list from park to park, as the monkey experiences it, with the event names in code
(`target`, `reach`). Link to the root README for what every task shares (the quiet window and its guard, the
response time-out, the reward cue, the floor, Pause and Stop) instead of repeating it. -->

## Outcomes and reward

<!-- A table, one row per way a trial can end:
| Outcome (event) | When | Juice | Ring and tone | Counts as |
"Counts as" is success, failure or aborted, as in trials.csv. -->

## Variants

<!-- The card's tabs, and the variant tabs above them if the card has several experiments: what each changes,
whether it is chosen per run or switchable live, and when to use each. -->

## Settings to know

<!-- Not the full list (that is generated at the end of the page). The few settings an operator actually changes,
grouped by when: before the first session, between sessions as he learns, live during a run. For each, why
you would change it and what goes wrong if it is set badly. Say which come from the monkey's profile. -->

## Training

<!-- Prerequisites (tasks he should already do), the suggested progression of settings or tabs, what counts as
learned (criterion) before moving on, and what to try when he is stuck. -->

## Before the first session

<!-- Rig checks to do without a monkey, each with what you should see. Arm feel, cue visibility from the chair,
reach limits, start-up checks. Write "Done YYYY-MM-DD" against a check once it has been done on the rig. -->

## Running a session

<!-- What to watch on the dashboard during a run, the problems seen so far and what to do about each, and when to
Pause rather than Stop. -->

## Data

<!-- The task's own events and their arguments, the sidecar blocks it adds, and how to read its learning measure.
The trials.csv and sessions.csv columns are generated in the reference below; link to it rather than repeating
them. -->

## Code

<!-- The files that make this task: orchestrator, actions, helpers, tests. The YAML and launch file are in the
reference below. -->

## Open questions and history

<!-- Dated decisions (who decided, why), known issues with links to GitHub issues, and ideas not yet built. Newest
first. -->

## Settings reference

Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To
change a description, edit the comment on the key's line in the YAML, then run
`python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next
trial; **Per-run** settings are fixed from Start to Stop.

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
### Generated (`maze_gen`)

| | |
|---|---|
| Dashboard | Experiments › Maze › Generated |
| Parameter file | [`maze_gen.yaml`](../../sinthlab_bringup/config/maze_gen.yaml) |
| Launch file | [`iiwa7_maze_gen.launch.py`](../../sinthlab_bringup/launch/iiwa7_maze_gen.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 63 live, 67 per-run |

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
<summary>All live settings (63)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `quiet_gate.enabled` | `true` |  | End the trial if an early touch crosses the movement or force threshold |
| `quiet_gate.move_m` | `0.03` | 0.005 – 0.2 | Displacement that ends the trial during the quiet window [m] |
| `quiet_gate.force_n` | `5.0` | 1 – 50 | Change in force that ends the trial during the quiet window [N] |
| `quiet_gate.penalty_sec` | `5.0` | 0 – 120 | Extra wait at park after an early touch [s], in addition to move_to_park.hold_sec |
| `quiet_gate.flash_colour` | `[255, 200, 0, 0]` |  | early-touch cue: the whole ring flashes this colour (yellow, used for nothing else), RGBW at full value; visual_cue.brightness sets how bright |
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
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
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
| `force_release.snatch` | `false` |  | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | the trial's time limit from the go cue [s] (the monkey's profile sets it); no goal by then: no reward, then the release wait and park |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `500` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `350` | 10 – 10000 | goal tone: length [ms] |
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
| `ring_cue.colours.go` | `[0, 255, 0, 0]` | 0 – 255 | free to move -- green |
| `ring_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | the reward cue, the same in every task: the whole ring white with every reward given, until the hand lets go (1 s for a reward mid-session) |

</details>

<details>
<summary>All per-run settings (67)</summary>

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
| `experiment` | `"maze_gen"` |  | free_move \| move_vertical \| move_horizontal \| colour_rule \| n_choice \| maze_gen: the same node, set by this YAML |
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
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from the other family's park. That move crosses a straight elbow posture. |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `free_move.jacobian_damping` | `0.1` |  | damping of the Jacobian inverse: larger = steadier, but reads a push weaker and more bent |
| `free_move.tare_max_n` | `10.0` |  | a resting force above this means someone touched it: keep the previous tare [N] |
| `free_move.leash_m` | `0.03` |  | the equilibrium never runs more than this ahead of the arm (force &lt;= K \* leash) [m] |
| `free_move.smartpad_stiffness_n_per_m` | `1000.0` |  | X stiffness of the required six-axis SmartPad profile; 0 disables the check [N/m] |
| `free_move.rail_axis` | `"maze"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` | the generated maze's rails in the frontal plane (helpers/maze_gen.py). Per-run |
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
| `tare_calibration.hold_sec` | `4.0` | 1 – 30 | how long the arm holds at the start pose, untouched [s] |
| `tare_calibration.settle_sec` | `1.0` | 0 – 10 | the first part of the hold, while the arm settles, is not used [s] |
| `tare_calibration.steady_n` | `1.5` | 0.3 – 10 | every 0.25 s of the reading must stay this close to its mean, else it was touched: pause, Resume redoes it [N] |
| `tare_calibration.wait_for_resume` | `true` |  | true = then hold at park until Resume (bring the monkey in first); false = start the first trial at once |
| `force_release.update_rate` | `100` |  | Action loop rate [Hz] |
| `force_release.release_force_threshold_newton` | `3.0` |  | released when the external force stays below this [N] |
| `force_release.release_duration_sec` | `1.0` |  | ... continuously for this long [s] |
| `force_release.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `force_release.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once, the moment Start is pressed on the dashboard |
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
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Does not apply: the YAML and today's edits only. |
| Settings | 52 live, 93 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Time to respond [s] | `response_timeout_sec` | `30.0` | 2 – 600 | Live | maze not solved within this long after the go cue -> the trial ends [s] |
| Quiet window [s] | `quiet_window_sec` | `0.5` | 0 – 60 | Live | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| Rail assist (+) / drag (−) [s] | `virtual_fixtures.rail_lead_sec` | `0.03` | -0.15 – 0.05 | Live | along-rail lead [s]: + easier (assist), - harder (drag), 0 off. 0.03 cancels most of the ~70 ms CLIK + FRI latency |
| Fixture | `virtual_fixture_profile` | `"maze"` | `free_plane` · `maze` · `single_line` | Per-run | which block under virtual_fixtures is active |

<details>
<summary>All live settings (52)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `quiet_gate.enabled` | `true` |  | End the trial if an early touch crosses the movement or force threshold |
| `quiet_gate.move_m` | `0.03` | 0.005 – 0.2 | Displacement that ends the trial during the quiet window [m] |
| `quiet_gate.force_n` | `5.0` | 1 – 50 | Change in force that ends the trial during the quiet window [N] |
| `quiet_gate.penalty_sec` | `5.0` | 0 – 120 | Extra wait at park after an early touch [s], in addition to move_to_park.hold_sec |
| `quiet_gate.flash_colour` | `[255, 200, 0, 0]` |  | early-touch cue: the whole ring flashes this colour (yellow, used for nothing else), RGBW at full value; visual_cue.brightness sets how bright |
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
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | trial-start (go) tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `1500` | 10 – 10000 | trial-start (go) tone: length [ms] |
| `audio_cue_reward.frequency_hz` | `1800` | 37 – 32767 | checkpoint-reward tone: pitch [Hz] |
| `audio_cue_reward.duration_ms` | `300` | 10 – 10000 | checkpoint-reward tone: length [ms] |
| `audio_cue_goal.frequency_hz` | `2200` | 37 – 32767 | maze-solved tone: pitch [Hz] |
| `audio_cue_goal.duration_ms` | `600` | 10 – 10000 | maze-solved tone: length [ms] |
| `audio_cue_timeout.frequency_hz` | `800` | 37 – 32767 | timed-out tone: pitch [Hz] |
| `audio_cue_timeout.duration_ms` | `800` | 10 – 10000 | timed-out tone: length [ms] |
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
| `visual_cue.colours.play` | `[0, 255, 0, 0]` | 0 – 255 | go -- green |
| `visual_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | checkpoint reward -- white: the reward cue, the same in every task |
| `visual_cue.colours.goal` | `[0, 0, 0, 255]` | 0 – 255 | maze solved (end), the reward -- white: the reward cue |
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
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from the other family's park. That move crosses a straight elbow posture. |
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

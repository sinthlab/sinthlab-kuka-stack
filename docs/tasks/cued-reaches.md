# Cued Reaches

One reach per trial: along a rail, or free in 3-D with jumps and bumps.

**Status:** To confirm. <!-- One of: Design, Built, Rig-checked, In training, In use, Retired. Then the date and one sentence: "Built. Tests and demo mode only, not yet run on the rig (2026-12-03)." -->

<!-- stub -->
<!-- Delete the stub marker above once every written section is filled in. The comments below say what goes in each
section (docs/tasks/README.md has the full standard); delete them as you go. Write "None." under a section that has
nothing to say rather than removing it. -->

## At a glance

> **Not written yet.** Until it is, the description of this task is in the root README: [Centre-out reach](../../README.md#centre-out-reach), [Move Vertical / Move Horizontal](../../README.md#move-vertical--move-horizontal--free-move-on-one-rail), [Switchable rails](../../README.md#switchable-rails), [Scenario 7 — Cued Reaches, free (3-D)](../../README.md#scenario-7--cued-reaches-free-3-d-with-jump-and-bump-perturbations). The settings reference at the end of this page is complete and current.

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
### Horizontal (`move_horizontal`)

| | |
|---|---|
| Dashboard | Experiments › Cued Reaches › Horizontal |
| Tabs | **Either end** · Restricted cued · Cued, can correct · Cued, one choice (default in bold). They set `centre_out.target`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`pretrain_move_horizontal.yaml`](../../sinthlab_bringup/config/pretrain_move_horizontal.yaml) |
| Launch file | [`iiwa7_pretrain_move_horizontal.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_move_horizontal.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 66 live, 66 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Max repeats at the same end | `centre_out.max_repeats` | `3` | 0 – 20 | Live | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| Time-out after a wrong choice [s] | `centre_out.wrong_timeout_sec` | `0.0` | 0 – 60 | Live | cued, one choice: a wrong choice parks at once; then this long at park before the next trial [s] *Only in: Cued, one choice.* |
| Go cue light goes out at | `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | Live | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| Take the apple back after the outcome (snatch) | `force_release.snatch` | `true` |  | Live | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |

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
| Left (`reach.left_m`) | `free_move.rail_min_m` | `-0.15` | Per-run |
| Right (`reach.right_m`) | `free_move.rail_max_m` | `0.15` | Per-run |

<details>
<summary>All live settings (66)</summary>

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
| `centre_out.enabled` | `true` |  | off = plain free movement on the rail, one session per trial (the session's end rewards) |
| `centre_out.max_repeats` | `3` | 0 – 20 | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.wrong_timeout_sec` | `0.0` | 0 – 60 | cued, one choice: a wrong choice parks at once; then this long at park before the next trial [s] *Only in: Cued, one choice.* |
| `centre_out.quarter_left` | `3` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the left end (rail_min_m, -Y) (README, "The ring") |
| `centre_out.quarter_right` | `1` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the right end (rail_max_m, +Y) |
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
| `force_release.snatch` | `true` |  | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; timeout holds for release before park; in plain rail sessions this is the initial movement deadline |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `500` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `350` | 10 – 10000 | choice confirmation tone: length [ms] |
| `nsp_sync.enabled` | `true` |  | send a pulse at experiment start and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when the centre-out reach gets to a goal end (centre_out.enabled), else when a session runs its full session_sec; a wrong end, no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `haptic.enabled` | `true` |  | off = no buzz |
| `haptic.min_pct` | `30` | 0 – 100 | strength as the goal comes within ramp_start_m [%] -- a coin ERM needs some drive to spin at all |
| `haptic.max_pct` | `100` | 0 – 100 | strength at ramp_full_m and closer [%] |
| `haptic.ramp_start_m` | `0.1` | 0.005 – 0.3 | the buzz starts this far from the goal [m] |
| `haptic.ramp_full_m` | `0.02` | 0 – 0.1 | full strength this close to the goal [m] |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[1, 3]` | 0 – 3 | the right and left quarters, 0-3 |
| `ring_cue.colours.go` | `[0, 255, 0, 0]` | 0 – 255 | free to move -- green |
| `ring_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | the reward cue, the same in every task: the whole ring white with every reward given, until the hand lets go (1 s for a reward mid-session) |

</details>

<details>
<summary>All per-run settings (66)</summary>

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
| `experiment` | `"move_horizontal"` |  | Cued Reaches, horizontal: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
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
| `free_move.rail_axis` | `"y"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` | quoted: a bare y is read as true. The rail: the base Y axis through the start (none = free in every direction, as Free Move) |
| `free_move.rail_min_m` | `-0.15` | -0.3 – 0 | the rail's -Y end, from the start [m]: the equilibrium stops there |
| `free_move.rail_max_m` | `0.15` | 0 – 0.3 | the rail's +Y end, from the start [m] |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rail bounds the motion) |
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
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>

<details>
<summary>Columns this task adds to trials.csv and sessions.csv</summary>

**trials.csv**

- `target`: the goal: an end's name, or either
- `closed_end`: the end closed off this trial (restricted cued), else blank
- `chosen_end`: the end the arm reached, blank if none
- `correct`: 1 = reached a goal end, 0 = the other end, blank = no reach
- `first_correct`: 1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: before he corrected), blank = no reach
- `n_wrong_end`: cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)
- `rail`: the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)
- `end_tol_m`: how close to an end counted as reaching it [m]

**sessions.csv**

- `n_reaches`: trials ending in a reach (either end)
- `pct_correct`: reaches to a goal end over all reaches [%]
- `pct_first_correct`: trials whose first end reached was a goal end, over all reaches [%]

</details>

### Vertical (`move_vertical`)

| | |
|---|---|
| Dashboard | Experiments › Cued Reaches › Vertical |
| Tabs | **Either end** · Restricted cued · Cued, can correct · Cued, one choice (default in bold). They set `centre_out.target`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`pretrain_move_vertical.yaml`](../../sinthlab_bringup/config/pretrain_move_vertical.yaml) |
| Launch file | [`iiwa7_pretrain_move_vertical.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_move_vertical.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 66 live, 66 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Max repeats at the same end | `centre_out.max_repeats` | `3` | 0 – 20 | Live | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| Time-out after a wrong choice [s] | `centre_out.wrong_timeout_sec` | `0.0` | 0 – 60 | Live | cued, one choice: a wrong choice parks at once; then this long at park before the next trial [s] *Only in: Cued, one choice.* |
| Go cue light goes out at | `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | Live | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| Take the apple back after the outcome (snatch) | `force_release.snatch` | `true` |  | Live | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |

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
| Down (`reach.down_m`) | `free_move.rail_min_m` | `-0.07` | Per-run |
| Up (`reach.up_m`) | `free_move.rail_max_m` | `0.07` | Per-run |

<details>
<summary>All live settings (66)</summary>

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
| `centre_out.enabled` | `true` |  | off = plain free movement on the rail, one session per trial (the session's end rewards) |
| `centre_out.max_repeats` | `3` | 0 – 20 | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.wrong_timeout_sec` | `0.0` | 0 – 60 | cued, one choice: a wrong choice parks at once; then this long at park before the next trial [s] *Only in: Cued, one choice.* |
| `centre_out.quarter_down` | `2` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the down end (rail_min_m, -Z) (README, "The ring") |
| `centre_out.quarter_up` | `0` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the up end (rail_max_m, +Z) |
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
| `force_release.snatch` | `true` |  | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; timeout holds for release before park; in plain rail sessions this is the initial movement deadline |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `500` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `350` | 10 – 10000 | choice confirmation tone: length [ms] |
| `nsp_sync.enabled` | `true` |  | send a pulse at experiment start and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when the centre-out reach gets to a goal end (centre_out.enabled), else when a session runs its full session_sec; a wrong end, no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `haptic.enabled` | `true` |  | off = no buzz |
| `haptic.min_pct` | `30` | 0 – 100 | strength as the goal comes within ramp_start_m [%] -- a coin ERM needs some drive to spin at all |
| `haptic.max_pct` | `100` | 0 – 100 | strength at ramp_full_m and closer [%] |
| `haptic.ramp_start_m` | `0.05` | 0.005 – 0.3 | the buzz starts this far from the goal [m] |
| `haptic.ramp_full_m` | `0.02` | 0 – 0.1 | full strength this close to the goal [m] |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[0, 2]` | 0 – 3 | the up and down quarters, 0-3 |
| `ring_cue.colours.go` | `[0, 255, 0, 0]` | 0 – 255 | free to move -- green |
| `ring_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | the reward cue, the same in every task: the whole ring white with every reward given, until the hand lets go (1 s for a reward mid-session) |

</details>

<details>
<summary>All per-run settings (66)</summary>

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
| `experiment` | `"move_vertical"` |  | Cued Reaches, vertical: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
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
| `free_move.rail_axis` | `"z"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` | the rail: the base Z axis through the start (none = free in every direction, as Free Move) |
| `free_move.rail_min_m` | `-0.07` | -0.3 – 0 | the rail's lower end, from the start [m]: the equilibrium stops there (apple bottom 0.90 m) |
| `free_move.rail_max_m` | `0.07` | 0 – 0.3 | the rail's upper end, from the start [m]: the arm's reach ends just above |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rail bounds the motion) |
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
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>

<details>
<summary>Columns this task adds to trials.csv and sessions.csv</summary>

**trials.csv**

- `target`: the goal: an end's name, or either
- `closed_end`: the end closed off this trial (restricted cued), else blank
- `chosen_end`: the end the arm reached, blank if none
- `correct`: 1 = reached a goal end, 0 = the other end, blank = no reach
- `first_correct`: 1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: before he corrected), blank = no reach
- `n_wrong_end`: cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)
- `rail`: the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)
- `end_tol_m`: how close to an end counted as reaching it [m]

**sessions.csv**

- `n_reaches`: trials ending in a reach (either end)
- `pct_correct`: reaches to a goal end over all reaches [%]
- `pct_first_correct`: trials whose first end reached was a goal end, over all reaches [%]

</details>

### Rails (switchable) (`move_rails`)

| | |
|---|---|
| Dashboard | Experiments › Cued Reaches › Rails (switchable) |
| Tabs | **Either end** · Restricted cued · Cued, can correct · Cued, one choice (default in bold). They set `centre_out.target`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`pretrain_move_rails.yaml`](../../sinthlab_bringup/config/pretrain_move_rails.yaml) |
| Launch file | [`iiwa7_pretrain_move_rails.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_move_rails.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 64 live, 67 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Rail | `rails.axis` | `"horizontal"` | `horizontal` · `vertical` | Live | horizontal \| vertical: the rail in force (live, from the next trial; no restart) |
| Max repeats at the same end | `centre_out.max_repeats` | `3` | 0 – 20 | Live | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| Time-out after a wrong choice [s] | `centre_out.wrong_timeout_sec` | `0.0` | 0 – 60 | Live | cued, one choice: a wrong choice parks at once; then this long at park before the next trial [s] *Only in: Cued, one choice.* |
| Go cue light goes out at | `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | Live | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| Take the apple back after the outcome (snatch) | `force_release.snatch` | `true` |  | Live | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |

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
| Left (`reach.left_m`) | `rails.left_m` | `0.15` | Per-run |
| Right (`reach.right_m`) | `rails.right_m` | `0.15` | Per-run |
| Down (`reach.down_m`) | `rails.down_m` | `0.07` | Per-run |
| Up (`reach.up_m`) | `rails.up_m` | `0.07` | Per-run |

<details>
<summary>All live settings (64)</summary>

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
| `centre_out.enabled` | `true` |  | off = plain free movement on the rail, one session per trial (the session's end rewards) |
| `centre_out.max_repeats` | `3` | 0 – 20 | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.wrong_timeout_sec` | `0.0` | 0 – 60 | cued, one choice: a wrong choice parks at once; then this long at park before the next trial [s] *Only in: Cued, one choice.* |
| `centre_out.quarter_left` | `3` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the left end (horizontal rail, -Y) (README, "The ring") |
| `centre_out.quarter_right` | `1` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the right end (horizontal rail, +Y) |
| `centre_out.quarter_down` | `2` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the down end (vertical rail, -Z) |
| `centre_out.quarter_up` | `0` | `0` · `1` · `2` · `3` | ring quarter (0-3) lit for the up end (vertical rail, +Z) |
| `rails.axis` | `"horizontal"` | `horizontal` · `vertical` | horizontal \| vertical: the rail in force (live, from the next trial; no restart) |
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
| `force_release.snatch` | `true` |  | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; timeout holds for release before park; in plain rail sessions this is the initial movement deadline |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `500` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `350` | 10 – 10000 | choice confirmation tone: length [ms] |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | Cabinet address for pulse commands (UDP port 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | Time each pulse stays high [ms], from 10 to 5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when the centre-out reach gets to a goal end (centre_out.enabled), else when a session runs its full session_sec; a wrong end, no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[0, 1, 2, 3]` | 0 – 3 | every quarter (the centre-out cue lights only the cued end's), 0-3 |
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
| `experiment` | `"move_rails"` |  | Cued Reaches, rails (switchable): the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `rails.left_m` | `0.15` | 0.02 – 0.3 | the horizontal rail's left end, from the start [m] (per-run; checked safe at start-up) |
| `rails.right_m` | `0.15` | 0.02 – 0.3 | the horizontal rail's right end, from the start [m] (per-run) |
| `rails.down_m` | `0.07` | 0.02 – 0.3 | the vertical rail's lower end, from the start [m] (per-run; apple bottom 0.90 m) |
| `rails.up_m` | `0.07` | 0.02 – 0.3 | the vertical rail's upper end, from the start [m] (per-run): the arm's reach ends just above |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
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
| `free_move.rail_axis` | `"switch"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` | the rail: horizontal or vertical as the rails block says, switched between trials |
| `free_move.debug_log_enabled` | `false` |  | print force, speed and position twice a second while moving |
| `free_move.debug_log_rate_hz` | `2.0` |  | how often that line prints [Hz] |
| `free_move_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `free_move_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `free_move_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `free_move_safety.max_displacement_m` | `0.0` |  | 0 = no distance limit (the rail bounds the motion) |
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
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>

<details>
<summary>Columns this task adds to trials.csv and sessions.csv</summary>

**trials.csv**

- `target`: the goal: an end's name, or either
- `closed_end`: the end closed off this trial (restricted cued), else blank
- `chosen_end`: the end the arm reached, blank if none
- `correct`: 1 = reached a goal end, 0 = the other end, blank = no reach
- `first_correct`: 1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: before he corrected), blank = no reach
- `n_wrong_end`: cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)
- `rail`: the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)
- `end_tol_m`: how close to an end counted as reaching it [m]

**sessions.csv**

- `n_reaches`: trials ending in a reach (either end)
- `pct_correct`: reaches to a goal end over all reaches [%]
- `pct_first_correct`: trials whose first end reached was a goal end, over all reaches [%]

</details>

### Free (3-D) (`move_free`)

| | |
|---|---|
| Dashboard | Experiments › Cued Reaches › Free (3-D) |
| Tabs | **Any direction** · Cued (default in bold). They set `free_reach.cue`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`pretrain_move_free.yaml`](../../sinthlab_bringup/config/pretrain_move_free.yaml) |
| Launch file | [`iiwa7_pretrain_move_free.launch.py`](../../sinthlab_bringup/launch/iiwa7_pretrain_move_free.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 79 live, 70 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Reach length [m] | `free_reach.distance_m` | `0.05` | 0.02 – 0.15 | Live | a reach ends when the apple has gone this far, in the plane facing him, from where it started [m] |
| Target cone [deg] | `free_reach.cone_deg` | `15.0` | 1 – 44 | Live | cued: the reach is correct if it ends within this angle of the cued direction [deg] *Only in: Cued.* |
| Cued directions | `free_reach.directions` | `["right", "left", "down", "up"]` |  | Live | cued directions, from the monkey's side (right, left, down, up); each lights its ring quarter *Only in: Cued.* |
| Cue before go, min [s] | `free_reach.cue_delay_min_sec` | `0.3` | 0 – 5 | Live | the cue shows at least this long before the go (light off + tone) [s]; 0.3 = the standard flash |
| Cue before go, max [s] | `free_reach.cue_delay_max_sec` | `0.3` | 0 – 5 | Live | ... and at most this long, drawn per trial: an instructed delay [s] |
| Perturbation | `perturb.kind` | `"none"` | `none` · `jump` · `bump` | Live | none \| jump (before the grip) \| bump (once he has started, across the cue and in depth) *Only in: Cued.* |
| Perturbed trials [fraction] | `perturb.probability` | `0.33` | 0 – 1 | Live | fraction of trials perturbed (balanced in each block); 0 = cued reaches only *Only in: Cued.* |
| Jump size [m] | `perturb.jump_m` | `0.015` | 0 – 0.03 | Live | how far the apple jumps before the grip [m] *Only in: Cued.* |
| Jump angles from the cue [deg] | `perturb.jump_angles_deg` | `[90.0, 270.0]` |  | Live | jump directions, from the cued direction [deg] *Only in: Cued.* |
| Jump after go, earliest [s] | `perturb.jump_delay_min_sec` | `0.1` | 0 – 3 | Live | the jump comes this long after the go cue at the earliest [s] (none if he has gripped) *Only in: Cued.* |
| Jump after go, latest [s] | `perturb.jump_delay_max_sec` | `0.3` | 0 – 3 | Live | ... and at the latest [s], drawn per trial *Only in: Cued.* |
| Bump force [N] | `perturb.bump_force_n` | `5.0` | 0 – 15 | Live | the bump: a force pulse across the cue, added to his own force, so he can push back at once [N]; uncorrected it moves the apple bump_force_n x bump_sec / free_move.damping_ns_per_m (5 N, 0.15 s, 50 N s/m: 1.5 cm) *Only in: Cued.* |
| Bump duration [s] | `perturb.bump_sec` | `0.15` | 0.05 – 1 | Live | how long the bump's force pulse lasts [s] *Only in: Cued.* |
| Bump angles from the cue [deg] | `perturb.bump_angles_deg` | `[90.0, 270.0]` |  | Live | bump directions, from the cued direction [deg] *Only in: Cued.* |
| Bump after pulling [m] | `perturb.bump_at_m` | `0.025` | 0.005 – 0.14 | Live | the bump comes once he has gone this far along the cued direction [m] *Only in: Cued.* |
| Bump depth force [N] | `perturb.bump_depth_force_n` | `3.0` | 0 – 15 | Live | the bump's depth part [N]; 0 = none (3 N for 0.15 s at 50 N s/m: 0.9 cm uncorrected) *Only in: Cued.* |
| Bump depth vs his movement | `perturb.bump_depth_rules` | `["against", "with"]` |  | Live | against \| with (his depth movement at the onset) \| toward \| away (fixed) *Only in: Cued.* |
| Go cue light goes out at | `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | Live | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| Take the apple back after the outcome (snatch) | `force_release.snatch` | `true` |  | Live | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |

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
<summary>All live settings (79)</summary>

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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Unused: every trial is one reach |
| `free_reach.directions` | `["right", "left", "down", "up"]` |  | cued directions, from the monkey's side (right, left, down, up); each lights its ring quarter *Only in: Cued.* |
| `free_reach.distance_m` | `0.05` | 0.02 – 0.15 | a reach ends when the apple has gone this far, in the plane facing him, from where it started [m] |
| `free_reach.cone_deg` | `15.0` | 1 – 44 | cued: the reach is correct if it ends within this angle of the cued direction [deg] *Only in: Cued.* |
| `free_reach.block_trials` | `6` | 1 – 50 | trials per direction in each shuffled block *Only in: Cued.* |
| `free_reach.cue_delay_min_sec` | `0.3` | 0 – 5 | the cue shows at least this long before the go (light off + tone) [s]; 0.3 = the standard flash |
| `free_reach.cue_delay_max_sec` | `0.3` | 0 – 5 | ... and at most this long, drawn per trial: an instructed delay [s] |
| `perturb.kind` | `"none"` | `none` · `jump` · `bump` | none \| jump (before the grip) \| bump (once he has started, across the cue and in depth) *Only in: Cued.* |
| `perturb.probability` | `0.33` | 0 – 1 | fraction of trials perturbed (balanced in each block); 0 = cued reaches only *Only in: Cued.* |
| `perturb.max_in_row` | `1` | 0 – 10 | at most this many perturbed trials in a row (0 = no cap) *Only in: Cued.* |
| `perturb.jump_m` | `0.015` | 0 – 0.03 | how far the apple jumps before the grip [m] *Only in: Cued.* |
| `perturb.jump_sec` | `0.1` | 0.05 – 1 | how long the jump takes [s] *Only in: Cued.* |
| `perturb.jump_angles_deg` | `[90.0, 270.0]` |  | jump directions, from the cued direction [deg] *Only in: Cued.* |
| `perturb.jump_delay_min_sec` | `0.1` | 0 – 3 | the jump comes this long after the go cue at the earliest [s] (none if he has gripped) *Only in: Cued.* |
| `perturb.jump_delay_max_sec` | `0.3` | 0 – 3 | ... and at the latest [s], drawn per trial *Only in: Cued.* |
| `perturb.bump_force_n` | `5.0` | 0 – 15 | the bump: a force pulse across the cue, added to his own force, so he can push back at once [N]; uncorrected it moves the apple bump_force_n x bump_sec / free_move.damping_ns_per_m (5 N, 0.15 s, 50 N s/m: 1.5 cm) *Only in: Cued.* |
| `perturb.bump_sec` | `0.15` | 0.05 – 1 | how long the bump's force pulse lasts [s] *Only in: Cued.* |
| `perturb.bump_angles_deg` | `[90.0, 270.0]` |  | bump directions, from the cued direction [deg] *Only in: Cued.* |
| `perturb.bump_at_m` | `0.025` | 0.005 – 0.14 | the bump comes once he has gone this far along the cued direction [m] *Only in: Cued.* |
| `perturb.bump_depth_force_n` | `3.0` | 0 – 15 | the bump's depth part [N]; 0 = none (3 N for 0.15 s at 50 N s/m: 0.9 cm uncorrected) *Only in: Cued.* |
| `perturb.bump_depth_rules` | `["against", "with"]` |  | against \| with (his depth movement at the onset) \| toward \| away (fixed) *Only in: Cued.* |
| `perturb.bump_depth_still_mps` | `0.02` | 0 – 0.3 | slower than this in depth counts as not moving in depth [m/s] *Only in: Cued.* |
| `grip.threshold_n` | `3.0` | 1 – 30 | force on the apple that counts as a grip, every direction, after the tare [N] |
| `grip.hold_sec` | `0.03` | 0 – 0.5 | ... held at least this long [s] |
| `grip.move_m` | `0.005` | 0.002 – 0.03 | or the apple moved this far from where the reach starts [m] |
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
| `force_release.snatch` | `true` |  | true = after the outcome cue the arm parks at once, taking the apple from the hand (the quick retreat); false = it holds until the hand lets go |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | with snatch: how long the arm holds after the outcome (the reward cue and tone) before it leaves [s] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | longest time from the go to the end of the reach [s]; shorten over training, toward 1 s |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `500` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `350` | 10 – 10000 | confirmation tone: length [ms] |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | Cabinet address for pulse commands (UDP port 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | Time each pulse stays high [ms], from 10 to 5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse at a reach to the target (event reach); a reach outside it, no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.off_at` | `"move"` | `go` · `move` · `end` | when the go cue's light goes out: go (at the go tone) \| move (once the arm has moved 1 cm: the cue stays lit until he starts) \| end (at the trial's outcome) |
| `ring_cue.quarters` | `[0, 1, 2, 3]` | 0 – 3 | unused here: the trial's cue sets the quarters (0 up, 1 right, 2 down, 3 left) |
| `ring_cue.colours.go` | `[0, 255, 0, 0]` | 0 – 255 | the cue -- green |
| `ring_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | the reward cue, the same in every task: the whole ring white with every reward given, until the hand lets go (1 s for a reward mid-session) |

</details>

<details>
<summary>All per-run settings (70)</summary>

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
| `experiment` | `"move_free"` |  | Cued Reaches, free (3-D): the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 2.0]` |  | start pose, joint angles A1..A7 [deg] |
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
| `free_move.rail_axis` | `"none"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` | none = free in 3-D inside the box (depth free, not scored) \| frontal = held to the plane facing the monkey. Per-run |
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
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>

<details>
<summary>Columns this task adds to trials.csv and sessions.csv</summary>

**trials.csv**

- `target`: the cued direction (right / left / down / up), or any with no cue
- `perturbation`: the trial's planned perturbation: jump, bump, or blank for a standard trial
- `perturb_angle_deg`: its direction from the cued direction [deg]: 90 = counter-clockwise as he sees it, 270 = clockwise
- `perturb_m`: its size [m]
- `perturbed`: 1 = the perturbation happened, 0 = planned but not delivered (a jump after he had gripped), blank = none planned
- `cue_delay_s`: how long the cue showed before the go [s]
- `grip_s`: the grip (force or first movement), from the go cue [s]: the reaction time
- `perturb_s`: the jump or bump onset, from the go cue [s]
- `crossing_deg`: the direction the reach ended in [deg]: 0 = right, 90 = up
- `error_deg`: how far that was from the cued direction [deg], + = counter-clockwise; blank with no cue
- `correct`: 1 = a reach to the target (rewarded), 0 = outside it, blank = no reach
- `block`: the schedule's block (a new one at every change of cue, perturbation or settings)
- `depth_rule`: the bump's depth rule: against / with his depth movement, toward / away (fixed); blank = none
- `depth_dir`: the bump's depth direction as delivered: toward / away (from the monkey)
- `force_n`: the bump's force pulse as delivered, base frame x (depth, + toward him), y, z [N]
- `depth_force_n`: the bump's depth force as delivered [N] (less than set if the box was short of room)
- `depth_m`: how far that depth force moves the apple if he does not resist it [m]
- `depth_basis`: what set it: velocity / displacement (his depth movement), random (he was not moving in depth), fixed
- `depth_speed_mps`: his depth velocity at the bump's onset [m/s], + toward himself

**sessions.csv**

- `n_reaches`: trials ending in a reach
- `pct_correct`: reaches to the target over all reaches [%]
- `pct_correct_standard`: the same, unperturbed trials [%]
- `pct_correct_perturbed`: the same, trials with a jump or bump [%]
- `pct_correct_depth_against`: the same, bumps against his depth movement [%]
- `pct_correct_depth_with`: the same, bumps with his depth movement [%]
- `median_grip_s`: median grip time from the go cue [s]

</details>
<!-- END GENERATED: reference -->

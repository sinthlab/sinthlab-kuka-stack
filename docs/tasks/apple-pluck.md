# Apple Pluck

Pull the apple past the displacement threshold. The default threshold is 10 cm.

**Status:** To confirm. <!-- One of: Design, Built, Rig-checked, In training, In use, Retired. Then the date and one sentence: "Built. Tests and demo mode only, not yet run on the rig (2026-12-03)." -->

<!-- stub -->
<!-- Delete the stub marker above once every written section is filled in. The comments below say what goes in each
section (docs/tasks/README.md has the full standard); delete them as you go. Write "None." under a section that has
nothing to say rather than removing it. -->

## At a glance

> **Not written yet.** Until it is, the description of this task is in the root README: [Scenario 1 — Apple Pluck](../../README.md#scenario-1--apple-pluck), [Resistance](../../README.md#resistance--the-felt-stiffness-of-the-pull), [Scenario 3 — perturb](../../README.md#scenario-3--apple-pluck-perturb-paradigm), [Scenario 3c — perturb bump](../../README.md#scenario-3c--apple-pluck-perturb-bump-paradigm), [Scenario 3b — random start](../../README.md#scenario-3b--apple-pluck-random-start-paradigm). The settings reference at the end of this page is complete and current.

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
### `apple_pluck`

| | |
|---|---|
| Dashboard | Experiments › Apple Pluck |
| Tabs | **Pluck normal** · Pluck perturb · Pluck perturb bump · Pluck random start (default in bold). They set `paradigm`, per-run: chosen before Start. |
| Parameter file | [`apple_pluck_impedance.yaml`](../../sinthlab_bringup/config/apple_pluck_impedance.yaml) |
| Launch file | [`iiwa7_apple_pluck_impedance_control.launch.py`](../../sinthlab_bringup/launch/iiwa7_apple_pluck_impedance_control.launch.py) |
| Orchestrator node | `apple_pluck_orchestrator` |
| ROS controller | `lbr_joint_position_command_controller` |
| SmartPad | Uniform 100; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Does not apply: the YAML and today's edits only. |
| Settings | 60 live, 77 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Pull threshold [m] | `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.1` | 0.005 – 0.5 | Live | pull from the baseline that counts as success (snap) [m] |
| Felt stiffness [N/m] | `resistance.stiffness_n_per_m` | `100.0` | 50 – 100 | Live | felt stiffness of the pull [N/m] (live, from the next trial): 50 up to the base |
| Time to respond [s] | `response_timeout_sec` | `30.0` | 2 – 600 | Live | no pluck within this long after armed (perturb bump: no grasp within this long after the go cue) -> the trial ends (event response_timeout), no reward, park [s] |
| Quiet window [s] | `quiet_window_sec` | `0.5` | 0 – 60 | Live | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| Perturbation distance [m] | `perturb_start.polar_r_m` | `0.1` | 0 – 0.175 | Live | perturbation distance from the start [m] (~10 N on a held apple at Uniform 100) *Only in: Pluck perturb, Pluck perturb bump.* |
| Perturbation direction [deg] | `perturb_start.polar_theta_deg` | `0.0` | -360 – 360 | Live | perturbation direction within polar_plane [deg] (frontal: 0 = +Y, 90 = up) *Only in: Pluck perturb, Pluck perturb bump.* |
| Perturbation plane | `perturb_start.polar_plane` | `"frontal"` | `frontal` · `horizontal` · `sagittal` | Live | plane theta turns in: frontal (Y-Z) \| horizontal (X-Y) \| sagittal (X-Z) *Only in: Pluck perturb, Pluck perturb bump.* |
| Delay before the perturbation [s] | `perturb_start.start_delay_sec` | `1.5` | 0 – 10 | Live | the delay in fixed mode [s] *Only in: Pluck perturb.* |
| Grasp force [N] | `grasp.threshold_n` | `2.5` | 0.5 – 30 | Live | force on the apple that counts as a grasp, after the resting force is subtracted [N] *Only in: Pluck perturb bump.* |
| Delay after the grasp [s] | `grasp.delay_sec` | `0.0` | 0 – 10 | Live | the delay after the grasp in fixed mode [s]; 0 = at once *Only in: Pluck perturb bump.* |

<details>
<summary>All live settings (60)</summary>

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
| `resistance.stiffness_n_per_m` | `100.0` | 50 – 100 | felt stiffness of the pull [N/m] (live, from the next trial): 50 up to the base |
| `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.1` | 0.005 – 0.5 | pull from the baseline that counts as success (snap) [m] |
| `apple_pluck_impedance_control_displacement.force_release_shutdown_delay_sec` | `0.8` | 0 – 10 | after the snap, the apple stays plucked (no pull-back) at least this long before parking [s] |
| `move_to_start.target_joint_position` | `[0.0, -17.1, 0.0, -65.5, 0.0, 28.5, 0.0]` |  | start pose, joint angles A1..A7 [deg] |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0]` |  | park pose A1..A7 [deg] (live: first used when the next trial ends) |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
| `perturb_start.polar_r_m` | `0.1` | 0 – 0.175 | perturbation distance from the start [m] (~10 N on a held apple at Uniform 100) *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.polar_theta_deg` | `0.0` | -360 – 360 | perturbation direction within polar_plane [deg] (frontal: 0 = +Y, 90 = up) *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.polar_plane` | `"frontal"` | `frontal` · `horizontal` · `sagittal` | plane theta turns in: frontal (Y-Z) \| horizontal (X-Y) \| sagittal (X-Z) *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* *Only in: Pluck perturb.* |
| `perturb_start.start_delay_mode` | `"fixed"` | `fixed` · `random` | fixed = start_delay_sec every trial; random = uniform in [min, max] each trial *Only in: Pluck perturb.* |
| `perturb_start.start_delay_sec` | `1.5` | 0 – 10 | the delay in fixed mode [s] *Only in: Pluck perturb.* |
| `perturb_start.start_delay_min_sec` | `0.2` | 0 – 10 | the shortest delay in random mode [s] *Only in: Pluck perturb.* |
| `perturb_start.start_delay_max_sec` | `0.6` | 0 – 10 | the longest delay in random mode [s] *Only in: Pluck perturb.* |
| `perturb_start.baseline_settle_sec` | `1.0` | 0 – 10 | perturb only: wait after the perturbation before locking the pull baseline [s] *Only in: Pluck perturb.* |
| `grasp.threshold_n` | `2.5` | 0.5 – 30 | force on the apple that counts as a grasp, after the resting force is subtracted [N] *Only in: Pluck perturb bump.* |
| `grasp.hold_sec` | `0.03` | 0 – 0.5 | the force must stay above threshold_n this long -- rejects single-sample spikes [s] *Only in: Pluck perturb bump.* |
| `grasp.bump_speed_scale` | `3.0` | 0.25 – 3 | LIVE, applies at once, from the next bump: speed of the bump move (0.25-3) *Applies from the next move.* *Only in: Pluck perturb bump.* |
| `grasp.delay_mode` | `"fixed"` | `fixed` · `random` | fixed = delay_sec every trial; random = uniform in [delay_min_sec, delay_max_sec] each trial *Only in: Pluck perturb bump.* |
| `grasp.delay_sec` | `0.0` | 0 – 10 | the delay after the grasp in fixed mode [s]; 0 = at once *Only in: Pluck perturb bump.* |
| `grasp.delay_min_sec` | `0.0` | 0 – 10 | the shortest delay after the grasp in random mode [s] *Only in: Pluck perturb bump.* |
| `grasp.delay_max_sec` | `0.3` | 0 – 10 | the longest delay after the grasp in random mode [s] *Only in: Pluck perturb bump.* |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | trial-start (go) tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `1500` | 10 – 10000 | trial-start (go) tone: length [ms] |
| `audio_cue_snap.frequency_hz` | `2000` | 37 – 32767 | threshold-reached tone: pitch [Hz] |
| `audio_cue_snap.duration_ms` | `500` | 10 – 10000 | threshold-reached tone: length [ms] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | no pluck within this long after armed (perturb bump: no grasp within this long after the go cue) -> the trial ends (event response_timeout), no reward, park [s] |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `nsp_sync.enabled` | `true` |  | send a pulse at experiment start and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | the cabinet's address on the network this computer reaches it by (pulse commands go to its UDP 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | how long each pulse stays high [ms], 10-5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse at the snap; failures (timeout, early touch, safety trip, Stop) get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = no visual cues at all |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `visual_cue.colours.play` | `[0, 255, 0, 0]` | 0 – 255 | trial start -- green |
| `visual_cue.colours.snap` | `[0, 0, 0, 255]` | 0 – 255 | pull threshold reached, the reward -- white: the reward cue, the same in every task |

</details>

<details>
<summary>All per-run settings (77)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Uniform 100"` | `Uniform 100` · `Uniform 400` · `Uniform 1000` · `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `pluck_safety.update_rate` | `100` |  | check rate [Hz] |
| `pluck_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `pluck_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector (the flange) |
| `pluck_safety.max_displacement_m` | `0.0` |  | 0 = off: a pull goes where it goes; the floor is the limit here |
| `pluck_safety.max_speed_mps` | `0.0` |  | 0 = off: a monkey's pull may be fast |
| `pluck_safety.speed_trip_samples` | `5` |  | unused while the speed check is off |
| `pluck_safety.state_timeout_sec` | `0.5` |  | Stop if no robot state arrives within this time [s]. Normally lbr_state arrives every 10 ms. Use 0 to disable. |
| `pluck_safety.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `pluck_safety.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `resistance.base_stiffness_n_per_m` | `100.0` | 50 – 5000 | fallback base until the SmartPad app reports its profile [N/m] (per-run) |
| `resistance.elbow_min_deg` | `35.0` | 10 – 60 | the equilibrium never follows the elbow (A4) closer to straight than this [deg] |
| `resistance.park_wait_timeout_sec` | `5.0` | 0.5 – 30 | longest wait for the released arm to come to rest before parking [s] |
| `apple_pluck_impedance_control_displacement.update_rate` | `200` |  | Action loop rate [Hz] |
| `apple_pluck_impedance_control_displacement.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `apple_pluck_impedance_control_displacement.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `apple_pluck_impedance_control_displacement.cartesian_axis` | `"norm"` | `norm` · `x` · `y` · `z` | how the pull is measured: norm = 3-D distance; x \| y \| z = that base axis only |
| `apple_pluck_impedance_control_displacement.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `apple_pluck_impedance_control_displacement.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.joint_move_tolerance` | `0.01` |  | Maximum joint error at the target [rad] |
| `move_to_start.move_to_pos_v_max` | `[40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]` | 5 – 90 | peak joint speed [deg/s] (converted to rad/s in code) |
| `move_to_start.move_to_pos_a_max` | `2.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_start.move_to_pos_j_max` | `5.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_start.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_start.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_start.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_start.cartesian_move_tolerance` | `0.03` |  | apple within this of the start counts as arrived [m] (the soft spring sags ~cm) |
| `move_to_start.physical_arrival_timeout_sec` | `1.5` |  | stop waiting for the measured arm after this long, with a warning [s] (the soft spring can sag past the tolerance) |
| `move_to_park.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_park.joint_move_tolerance` | `0.15` |  | Maximum joint error at the target [rad] |
| `move_to_park.move_to_pos_v_max` | `[60.0, 60.0, 60.0, 60.0, 60.0, 60.0, 60.0]` | 5 – 90 | peak joint speed [deg/s] |
| `move_to_park.move_to_pos_a_max` | `4.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_park.move_to_pos_j_max` | `20.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park (per-run): kept slow: if the arm starts at the other park (not after a SmartPad app start), it crosses a straight elbow |
| `move_to_park.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_park.cartesian_move_tolerance` | `0.03` |  | Maximum distance from the park target at arrival [m] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `perturb_start.update_rate` | `200` |  | Action loop rate [Hz] *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.joint_move_tolerance` | `0.01` |  | Maximum joint error at the target [rad] *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.move_to_pos_v_max` | `[40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]` | 5 – 90 | peak joint speed [deg/s], per joint *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.move_to_pos_a_max` | `2.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.move_to_pos_j_max` | `5.0` | 1 – 150 | joint jerk limit [rad/s^3] *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.wait_for_physical_arrival` | `false` |  | Wait for the measured arm position to reach the target *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.cartesian_move_tolerance` | `0.03` |  | EE within this of the target counts as physically arrived [m] (only when waiting) *Only in: Pluck perturb, Pluck perturb bump.* |
| `perturb_start.physical_arrival_timeout_sec` | `0.0` |  | Wait this long for the measured arm position to reach the target [s]. Use 0 for no timeout. *Only in: Pluck perturb, Pluck perturb bump.* |
| `grasp.tare_sec` | `0.5` |  | the resting force is averaged over this last stretch of the quiet window, before the go cue [s]; &lt;= quiet_window_sec *Only in: Pluck perturb bump.* |
| `grasp.tare_max_n` | `10.0` |  | a resting force above this means the apple was held during the quiet window: keep the previous tare [N] *Only in: Pluck perturb bump.* |
| `grasp.jacobian_damping` | `0.02` |  | damping of the Jacobian inverse in the force estimate: larger = steadier near singularities, but reads force weaker *Only in: Pluck perturb bump.* |
| `grasp.ee_frame` | `"lbr_link_ee"` |  | the link the force is estimated at (the flange the apple is mounted on) *Only in: Pluck perturb bump.* |
| `grasp.debug_log_enabled` | `false` |  | print the measured force periodically while waiting for the grasp *Only in: Pluck perturb bump.* |
| `grasp.debug_log_rate_hz` | `5.0` |  | Debug log frequency [Hz] *Only in: Pluck perturb bump.* |
| `random_start.plane` | `"frontal"` | `frontal` · `horizontal` · `sagittal` | plane the offsets lie in: frontal (Y-Z, facing the monkey) \| horizontal (X-Y) \| sagittal (X-Z) *Only in: Pluck random start.* |
| `random_start.positions.C` | `[0.0, 0.0]` | -0.2 – 0.2 | the start pose itself *Only in: Pluck random start.* |
| `random_start.positions.N` | `[0.0, 0.05]` | -0.2 – 0.2 | 5 cm up *Only in: Pluck random start.* |
| `random_start.positions.NE` | `[0.0354, 0.0354]` | -0.2 – 0.2 | 5 cm up and to the monkey's right *Only in: Pluck random start.* |
| `random_start.positions.E` | `[0.05, 0.0]` | -0.2 – 0.2 | 5 cm to the monkey's right (+Y) *Only in: Pluck random start.* |
| `random_start.positions.SE` | `[0.0354, -0.0354]` | -0.2 – 0.2 | 5 cm down and to the monkey's right *Only in: Pluck random start.* |
| `random_start.positions.S` | `[0.0, -0.05]` | -0.2 – 0.2 | 5 cm down *Only in: Pluck random start.* |
| `random_start.positions.SW` | `[-0.0354, -0.0354]` | -0.2 – 0.2 | 5 cm down and to the monkey's left *Only in: Pluck random start.* |
| `random_start.positions.W` | `[-0.05, 0.0]` | -0.2 – 0.2 | 5 cm to the monkey's left (-Y) *Only in: Pluck random start.* |
| `random_start.positions.NW` | `[-0.0354, 0.0354]` | -0.2 – 0.2 | 5 cm up and to the monkey's left *Only in: Pluck random start.* |
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |

</details>
<!-- END GENERATED: reference -->

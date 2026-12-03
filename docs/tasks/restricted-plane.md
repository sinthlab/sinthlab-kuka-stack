# Restricted Plane

Move within a virtual fixture. The default is a sinusoidal rail.

**Status:** To confirm. <!-- One of: Design, Built, Rig-checked, In training, In use, Retired. Then the date and one sentence: "Built. Tests and demo mode only, not yet run on the rig (2026-12-03)." -->

<!-- stub -->
<!-- Delete the stub marker above once every written section is filled in. The comments below say what goes in each
section (docs/tasks/README.md has the full standard); delete them as you go. Write "None." under a section that has
nothing to say rather than removing it. -->

## At a glance

> **Not written yet.** Until it is, the description of this task is in the root README: [Scenario 2 — Move Restricted on a Plane](../../README.md#scenario-2--move-restricted-on-a-plane). The settings reference at the end of this page is complete and current.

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
### `restricted_plane`

| | |
|---|---|
| Dashboard | Experiments › Restricted Plane |
| Parameter file | [`virtual_fixtures_params.yaml`](../../sinthlab_bringup/config/virtual_fixtures_params.yaml) |
| Launch file | [`iiwa7_move_restricted_plane.launch.py`](../../sinthlab_bringup/launch/iiwa7_move_restricted_plane.launch.py) |
| Orchestrator node | `restricted_plane_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Uniform 1000; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Does not apply: the YAML and today's edits only. |
| Settings | 42 live, 73 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Pull threshold [m] | `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.12` | 0.005 – 0.5 | Live | pull from the baseline that counts as success (snap) [m]; the floor is 14 cm below the start |
| Time to respond [s] | `response_timeout_sec` | `30.0` | 2 – 600 | Live | no pull past the threshold within this long after armed -> the trial ends (event response_timeout), no reward, park [s] |
| Quiet window [s] | `quiet_window_sec` | `0.5` | 0 – 60 | Live | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| Fixture | `virtual_fixture_profile` | `"sine_wave"` | `bounding_box` · `cylinder_tube` · `flat_table` · `simple_plane` · `sine_wave` | Per-run | which block under virtual_fixtures is active |

<details>
<summary>All live settings (42)</summary>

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
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | trial-start (go) tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `1500` | 10 – 10000 | trial-start (go) tone: length [ms] |
| `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.12` | 0.005 – 0.5 | pull from the baseline that counts as success (snap) [m]; the floor is 14 cm below the start |
| `apple_pluck_impedance_control_displacement.force_release_shutdown_delay_sec` | `0.8` | 0 – 10 | after the snap, hold the arm frozen this long, then park [s] |
| `move_to_park.target_joint_position` | `[0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0]` |  | park pose A1..A7 [deg] (live: first used when the next trial ends) |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
| `audio_cue_snap.frequency_hz` | `2000` | 37 – 32767 | threshold-reached tone: pitch [Hz] |
| `audio_cue_snap.duration_ms` | `500` | 10 – 10000 | threshold-reached tone: length [ms] |
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | no pull past the threshold within this long after armed -> the trial ends (event response_timeout), no reward, park [s] |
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
<summary>All per-run settings (73)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Uniform 1000"` | `Uniform 100` · `Uniform 400` · `Uniform 1000` · `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
| `smartpad.damping` | `0.7` | `0.1` · `0.2` · `0.3` · `0.7` · `1.0` | Cartesian damping ratio D0: 0.1, 0.2, 0.3, 0.7 or 1.0 |
| `smartpad.nullspace_stiffness` | `30.0` | `30.0` · `15.0` · `5.0` | elbow (null-space) stiffness [Nm/rad]: 30, 15 or 5 |
| `floor.height_m` | `0.88` | 0 – 1.3 | Floor height above ground [m] |
| `floor.reference` | `"apple_bottom"` | `apple_bottom` · `base_edge` | Point kept above the floor (apple_bottom or base_edge, the lowest edge of the Ø188 base) |
| `floor.trip_margin_m` | `0.03` | 0 – 0.2 | Distance below the floor that triggers a trial abort and park [m] |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the fixture works in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link the fixture constrains |
| `move_to_start.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_start.target_joint_position` | `[0.0, -4.16, 0.15, -49.23, 3.88, 41.27, 0.0]` |  | start pose, joint angles A1..A7 [deg]: EE (0.38, 0.01, 1.03) m, tool along +X; the maze's end-effector pose, elbow A4 &lt; 0 |
| `move_to_start.cartesian_move_tolerance` | `0.03` |  | EE position tolerance [m] to consider the move arrived |
| `move_to_start.joint_move_tolerance` | `0.01` |  | Maximum joint error at the target [rad] |
| `move_to_start.move_to_pos_v_max` | `[40.0, 40.0, 40.0, 40.0, 40.0, 40.0, 40.0]` | 5 – 90 | peak joint speed [deg/s] |
| `move_to_start.move_to_pos_a_max` | `2.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_start.move_to_pos_j_max` | `5.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_start.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_start.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_start.wait_for_physical_arrival` | `false` |  | Wait for the measured arm position to reach the target |
| `move_to_start.physical_arrival_timeout_sec` | `0.0` |  | Wait this long for the measured arm position to reach the target [s]. Use 0 for no timeout. |
| `apple_pluck_impedance_control_displacement.update_rate` | `200` |  | Action loop rate [Hz] |
| `apple_pluck_impedance_control_displacement.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `apple_pluck_impedance_control_displacement.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `apple_pluck_impedance_control_displacement.cartesian_axis` | `"z"` | `norm` · `x` · `y` · `z` | how the pull is measured: norm = 3-D distance; x \| y \| z = that base axis only |
| `apple_pluck_impedance_control_displacement.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `apple_pluck_impedance_control_displacement.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.update_rate` | `200` |  | Action loop rate [Hz] |
| `move_to_park.cartesian_move_tolerance` | `0.03` |  | Maximum distance from the park target at arrival [m] |
| `move_to_park.joint_move_tolerance` | `0.15` |  | Maximum joint error at the target [rad] |
| `move_to_park.move_to_pos_v_max` | `[60.0, 60.0, 60.0, 60.0, 60.0, 60.0, 60.0]` | 5 – 90 | peak joint speed [deg/s] |
| `move_to_park.move_to_pos_a_max` | `4.0` | 0.5 – 20 | joint acceleration limit [rad/s^2] |
| `move_to_park.move_to_pos_j_max` | `20.0` | 1 – 150 | joint jerk limit [rad/s^3] |
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park (per-run): kept slow: if the arm starts at the other park (not after a SmartPad app start), it crosses a straight elbow |
| `move_to_park.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_park.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `move_to_park.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `move_to_park.physical_arrival_timeout_sec` | `10.0` |  | Wait this long for the measured arm position to reach the target before issuing a warning [s] |
| `nsp_sync.experiment_start_output` | `3` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed once per run, before trial 1 |
| `end_effector.fsr_rate_hz` | `100` | 0 – 200 | force samples per second recorded into the trial file; 0 = off |
| `visual_cue.serial_port` | `"/dev/ttyUSB0"` |  | the StarTech adapter's port in WSL (serial trigger only) |
| `visual_cue.remote_board` | `"192.168.4.1"` |  | the cue board's address on its own Wi-Fi network (wifi trigger only) |
| `plane_safety.update_rate` | `100` |  | Action loop rate [Hz] |
| `plane_safety.base_frame` | `"lbr_link_0"` |  | TF frame positions are measured in |
| `plane_safety.ee_frame` | `"lbr_link_ee"` |  | TF frame of the end effector being tracked |
| `plane_safety.max_displacement_m` | `0.3` |  | abort if the EE gets farther than this from the trial start [m] |
| `plane_safety.max_speed_mps` | `1.8` |  | abort if the EE moves faster than this [m/s] |
| `plane_safety.speed_trip_samples` | `5` |  | consecutive over-speed samples needed to trip (filters single-sample noise) |
| `plane_safety.state_timeout_sec` | `0.5` |  | Stop if no robot state arrives within this time [s]. Normally lbr_state arrives every 10 ms. Use 0 to disable. |
| `plane_safety.debug_log_enabled` | `false` |  | Enable periodic debug logging for this action |
| `plane_safety.debug_log_rate_hz` | `2.0` |  | Debug log frequency [Hz] |
| `virtual_fixture_profile` | `"sine_wave"` | `bounding_box` · `cylinder_tube` · `flat_table` · `simple_plane` · `sine_wave` | which block under virtual_fixtures is active |
| `virtual_fixtures.max_target_step_m` | `0.05` |  | max move of the commanded equilibrium per tick [m] -- a jerk guard |
| `virtual_fixtures.anchor_settle_sec` | `0.0` |  | wait this long after the fixture starts before anchoring it [s] |
| `virtual_fixtures.anchor_on_measured` | `false` |  | anchor on the measured pose (true) rather than the commanded one |
| `virtual_fixtures.simple_plane.type` | `"plane"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.simple_plane.restricted_axis` | `"y"` | `x` · `y` · `z` | locked base axis (x \| y \| z); the other two stay free |
| `virtual_fixtures.bounding_box.type` | `"cartesian_box"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.bounding_box.z_min` | `0.3` |  | floor: EE kept above this height [m] |
| `virtual_fixtures.bounding_box.x_min` | `0.2` |  | EE kept at X at or above this [m] |
| `virtual_fixtures.bounding_box.x_max` | `0.5` |  | EE kept at X at or below this [m] |
| `virtual_fixtures.flat_table.type` | `"cartesian_box"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.flat_table.z_min` | `0.3` |  | table surface: EE kept above this height [m] |
| `virtual_fixtures.cylinder_tube.type` | `"cylinder"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.cylinder_tube.radius` | `0.4` |  | EE kept within this horizontal distance of the axis [m] |
| `virtual_fixtures.cylinder_tube.center_x` | `0.0` |  | cylinder axis X [m] |
| `virtual_fixtures.cylinder_tube.center_y` | `0.0` |  | cylinder axis Y [m] |
| `virtual_fixtures.sine_wave.type` | `"sinusoid"` |  | geometry class: plane \| cartesian_box \| cylinder \| sinusoid \| maze |
| `virtual_fixtures.sine_wave.amplitude` | `0.04` |  | sideways swing of the rail [m] -- this sets the force |
| `virtual_fixtures.sine_wave.spatial_freq` | `30.0` |  | rail frequency along the pull [rad/m]; wavelength = 2\*pi / this |
| `virtual_fixtures.sine_wave.pull_axis` | `"z"` |  | axis the operator pulls along (free) |
| `virtual_fixtures.sine_wave.osc_axis` | `"y"` |  | axis the rail swings in |

</details>
<!-- END GENERATED: reference -->

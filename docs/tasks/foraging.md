# Foraging

Search the arena for hidden rewards. One environment per session, new each day.

**Status:** To confirm. <!-- One of: Design, Built, Rig-checked, In training, In use, Retired. Then the date and one sentence: "Built. Tests and demo mode only, not yet run on the rig (2026-12-03)." -->

<!-- stub -->
<!-- Delete the stub marker above once every written section is filled in. The comments below say what goes in each
section (docs/tasks/README.md has the full standard); delete them as you go. Write "None." under a section that has
nothing to say rather than removing it. -->

## At a glance

> **Not written yet.** Until it is, the description of this task is in the root README: [Scenario 8 — Foraging](../../README.md#scenario-8--foraging-hidden-reward-zones-one-environment-per-session). The settings reference at the end of this page is complete and current.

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
### `forage`

| | |
|---|---|
| Dashboard | Experiments › Foraging |
| Tabs | **Plane** · 3-D (default in bold). They set `free_move.rail_axis`, per-run: chosen before Start. |
| Parameter file | [`forage.yaml`](../../sinthlab_bringup/config/forage.yaml) |
| Launch file | [`iiwa7_forage.launch.py`](../../sinthlab_bringup/launch/iiwa7_forage.launch.py) |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard). Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 66 live, 76 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Zones | `forage.n_zones` | `1` | 1 – 6 | Per-run | how many hidden zones; train with one large zone, then several smaller |
| Zone radius [m] | `forage.zone_radius_m` | `0.03` | 0.01 – 0.06 | Per-run | each zone's radius [m] |
| Arena shape | `free_move.box.shape` | `"rectangle"` | `rectangle` · `ellipse` | Per-run | the arena's shape: rectangle \| ellipse (the ellipse, or ellipsoid in 3-D, inscribed in the box). Per-run |
| Dwell to pay [s] | `forage.dwell_sec` | `0.0` | 0 – 5 | Live | LIVE: the hand must stay in a zone this long before it pays [s]; 0 = on entry; raise over training |
| Warm-zone cue | `warm.mode` | `"schedule"` | `schedule` · `always` · `off` | Live | schedule \| always \| off |
| Warm radius at first [x zone] | `warm.start_factor` | `2.5` | 1 – 6 | Live | the warm radius at first, as a multiple of the zone radius (>= 1) |
| Trials to shrink | `warm.shrink_trials` | `5` | 0 – 50 | Live | trials over which the warm radius shrinks to the zone radius |
| Trials to fade | `warm.fade_trials` | `5` | 0 – 50 | Live | then trials over which the cue's brightness falls to off |
| Probe trials [fraction] | `probe.probability` | `0.0` | 0 – 1 | Live | chance that a trial is a probe, from after_trial on; 0 = none (unrewarded trials weaken learning) |
| Search time limit [s] | `forage.time_limit_sec` | `60.0` | 5 – 600 | Live | LIVE: the longest search from the go [s] (response_timeout); the zones found by then have paid |
| Environment (0 = today's) | `forage.seed` | `0` |  | Per-run | 0 = today's environment (from the date and the monkey: the same all day, new each day); any other number repeats that environment |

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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Unused: every trial is one search |
| `forage.time_limit_sec` | `60.0` | 5 – 600 | LIVE: the longest search from the go [s] (response_timeout); the zones found by then have paid |
| `forage.dwell_sec` | `0.0` | 0 – 5 | LIVE: the hand must stay in a zone this long before it pays [s]; 0 = on entry; raise over training |
| `forage.probe_sec` | `20.0` | 5 – 120 | LIVE: how long a probe trial lasts [s] |
| `warm.mode` | `"schedule"` | `schedule` · `always` · `off` | schedule \| always \| off |
| `warm.start_factor` | `2.5` | 1 – 6 | the warm radius at first, as a multiple of the zone radius (>= 1) |
| `warm.shrink_trials` | `5` | 0 – 50 | trials over which the warm radius shrinks to the zone radius |
| `warm.fade_trials` | `5` | 0 – 50 | then trials over which the cue's brightness falls to off |
| `probe.probability` | `0.0` | 0 – 1 | chance that a trial is a probe, from after_trial on; 0 = none (unrewarded trials weaken learning) |
| `probe.after_trial` | `10` | 1 – 500 | probes only from this trial on (after the cue has faded) |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | unused here: a search's limit is forage.time_limit_sec (this one is the monkey profile's pacing) |
| `audio_cue.enabled` | `true` |  | Enable audio cues |
| `audio_cue_play.frequency_hz` | `1500` | 37 – 32767 | go tone: pitch [Hz] |
| `audio_cue_play.duration_ms` | `500` | 10 – 10000 | go tone: length [ms] |
| `audio_cue_reward.frequency_hz` | `1800` | 37 – 32767 | reward tone: pitch [Hz] |
| `audio_cue_reward.duration_ms` | `300` | 10 – 10000 | reward tone: length [ms] |
| `audio_cue_end.frequency_hz` | `800` | 37 – 32767 | end tone: pitch [Hz] |
| `audio_cue_end.duration_ms` | `350` | 10 – 10000 | confirmation tone: length [ms] |
| `nsp_sync.enabled` | `true` |  | send a pulse at Start (experiment start) and at every trial start and trial end |
| `nsp_sync.cabinet_ip` | `"172.31.1.147"` |  | Cabinet address for pulse commands (UDP port 30002) |
| `nsp_sync.trial_start_output` | `1` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) pulsed at trial start |
| `nsp_sync.trial_end_output` | `2` | `1` · `2` · `3` · `4` | EL2124 output (1-4) pulsed at trial end |
| `nsp_sync.pulse_width_ms` | `500` | 10 – 5000 | Time each pulse stays high [ms], from 10 to 5000 |
| `reward_pulse.enabled` | `true` |  | send the reward pulse when a zone pays (event zone, once per zone per trial); a probe, no response, early touch, safety trip and Stop get none |
| `reward_pulse.output` | `4` | `1` · `2` · `3` · `4` | EL2124 output (1-4, front jack SYNC 1-4) cabled to the reward box's NSP jack; must differ from the nsp_sync outputs |
| `reward_pulse.pulse_ms` | `500` | 10 – 5000 | Valve open time per pulse [ms], from 10 to 5000 |
| `reward_pulse.count` | `1` | 1 – 10 | Pulses per reward. Each pulse lasts pulse_ms. Use analysis/reward_calibration.py --burst to calibrate multiple pulses. |
| `reward_pulse.gap_ms` | `300` | 100 – 5000 | Time the valve stays closed between pulses [ms], from 100 to 5000 |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.quarters` | `[0, 1, 2, 3]` | 0 – 3 | the whole ring, for the go cue |
| `ring_cue.colours.go` | `[0, 255, 0, 0]` | 0 – 255 | the cue -- green |
| `ring_cue.colours.warm` | `[255, 96, 0, 0]` | 0 – 255 | the warm-zone cue -- amber, dimmed by the trial's brightness; no other cue uses it |
| `ring_cue.colours.reward` | `[0, 0, 0, 255]` | 0 – 255 | the reward cue, the same in every task: the whole ring white with every reward given, until the hand lets go (1 s for a reward mid-session) |

</details>

<details>
<summary>All per-run settings (76)</summary>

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
| `experiment` | `"forage"` |  | Foraging: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `forage.seed` | `0` |  | 0 = today's environment (from the date and the monkey: the same all day, new each day); any other number repeats that environment |
| `forage.n_zones` | `1` | 1 – 6 | how many hidden zones; train with one large zone, then several smaller |
| `forage.zone_radius_m` | `0.03` | 0.01 – 0.06 | each zone's radius [m] |
| `forage.min_gap_m` | `0.02` | 0 – 0.1 | zones at least this far apart, edge to edge [m] |
| `forage.wall_margin_m` | `0.005` | 0 – 0.05 | zones at least this far inside the arena's walls [m] |
| `forage.start_clear_m` | `0.03` | 0 – 0.1 | zones at least this far from the start, edge to centre [m] |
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
| `free_move.box.preset` | `"custom"` | `standard` · `more_x` · `most_x` · `centred` · `custom` | foraging's arena is always the custom box: the six values below |
| `free_move.box.shape` | `"rectangle"` | `rectangle` · `ellipse` | the arena's shape: rectangle \| ellipse (the ellipse, or ellipsoid in 3-D, inscribed in the box). Per-run |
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

- `space`: plane (the plane facing him) or 3-D
- `arena`: the arena's shape
- `seed`: the environment's seed (the same all session)
- `n_zones`: zones in the environment
- `n_found`: zones found (paid) this trial
- `all_found`: 1 = every zone found, 0 = not, blank = a probe or no search
- `found_order`: the zones in the order found (their index)
- `t_first_s`: the first zone's reward, from the go cue [s]
- `t_all_s`: the last zone's reward when all were found, from the go cue [s]
- `revisits`: entries into a zone already emptied this trial (working-memory errors)
- `path_m`: the hand's path length during the search [m] (in the plane, or in 3-D)
- `warm_factor`: the warm radius this trial, as a multiple of the zone radius
- `warm_brightness`: the warm-zone cue's brightness this trial (0 = off)
- `warm_on_s`: time the warm-zone cue was lit [s]
- `probe`: 1 = a probe trial (no cue, no rewards)
- `dwell_s`: the dwell a zone needed to pay [s]

**sessions.csv**

- `n_searches`: trials with a search (not probes, not aborted)
- `pct_all_found`: searches that found every zone [%]
- `t_all_first3_s`: median time to find all, first 3 such trials [s]
- `t_all_last3_s`: median time to find all, last 3 such trials [s]
- `seed`: the environment's seed

</details>
<!-- END GENERATED: reference -->

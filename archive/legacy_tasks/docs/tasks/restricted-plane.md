# Restricted Plane

Move within a virtual fixture. The default is a sinusoidal rail.

**Status:** To confirm. Developed on the rig by Navin Modi from 2026-05; no monkey sessions are recorded in the repository and the checks below are not yet dated (2026-12-04).

## At a glance

- **What it measures:** a pull of the apple, as in Apple Pluck, along a path the arm imposes. By default the path is a sine-shaped rail that swings his hand sideways as he pulls down. The arm moves freely along the path and a spring pulls it back when he pushes off it (a virtual fixture).
- **One trial:** after the go cue he pulls the apple 12 cm down, following the rail.
- **Juice:** at the snap, when the apple is `cartesian_displacement_threshold_m` (0.12 m) from where it was at the go, measured along the vertical only, with the reward cue: the reward tone (800 Hz) and the whole ring white for 1 s. The arm then holds for 0.8 s and parks, whether or not he has let go.
- **Variants:** no tabs. **Fixture** on the front page (`virtual_fixture_profile`, per run) picks the geometry: `sine_wave` (default), `simple_plane`, `bounding_box`, `flat_table` or `cylinder_tube`.
- **Where it sits:** an experiment of its own (Navin Modi's), not a training step. Nothing in the repository places it in the training sequence yet.
- **Arm:** the start pose puts the end effector at about (0.38, 0.01, 1.03) m, the apple level toward him: the maze's end-effector pose with the elbow bent the other way. SmartPad "Uniform 1000", damping 0.7, elbow 30, park elbow negative (as Apple Pluck); the `kuka_clik_controller`.
- **Easy to get wrong:** the snap is judged on the vertical distance only, in either direction, whatever the fixture. With a fixture other than `sine_wave`, sideways or in-and-out movement never ends the trial. The monkey's profile does not apply: the feel, the timing and the reward come from the YAML and today's edits.

## The trial

1. **Park, then the start.** The arm waits at park for `move_to_park.hold_sec` (2 s), moves to the start pose on the joint controller (`at_start`), then hands over to the CLIK.
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s; guarded, see the root README, [The quiet window](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch tone (220 Hz, 800 ms), yellow flashes, no juice, a quick park and a penalty wait of `quiet_gate.penalty_sec` (5 s).
3. **The go.** The whole ring lights green for about 0.3 s (`cue_preview`), then goes dark as the go tone plays (1500 Hz, 800 ms; `cue_go`). Once the tone and the light-off are confirmed, `armed`. The cues are the same in every task (root README, [The cues](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-cues-the-same-in-every-task)).
4. **The fixture goes live at `armed`.** It is anchored on the start pose as commanded, and the pull's baseline is locked at the same moment. The response clock starts.
5. **The pull.** With `sine_wave` the apple is free along the vertical and held on the rail sideways: the rail reaches 4 cm to his left about 5 cm down, comes back to the centre about 10.5 cm down and is 2 cm to his right at 12 cm. Pushing off it stretches the cabinet spring (Uniform 1000: 10 N per cm). In and out is pinned. The [floor](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-floor--a-height-the-end-effector-never-goes-below) (0.88 m, apple bottom) is 14 cm below the start.
6. **The snap.** At 0.12 m from the baseline: `snap`, `trial_end`, the reward pulse, and with it the reward cue: the reward tone (800 Hz, 800 ms) and the whole ring solid white for 1 s. The fixture stops and the arm holds where it is for `force_release_shutdown_delay_sec` (0.8 s), then hands back to the joint controller (`recover_start`) and parks at the normal speed. It does not wait for him to let go, and there is no quick retreat: unlike Apple Pluck's snatch, this task keeps its 0.8 s hold.
7. **No snap** within `response_timeout_sec` (30 s) of `armed` ends the trial as `response_timeout` ([The response time-out](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-response-time-out--no-response-no-reward)): silent, ring dark, and the arm parks at once.
8. **The runaway stop** (`plane_safety`): farther than 0.3 m from the trial's start, faster than 1.8 m/s for 5 samples in a row, below the floor by `floor.trip_margin_m`, or no robot state for 0.5 s ends the trial as `safety_trip` and parks at once, with no cue.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `snap` | The apple 0.12 m above or below the baseline; then the 0.8 s hold and the park | Yes | Reward tone (800 Hz, 800 ms); whole ring solid white for 1 s | Success |
| `response_timeout` | No snap within `response_timeout_sec` of `armed` | No | Silent; ring dark | Failure |
| `early_touch` | Hand on the apple before the go | No | Early-touch tone (220 Hz, 800 ms); yellow flashes | Failure |
| `safety_trip`, `stop_requested`, `paused` | A runaway limit, **Stop** or **Pause** | No | | Aborted |
| `go_cue_failed` | The ring or the tone not confirmed within 0.25 s | No | | Aborted; the arm stays at the start |

The reward is `reward_pulse.*` from the YAML; the monkey's profile does not set it. The reward cue comes only with a reward actually given: with `reward_pulse.enabled` off the snap plays no tone and the ring stays dark. **Stop** cancels any reward pulse still to come.

## Variants

No tabs. **Fixture** (`virtual_fixture_profile`) is chosen before **Start** and holds for the run, as do the numbers of each geometry. In every fixture the tool's orientation is held at the start's.

| **Fixture** | What the arm allows (base frame) |
|---|---|
| `sine_wave` (default) | A rail through the start: free along Z, X pinned, Y held on start + `amplitude` × sin(`spatial_freq` × Z travel): 0.04 m and 30 rad/m, a 21 cm wavelength |
| `simple_plane` | Y locked at the start (`restricted_axis`); X (toward and away from him) and Z free |
| `bounding_box` | X between 0.2 and 0.5 m and Z above 0.3 m; free inside |
| `flat_table` | Z above 0.3 m; free otherwise |
| `cylinder_tube` | Within 0.4 m horizontally of the robot's vertical axis; the start is 0.38 m from it |

The 0.3 m heights of `bounding_box` and `flat_table` are far below the start and the floor, so the floor binds first: `flat_table` adds nothing to it. `virtual_fixture_profile` and each geometry's numbers are in `virtual_fixtures_params.yaml`.

### How the fixture works

`kuka_clik_controller` streams the cabinet spring's equilibrium: his measured pose projected onto the region the fixture allows, with the tool's orientation held. Along a free axis the equilibrium tracks the arm, so the spring's error, and its force, is about zero whatever the stiffness. Off the region the equilibrium stays put, and the cabinet's Cartesian impedance (1000 Hz) pulls the arm back. The walls are soft impedance walls that yield to a sudden jerk at 1 kHz, the safer behaviour with an animal; the software (`MoveRestrictedOnAPlaneAction`) only keeps the equilibrium inside the region.

Apple Pluck runs on the same SmartPad app and the same cabinet impedance, but streams joint positions on `lbr_joint_position_command_controller`: an omnidirectional spring toward one pose. Here a Cartesian pose on the CLIK gives free motion within the fixture and a firm wall outside it. On "Uniform 1000" X is pinned and Y held to the rail, while Z, the pull axis, stays free because the equilibrium tracks it.

## Settings to know

**Before the first session**

- **Fixture** and its geometry (per run). For `sine_wave`, `amplitude` sets the force: pulling straight down leaves him at most `amplitude` off the rail, 40 N at Uniform 1000. `spatial_freq` sets the wavelength (2π / `spatial_freq`). The rail reads as a wave only if the pull covers about one wavelength; at the 0.12 m threshold the default covers just over half of one. Keep the slope (`amplitude` × `spatial_freq`, 1.2 now) moderate: the YAML notes explain why.
- If the pull feels heavy while moving, rather than at the rail, that is tracking lag, not stiffness: raise `kuka_clik_controller.max_linear_velocity` ([How the fixture works](#how-the-fixture-works); root README, [Scenario quick reference](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#scenario-quick-reference)).

**Between sessions, as he learns**

- **Pull threshold** (`apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m`). The floor is 14 cm below the start, so a downward pull meets the floor's soft wall at about 0.14 m: keep the threshold below that. The dashboard checks this for Apple Pluck but not for this task.
- **Quiet window** (`quiet_window_sec`), or the staircase `quiet_ramp.*`: lengthen it as he learns to wait.
- The reward, `reward_pulse.pulse_ms` and `reward_pulse.count`: set here, not by the monkey's profile.
- The hold after the snap, `apple_pluck_impedance_control_displacement.force_release_shutdown_delay_sec` (0.8 s, live): how long the arm stays put before it parks. The reward tone (0.8 s) ends as the park begins.

**Live, during a run**

The threshold, **Time to respond**, the quiet window, the hold after the snap, the reward, the cue switches (`audio_cue.enabled`, `visual_cue.*`) and the move speeds are live (from the next trial; the move speeds from the next move). The fixture and its geometry, the start pose and the runaway limits are not. The cue tones and colours are not settings: they are the same in every task, and the dashboard shows them read-only under Fixed.

## Training

Nothing is documented about training on this task. Suggested; not yet tried with a monkey:

1. **Before this task:** Apple Pluck, so that he knows a pull past the threshold earns juice. The go cue, the threshold and the reward cue work the same way here; the fixture is what is new.
2. **First sessions** with `sine_wave` at a small `amplitude` (a nearly straight rail), raising it between sessions.

No criterion is set. Follow % success in `sessions.csv` and `outcome_latency_s` (go to snap) in `trials.csv`.

## Before the first session

Do these without a monkey, from `kuka test`:

- [ ] The SmartPad app, started with Restricted Plane selected on the dashboard, shows the dashboard's six settings in one dialog, "Uniform 1000" and **Park pose** elbow negative among them.
- [ ] At **Start**, the log says "First move: the arm is on this task's side of the elbow" and the first move to park is short; with the app holding the elbow-positive park instead (after a maze run), **Start** waits for **Use** on the SmartPad, which moves the arm to this park first.
- [ ] After **Start** the arm parks, then goes to the start: the apple level and pointing at the chair, about 1.02 m above the ground at its bottom.
- [ ] After the go, pulling the apple down follows the sine rail (left, back to the centre, then right), and a push off the rail sideways or in and out meets a spring that grows with distance.
- [ ] At 12 cm: the 800 Hz reward tone (800 ms), the whole ring solid white for 1 s with no spinning, and the reward pulse. The arm holds about 0.8 s, then parks. Check that the park move is acceptable with a hand still on the apple.
- [ ] A push during the quiet window gives the 220 Hz tone (800 ms) and yellow flashes, a quick park and a 5 s wait.
- [ ] No pull for 30 s: the trial ends in silence and the arm parks.
- [ ] Any other **Fixture** you plan to use feels as described under Variants.

## Running a session

- **Start the SmartPad app with Restricted Plane selected** on the dashboard, once per session, so it hands over at this task's park (elbow negative, the same as Apple Pluck's). It stays alive across runs; if it holds the other park, **Start** waits for **Use** on the SmartPad, which moves the arm here first (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)).
- **At Start**, ROS checks the measured elbow against that park, the arm makes one short, slow move to park, then trial 1 begins at once. There is no pre-task calibration and no wait for **Resume**: have the monkey in place first, or press **Pause** and then **Resume** when he is.
- **First move refused** (dashboard): the arm's elbow bends the other way from this task's park, or is within 10 deg of straight, usually an older app, or one the dashboard cannot hear, started for an elbow-positive task. Nothing moves. Press **Stop**, restart the SmartPad app with Restricted Plane selected, then **Start** again.
- **The status card** follows `trial_start`, `at_start`, `cue_go`, `armed`, `snap`, `trial_end`, `recover_start`.
- **Go cue not confirmed** (`go_cue_failed`): the log says so and the arm stays at the start. Press **Stop**.
- **"No valid robot state"** during the quiet window: the window needs fresh, valid joint readings and waits until they return (`quiet_state_wait`, then `quiet_state_ok`). Check FRI; **Stop** or **Pause** ends the trial.
- **Pause** or **Stop** (root README, [Running an experiment](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#running-an-experiment)): nothing carries over between trials in this task, so a Pause only saves the restart.

No problems recorded yet with a monkey.

## Data

**Events:** `trial_start`, `at_start`, the go cue's events (`cue_preview`, `cue_go` and their confirmations), `armed`, then `snap` or another outcome, `trial_end`, `recover_start`. `quiet_state_wait` and `quiet_state_ok` appear when the quiet window waited for robot state.

**Per sample:** `disp_m`, the distance along Z from the baseline locked at `armed` (`nan` before it and after the hold that follows the snap); see the root README, [Apple pluck / perturb only](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#apple-pluck--perturb-only). The apple's force sensor columns are recorded too (`end_effector.fsr_rate_hz` 100).

**Sidecar:** `threshold_m` and `fixture` (the profile and its geometry), with the full parameter dump. Each entry of `rewards` has a `burst` id; when **Stop** cuts a burst short, the trial that earned it gains `issued` and `cancelled`.

**Learning measures:** this task adds no columns to `trials.csv` or `sessions.csv`. Use `success` and `outcome_latency_s`, and `disp_m` for the shape of each pull.

## Code

- [`orchestrators/restricted_plane_orchestrator.py`](../../sinthlab_bringup/orchestrators/restricted_plane_orchestrator.py): the trial.
- [`actions/move_restricted_on_a_plane.py`](../../sinthlab_bringup/sinthlab_bringup/actions/move_restricted_on_a_plane.py): the fixtures (also the base of the Maze's fixed rails).
- [`actions/cartesian_impedance_displacement_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/cartesian_impedance_displacement_monitor.py): the pull and the snap, shared with Apple Pluck.
- [`actions/safety_stop_monitor.py`](../../../../sinthlab_bringup/sinthlab_bringup/actions/safety_stop_monitor.py): the runaway stop (`plane_safety`).
- [`actions/park_move.py`](../../../../sinthlab_bringup/sinthlab_bringup/actions/park_move.py): the park move and the first move's elbow check; [`helpers/standard_cues.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the cues every task shares.
- No tests of the trial; the fixture needs ROS and optas. [`test_standard_cues.py`](../../../../sinthlab_bringup/test/test_standard_cues.py) checks its cues and that its snap sends the white reward ring.

## Open questions and history

- Open (Navin): the `bounding_box` and `flat_table` heights (Z above 0.3 m) are far below the start and the floor. Were they set for an earlier start pose?
- Open: a 12 cm push up also counts as a snap (the distance is taken in either direction). Intended?
- Open: the `sine_wave` notes in the YAML size the wave for a 20 cm pull, but the threshold is 12 cm and the floor 14 cm below the start, so he feels just over half a wave.
- Open: the other tasks now snatch after a 0.5 s hold, at the quick-retreat speed; this task holds 0.8 s and parks at the normal speed. Should it snatch too?
- Open: where this task sits in training.
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#25): no task waits for release any more except the fixed-rail Maze; Apple Pluck and the free-move tasks snatch. This task keeps its 0.8 s hold (`force_release_shutdown_delay_sec`), which already did not wait for release.
- 2026-12-04 (#37): the same cues in every task (Zach, 2026-12-03; every tone 800 ms after the rig test on 2026-12-04). The snap plays the 800 Hz reward tone (it was 2000 Hz, 0.5 s) and the whole ring solid white for 1 s, sent whole instead of the board's saved pattern; only when the reward is given. The go tone is 800 ms (it was 1.5 s).
- 2026-12-04 (#39): the SmartPad app hands over at the selected task's own park (elbow negative here) and asks a sixth question, **Park pose**; the dashboard's settings line carries `park=`. Before the first move, ROS refuses to move if the measured elbow is on the other side or within 10 deg of straight (Zach approved the design on 2026-12-04).
- 2026-12-04 (#30): the quiet window needs fresh, valid robot state, and waits (`quiet_state_wait`) when it has none. (#34): **Stop** cancels every reward pulse still to come.
- 2026-12-03: page written from the README and the code.
- 2026-12-02: the SmartPad app's settings sent by the dashboard; the app hands over to ROS at the Apple Pluck park, which is this task's park (Zach).
- 2026-11-25: early touch ends with a quick park and two yellow flashes; quiet window 0.5 s to begin training, with an optional staircase (Zach).
- 2026-11-24: **Pause** and **Resume** in every task; one reward cue in every task, the whole ring white (Zach).
- 2026-11-04: the start moved to the maze's end-effector pose, and the threshold set to 0.12 m (Navin).
- 2026-08-24: back to the CLIK controller for this task and the maze, after trying torque control from 2026-08-14 (Navin).
- 2026-06-01: moved to the CLIK controller, to separate the hardware and ROS stacks (Navin).
- 2026-05-13: the simple plane added; the sinusoid constraint made stricter (Navin).
- 2026-05-06: first version, the arm restricted to a plane (Navin).

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML, then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `restricted_plane`

| | |
|---|---|
| Dashboard | Experiments › Restricted Plane |
| Parameter file | [`virtual_fixtures_params.yaml`](../../sinthlab_bringup/config/virtual_fixtures_params.yaml) |
| Launch file | [`iiwa7_move_restricted_plane.launch.py`](../../sinthlab_bringup/launch/iiwa7_move_restricted_plane.launch.py) |
| Orchestrator node | `restricted_plane_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Uniform 1000; damping 0.7 (Standard); elbow 30 (Standard); park elbow negative. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Does not apply: the YAML and today's edits only. |
| Settings | 35 live, 73 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Pull threshold [m] | `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.12` | 0.005 – 0.5 | Live | pull from the baseline that counts as success (snap) [m]; the floor is 14 cm below the start |
| Time to respond [s] | `response_timeout_sec` | `30.0` | 2 – 600 | Live | no pull past the threshold within this long after armed -> the trial ends (event response_timeout), no reward, park [s] |
| Quiet window [s] | `quiet_window_sec` | `0.5` | 0 – 60 | Live | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| Fixture | `virtual_fixture_profile` | `"sine_wave"` | `bounding_box` · `cylinder_tube` · `flat_table` · `simple_plane` · `sine_wave` | Per-run | which block under virtual_fixtures is active |

<details>
<summary>All live settings (35)</summary>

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
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.12` | 0.005 – 0.5 | pull from the baseline that counts as success (snap) [m]; the floor is 14 cm below the start |
| `apple_pluck_impedance_control_displacement.force_release_shutdown_delay_sec` | `0.8` | 0 – 10 | after the snap, hold the arm frozen this long, then park [s] |
| `move_to_park.target_joint_position` | `[0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0]` |  | park pose A1..A7 [deg] (live: first used when the next trial ends) |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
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
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from where the SmartPad app left the arm (per-run); a first move across the straight elbow is refused, not slowed |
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

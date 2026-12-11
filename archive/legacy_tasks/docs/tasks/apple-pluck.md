# Apple Pluck

Pull the apple past the displacement threshold. The default threshold is 10 cm.

**Status:** To confirm. Run on the rig without a monkey since 2026-09 (recording verified on hardware 2026-09-23); the snatch on "Uniform 400" rig-checked without a monkey on 2026-12-04 (#25).

## At a glance

- **What it measures:** gripping the apple and pulling it against a spring until it is plucked. The pull itself (`disp_m`, recorded every sample) is the dependent variable; the perturbation tabs add the response to a displaced or bumped apple.
- **One trial:** the arm brings the apple from park to the start, he waits through the quiet window, then at the go cue he pulls the apple 10 cm from where it rests, in any direction. The arm holds 0.5 s, then snatches the apple back to park, whether or not he lets go.
- **Juice:** at the threshold (`snap`), with the reward cue: the reward tone (800 Hz) and the whole ring white for 1 s. Nothing else earns juice.
- **Variants:** **Pluck normal** (default), **Pluck perturb** (the apple is displaced after the go cue), **Pluck perturb bump** (displaced the moment he grasps it), **Pluck random start** (the start moves among nine positions). Chosen per run.
- **Where it sits:** a task of its own under Experiments, designed and built by Navin Modi. He should already grip and move the arm (Free Move).
- **Arm:** joint setpoints on `lbr_joint_position_command_controller`; the cabinet's Cartesian spring gives the feel. SmartPad "Uniform 400", damping 0.7, elbow 30, park elbow negative; the felt stiffness is softened to 100 N/m. The monkey's profile does not apply: the YAML and today's edits set everything.
- **Unusual:** the felt stiffness (**Felt stiffness [N/m]**) can only soften the SmartPad profile, never stiffen it. A pull toward him straightens the elbow: from about 25 cm the full profile resists (the elbow wall), and an elbow folded the wrong way spoils every later move until the SmartPad app is restarted.

## The trial

1. **Park, then the start.** The trial starts at park (`trial_start`, the NSP pulse). The arm waits `move_to_park.hold_sec` (2 s), then moves to the start pose and waits until the apple is within 3 cm of it (at most 1.5 s). Event `at_start`; the floor trip is armed from here. In **Pluck random start** the start is this trial's position (below).
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s, guarded; see the root README, [The quiet window](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`: the early-touch tone (220 Hz, 800 ms), yellow flashes, no juice, a quick park, and a penalty wait of `quiet_gate.penalty_sec` (5 s) at park. Event `quiet_end` when the window has run.
3. **The go cue.** The whole ring lights green for about 300 ms (`cue_preview`), then goes dark as the go tone plays (1500 Hz, 800 ms; `cue_go`). A touch during the green light still counts as early. The cues are the same in every task (root README, [The cues](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-cues-the-same-in-every-task)).
4. **Armed.** **Pluck normal** and **Pluck random start**: the pull baseline locks at once, at the settled pose (`armed`). The perturb tabs first move the apple (see Variants). From `armed` the response clock runs and the pull is softened to the felt stiffness.
5. **The pull.** When the apple is `cartesian_displacement_threshold_m` (0.1 m) from the baseline, measured as the 3-D distance (`cartesian_axis: norm`): `snap` (argument: the distance), `trial_end`, the reward pulse, and with it the reward cue (`cue_snap`): the reward tone (800 Hz, 800 ms) and the whole ring solid white for 1 s. There is no cue at `armed`.
6. **The snatch.** The resistance holds as it was during the pull for `force_release.snatch_after_sec` (0.5 s; `snatch_wait`, argument: the hold). Then the arm leaves for park at the quick-retreat speed (`move_to_park.early_touch_speed_scale`, 1.25; `snatch`, then `recover_start`), taking the apple from his hand whether or not he still holds it; the reward tone plays on as it goes. The park move starts from the spring's equilibrium, which stays at or behind his hand, so the arm heads straight back toward park. Only an elbow pulled toward straight (a threshold set far out) delays it: the arm then waits for a bent elbow, at most `resistance.park_wait_timeout_sec` (5 s), and parks anyway with a warning. At park it waits at most `move_to_park.physical_arrival_timeout_sec` (1.5 s) for the arm to arrive; the trial's file closes there. **Stop** or **Pause** during the hold parks the arm at once, at the normal speed.
7. **No pull** reaching the threshold within `response_timeout_sec` (30 s) of `armed` ends the trial as `response_timeout`, in silence with the ring dark, and the arm parks at once at the normal speed: no hold and no snatch (see the root README, [The response time-out](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-response-time-out--no-response-no-reward)).
8. **The floor.** If the apple goes `floor.trip_margin_m` (3 cm) below [the floor](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#the-floor--a-height-the-end-effector-never-goes-below), the trial ends as `safety_trip` and the arm parks.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `snap` | The pull reaches the threshold; then the 0.5 s hold and the snatch | Yes | Reward tone (800 Hz, 800 ms); whole ring solid white for 1 s | Success |
| `response_timeout` | No snap within `response_timeout_sec` of `armed`; **Pluck perturb bump**: also no grasp within it of the go cue | No | Silent; ring dark | Failure |
| `early_touch` | Apple moved 3 cm or pushed 5 N before the go | No | Early-touch tone (220 Hz, 800 ms); yellow flashes | Failure |
| `safety_trip` | The apple 3 cm below the floor | No | | Aborted |
| `go_cue_failed` | The ring or the tone did not confirm within 0.25 s | No | | Aborted; the arm stays at the start until **Pause** or **Stop** |
| `stop_requested`, `paused` | **Stop** or **Pause** | No | | Aborted |

The reward is `reward_pulse.*` from the YAML (500 ms, one pulse by default); the monkey's profile does not set it in this task. The reward cue comes only with a reward actually given: with `reward_pulse.enabled` off the snap plays no tone and the ring stays dark, and the snatch still follows. **Stop** also cancels any reward pulse still to come.

## Variants

| Tab | `paradigm` | What changes | Baseline for the 10 cm pull |
|---|---|---|---|
| **Pluck normal** (default) | `pluck` | Nothing | The settled start pose |
| **Pluck perturb** | `perturb` | After the go cue, a delay (`perturb_start.start_delay_*`: 1.5 s fixed, or random 0.2 to 0.6 s), then the apple's spring moves `polar_r_m` (0.10 m) in `polar_plane` at `polar_theta_deg` (frontal, 0 deg: to his right) and stays there | Where the arm has settled, `baseline_settle_sec` (1 s) after the move |
| **Pluck perturb bump** | `perturb_bump` | After the go cue, wait for the grasp (`grasp_wait`, `grasp`), then `grasp.delay_*` (0 s by default), then the same perturbation, fast (`grasp.bump_speed_scale` 3: 10 cm in about 0.31 s), so a held apple is bumped | The perturbed spring position, at once (`disp_m` may already be a few cm at `armed`) |
| **Pluck random start** | `random_start` | Each trial starts at one of `random_start.positions`, in shuffled blocks (each position once before any repeats). Default: C and 8 compass points 5 cm around it, in the plane facing him; the apple keeps its orientation | The settled start of that trial |

The tab is chosen before **Start** and holds for the run (`paradigm:=` on a terminal launch overrides the YAML). Every trial is recorded as experiment `apple_pluck`, with the paradigm in its sidecar. Every tab ends a snap with the same snatch.

- **Perturb tabs:** the perturbation settings are live, from the next trial. `polar_r_m` 0 gives unperturbed trials inside a perturb run. `polar_r_m` is capped per plane (frontal 0.125, horizontal 0.175, sagittal 0.10 m). On "Uniform 400" a 10 cm displacement pushes a held apple with about 40 N (about 10 N on "Uniform 100"): the perturbation comes before `armed`, so he feels the full profile, not the felt stiffness. The softening starts at `armed`.
- **The grasp** is force on the apple from the joint torques, not touch: the resting force over the last `grasp.tare_sec` (0.5 s) before the go is subtracted, and a grasp is at least `grasp.threshold_n` (2.5 N) for `grasp.hold_sec` (30 ms). A hand resting on the apple without pushing or pulling is not seen. If the resting force is above `grasp.tare_max_n` (10 N), the previous trial's tare is kept, with a warning.
- **Random start:** the run solves every position to joint angles at Start, and refuses to start if one is out of reach, within 10 deg of a joint limit, nearly singular, or bends the elbow the other way. The positions are per-run. Check a layout first with `solve_start_grid.py` ([Random start positions](#random-start-positions)).

Use **Pluck normal** until the pull is reliable. The other tabs each add one thing to it.

## Settings to know

**Before the first session**

- The SmartPad profile. The dashboard sends "Uniform 400" (400 N/m) and the park (elbow negative). **Felt stiffness** 100 N/m on that base feels like the old "Uniform 100", with walls four times firmer (the elbow wall and the floor hold 4 N per cm instead of 1); see [Resistance](#resistance). Don't go back to "Uniform 100": the cabinet spring there pulls only 1 N per cm, so the snatch is slow and a pull toward him holds the apple back.
- `floor.height_m` (0.88 m, per-run). The dashboard refuses a floor, start pose or threshold that would let a pull straight down to the threshold, from any start the run uses, come within 1 cm of it.
- `move_to_start.target_joint_position` (live): the start. Keep A4 negative, as at park. After a change, check it with `check_park.py` and, for random start, `solve_start_grid.py`.

**Between sessions, as he learns**

- **Pull threshold [m]** (`cartesian_displacement_threshold_m`): shorter is easier. Above about 25 cm toward him the pull reaches the elbow wall.
- **Felt stiffness [N/m]** (`resistance.stiffness_n_per_m`, 100 N/m): lower is easier, from 50 up to the base (400). Quick pulls feel stiffer than the setting, the more so the further below the base it is.
- **Quiet window [s]**, or the staircase `quiet_ramp.*`: lengthen as he learns to wait.
- **Time to respond [s]** (`response_timeout_sec`): how long he has to pull before the trial is lost.
- **Snatch after the outcome cue [s]** (`force_release.snatch_after_sec`, 0.5 s): how long the arm holds after the snap before it takes the apple. The 0.8 s reward tone plays on as the arm leaves.
- **Perturb bump:** **Grasp force [N]** (`grasp.threshold_n`). Too low triggers on noise; too high misses light grasps. Turn on `grasp.debug_log_enabled` (per-run) to see the resting force and a real grasp in the log.

**Live, during a run**

Every setting on the front page is live and applies from the next trial; the move speeds apply from the next move. The tab and the random-start positions are not live. The cue tones and colours are not settings: they are the same in every task, and the dashboard shows them read-only under Fixed.

### The start pose

The start, `[0, −17.1, 0, −65.5, 0, 28.5, 0]`, points the apple at him (+X) tilted 13 deg up: flange about (0.30, 0, 1.02) m, apple centre about (0.51, 0, 1.06) m, apple bottom 1.04 m; park is about 32 cm further back and 1.09 m up. Every joint is at least 53 deg from its limit (smallest Jacobian singular value 0.137, about 0.064 at a perturbation's cap: less crisp, not singular). The tilt, roll and height knobs are described beside the pose in `apple_pluck_impedance.yaml`.

It sits back from the other tasks' start (apple centre 0.59 m out) to leave room for the pull. A pull toward him straightens the elbow (A4 toward 0), and a straight elbow can fold back the wrong way (A4 > 0) and stay there: the cabinet's spring holds only the apple's pose, and the elbow only through the weak null-space stiffness. Every later move then swings, and park ends about 5 cm off. From this start a pull gets about 31 cm before the elbow is within 15 deg of straight, and the elbow wall engages at about 25 cm; hard pulls have been measured running on to 25 to 27 cm past the start. Every paradigm uses this pose (random start lays its positions out around it).

### Resistance

**Felt stiffness [N/m]** (`resistance.stiffness_n_per_m`, a slider in steps of 10 plus a text box) can only soften the SmartPad profile, the base. ROS cannot change the cabinet's stiffness: the SmartPad fixes it when the app starts, and FRI streams only the spring's equilibrium. So from `armed` the equilibrium follows a fraction f of the pull, in joint space from the settled pose (the resting sag is unchanged), and the spring is stretched by only (1 − f) of it: felt stiffness = base × (1 − f). On the default 400 base, the default 100 N/m is f = 0.75; 50 N/m is f = 0.875.

- **The range** is 50 N/m up to the base the SmartPad app reports (root README, [settings report](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#smartpad-app-close-and-settings-report)), re-read every trial; `resistance.base_stiffness_n_per_m` (400 N/m, per-run) stands in until a report arrives. A value above the base is refused; at the base, softening is off. At least 50 N/m always remains.
- **At the snap nothing changes:** the resistance holds as during the pull through the snatch's hold, until the park move takes the arm. The snatch's park move starts from this equilibrium, which is at or behind his hand, so the arm heads straight back.
- **The walls.** The equilibrium never follows the arm closer to straight than `resistance.elbow_min_deg` (35 deg), nor closer than 14 deg to a joint's limit (A2, A4 and A6 stop at ±105 deg, inside the cabinet's axis-range monitors), nor below the floor. From there the full base resists: 4 N per cm on "Uniform 400", only 1 N per cm on "Uniform 100", which a determined pull goes through. An elbow that does fold the wrong way is logged as `elbow_flipped`; the run carries on, and restarting the SmartPad app re-homes the arm.
- **Quick pulls feel stiffer** than the setting: ROS follows at 100 Hz, slightly behind the arm, and the more so the further below the base (at 50 on a 1000 base, ROS follows 95 % of the pull). Choose a base near the stiffest resistance you will actually use.
- **Rotation and the elbow soften by the same fraction,** so the tool twists a little more at low resistance.
- **A stiffer base is more damped** at the same damping ratio (damping scales with √K): if pulls feel viscous, choose a lower damping ratio on the SmartPad.

### Tuning the perturbation

The `perturb_start` block, live from the next trial, shown only in the perturb tabs:

- `polar_r_m` (0.10 m): how far. The per-plane caps (frontal 0.125, horizontal 0.175, sagittal 0.10 m) keep every direction at least 36 deg from every joint limit, with room for a further 15 cm pull toward him. A smaller r is crisper (smallest singular value about 0.08 at 0.10 m, 0.064 at the frontal cap) and tilts the flange less. On "Uniform 400" every 1 cm of r is about 4 N on a held apple.
- `polar_plane`: `frontal` (default), the plane facing him, so the apple never moves toward or away from him; in `horizontal` and `sagittal`, θ = 0 points at him.
- `polar_theta_deg`: the direction in that plane. Frontal: 0 = +Y (his right), 90 = up, 180 = −Y, 270 = down.
- `speed_scale` (live slider, applies at once; root README, [Move speed](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#move-speed)): at r = 0.05 m, 0.5 takes 1.46 s (peak 0.07 m/s), 1 takes 0.73 s (0.13 m/s), 2 takes 0.37 s (0.26 m/s). The apple follows the moving spring, so it lags a very fast perturbation.
- `start_delay_mode` (**Pluck perturb** only): `fixed`, `start_delay_sec` after the go cue, or `random`, drawn per trial so he cannot predict it. The delay used is the argument of `perturb_delay_start`.

**Pluck perturb bump** uses its own speed, `grasp.bump_speed_scale` (0.25 to 3, default 3), since a held apple feels only the spring's stretch and a gentle move reads as a slow lean. At r = 0.10 m the spring position has moved 5 mm after 65 ms, 2 cm after 105 ms, and is done at 310 ms (at 1: 185, 305 and 920 ms). 3 is the cap, within the fastest perturbation validated. Detection adds `grasp.hold_sec` (30 ms) and the time the force takes to reach `grasp.threshold_n`. Its own delay after the grasp, `grasp.delay_mode` (`fixed` or `random`, `grasp.delay_*`, 0 s by default), is separate from the perturb tab's delay after the go. The grasp estimate uses `grasp.jacobian_damping` 0.02, which reads 99 % of the true force at every apple start; Free Move's 0.1 would read about 20 % low (it needs that damping for stability while moving).

The bump's pull is measured from the perturbed spring position, locked as the move ends: a held apple never settles where the spring now wants it, only where spring and hand balance. So `disp_m` is how far he holds the apple from where the spring wants it, the 10 cm threshold means the same as in **Pluck normal**, and a few cm at `armed` is his hand resisting the bump: signal, not error. `perturb_start.baseline_settle_sec` does not apply.

### Random start positions

The default layout, as he sees it facing the apple: C (the start) and eight compass points, N up, S down, E his right (+Y), W his left, each 5 cm from C (the diagonals too, so they lie on a circle), in the plane facing him. The apple only translates, keeping the start's orientation. All nine are safe to pull from: every joint at least 40 deg from its limit (S is the tightest), at least 46 deg after a further 10 cm pull toward him, and the smallest singular value at least 0.140. Every trial ends at park, and the next trial's move goes from there to its position.

To change the layout (per run, in `apple_pluck_impedance.yaml`, shown only under **Pluck random start**): `random_start.plane` is `frontal` (a = +Y, b = up), `horizontal` (a = toward him, b = +Y) or `sagittal` (a = toward him, b = up), the same planes as the perturbation; `random_start.positions` holds each `NAME: [a, b]` in metres from the start. Names are free; add or remove positions in the YAML (the dashboard edits existing ones). Nearly singular, for the check at Start, means a smallest singular value under 0.10. If the start pose is changed live, the positions are re-solved around it; if one becomes unusable the old ones are kept, with an error in the log. To check a layout before a session, margins after a further 10 cm pull included:

```bash
xacro $(ros2 pkg prefix lbr_description)/share/lbr_description/urdf/iiwa7/iiwa7.xacro > /tmp/iiwa7.urdf
IIWA7_URDF=/tmp/iiwa7.urdf ros2 run sinthlab_bringup solve_start_grid.py --params <the YAML>
```

## Training

Suggested; not yet tried with a monkey.

1. **Before this task:** Free Move, so he grips and moves the arm comfortably. He will already know the snatch and the cues: every task uses the same.
2. **Pluck normal,** with a short threshold and a low felt stiffness, then lengthen the threshold toward 10 cm and raise the stiffness over sessions. Lengthen the quiet window as early touches stop.
3. **Then one tab at a time:** **Pluck random start** to vary where the pull begins; **Pluck perturb** with unperturbed trials mixed in (`polar_r_m` 0) and a small `polar_r_m` at first; **Pluck perturb bump** once he grips before he pulls.

No criterion for moving on is set yet. Follow `success` and `outcome_latency_s` in `trials.csv` and `success_pct` in `sessions.csv`. If he waits out the time-out, shorten the threshold or soften the pull; if he grabs early, shorten the quiet window and lengthen it again with the staircase.

## Before the first session

Do these without a monkey, from `kuka test`:

- [x] Every event recorded in order, every trial passing `validate_recording.py`. Done 2026-09-23 (root README, [Data Collected](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#7-data-collected)).
- [ ] The SmartPad app, started with Apple Pluck selected on the dashboard, shows the dashboard's six settings in one dialog, **Park pose** elbow negative among them; after **Use**, the run's `smartpad_params.json` reports the profile ("Uniform 400") and the park, and the felt-stiffness slider ends at 400.
- [ ] At **Start**, the log says "First move: the arm is on this task's side of the elbow", and the first move to park is short.
- [ ] With the SmartPad app holding the elbow-positive park (after a Maze run, say), **Start** on Apple Pluck waits for **Use** on the SmartPad; the arm then crosses to the elbow-negative park high over the base, and the run starts by itself. **Keep current** instead: nothing moves or launches.
- [x] Pull 10 cm toward you, sideways, up and down: after the 0.5 s hold the arm heads straight back to park; holding on through the snatch, toward the body too, takes the apple and is not violent; no long wait at park; **Stop** and **Pause** during the hold park cleanly. Done 2026-12-04 (#25).
- [x] **Felt stiffness** 100 on "Uniform 400" feels like the old "Uniform 100". Done 2026-12-04 (#25).
- [ ] The snap gives the reward pulse, the 800 Hz reward tone (800 ms) and the whole ring solid white for 1 s, with no spinning; the go tone lasts 800 ms.
- [ ] The felt stiffness at 50 and at the base feel clearly different.
- [ ] A pull far toward you meets the elbow wall without the elbow folding the other way (no `elbow_flipped` in the log).
- [ ] **Pluck perturb:** the displacement goes the way `polar_theta_deg` says, as seen from the chair, and the push of a held apple (about 40 N at `polar_r_m` 0.10) is acceptable.
- [ ] **Pluck perturb bump:** a firm grasp triggers the bump; a hand resting lightly on the apple does not. Read the tare and threshold in the log.
- [ ] **Pluck random start:** all nine positions are reachable from the chair and visited once per block.
- [ ] Touching the apple in the quiet window gives the 220 Hz tone (800 ms), the yellow flashes, a quick park and the 5 s penalty.
- [ ] No pull for 30 s: the trial ends in silence, ring dark, and the arm parks at the normal speed.

## Running a session

- **Start the SmartPad app with Apple Pluck selected** on the dashboard, once per session, so it hands over at this task's park (elbow negative). It stays alive across runs; if it holds the other park, **Start** waits for **Use** on the SmartPad, which moves the arm here first (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)). At **Start**, ROS checks the measured elbow against that park, then the arm makes one short, slow move to park (`move_to_park.first_move_speed_scale` 0.5), and trial 1 follows without waiting for **Resume**. Have him ready, or press **Pause** and then **Resume** when he is.
- **First move refused** (dashboard): the arm's elbow bends the other way from this task's park, or is within 10 deg of straight, usually an older app, or one the dashboard cannot hear, started for a task of the other park family. Nothing moves. Press **Stop**, restart the SmartPad app with Apple Pluck selected, then **Start** again.
- **The status card** follows the trial: start, at start, quiet, go cue, (grasp, perturbation), armed, threshold, park. During the snatch's hold it says "Outcome cue. The arm leaves in a moment", then "Moving to park (snatch)".
- **"No valid robot state"** during the quiet window: the window needs fresh, valid joint readings and waits until they return (`quiet_state_wait`, then `quiet_state_ok`). Check FRI; **Stop** or **Pause** ends the trial.
- **The elbow.** If the log reports the elbow folded the wrong way (`elbow_flipped`), moves will swing and park will end a few cm off. The run carries on; restart the SmartPad app to re-home the arm.
- **Pause**, not **Stop**, for a break: the arm holds at park and nothing restarts.

Problems seen so far:

- 2026-10-26: a hard pull after the snap drove the elbow into the cabinet's axis-range monitor, which stopped the arm. Since then the arm never follows a joint closer than 14 deg to its limit, nor the elbow closer to straight than `resistance.elbow_min_deg` (35 deg).
- 2026-12-02: after the snap, the released arm coasted on in the direction of the pull (one trial ran the apple into the wall) or floated for seconds before parking. The snatch replaced the release (#25). On "Uniform 100" the first snatch was slow and a pull toward him held the apple back, so the task moved to "Uniform 400". Rig-checked 2026-12-04.

## Data

**Events:** `trial_start`, `at_start`, `quiet_end`, the go cue's (`cue_preview`, `cue_go`), `armed`, `snap` (argument: the distance, m), `trial_end`, `cue_snap`, `snatch_wait` (argument: the hold, s), `snatch`, `recover_start`. Perturb adds `perturb_delay_start` (argument: the delay, s) and `perturb_applied` (argument: `polar_r_m`) before `armed`; perturb bump adds `grasp_wait` and `grasp` (argument: the force, N) before them. `elbow_flipped` (argument: A4, deg) can appear at `at_start` or before the park; `quiet_state_wait` and `quiet_state_ok` when the quiet window waited for robot state. A trial ended during the snatch's hold (**Stop**, **Pause**, the floor) has no `snatch`. Recordings from before 2026-12-04 have `freeze` and `release_wait` in place of `snatch_wait` and `snatch`; `validate_recording.py` accepts both. The full tables are in the root README, [Apple pluck](https://github.com/sinthlab/sinthlab-kuka-stack/blob/79ed71ba5d9abd441d6d434bf6980a00875cfdc4/README.md#apple-pluck) and the two sections after it.

**Column:** `disp_m`, the distance from the baseline every sample, `nan` before `armed`; it keeps the snap-time value through the snatch's hold and is `nan` from the snatch on. With `end_effector.fsr_rate_hz` above 0 (100 by default), the apple's force sensor adds `fsr_raw`, `fsr_t_ms`, `fsr_age_ms` and `haptic_pct`.

**Sidecar:** `paradigm`, `threshold_m`, `resistance` (base, felt stiffness, fraction followed, elbow limit) and `baseline` (where the pull is measured from). Perturb tabs add `perturbation` (`r_m`, `theta_deg`, `plane`, `trigger`, `delay_mode`); random start adds `start_position`, `plane`, `offset_m` and `start_joint_deg`. Each entry of `rewards` has a `burst` id; when **Stop** cuts a burst short, the trial that earned it gains `issued` and `cancelled`.

**Learning measures:** `trials.csv` has only the common columns (no task class in `outcome_tables.py`). Reaction time is `snap` minus `armed`, from the sidecar's events. `outcome_latency_s` counts from the go cue, so in the perturb tabs it includes the delay, the perturbation and the settle.

## Code

- [`orchestrators/apple_pluck_orchestrator.py`](../../sinthlab_bringup/orchestrators/apple_pluck_orchestrator.py): the trial, the snatch and the four paradigms.
- [`actions/cartesian_impedance_displacement_monitor.py`](../../sinthlab_bringup/sinthlab_bringup/actions/cartesian_impedance_displacement_monitor.py): the baseline, `disp_m` and the threshold (no dwell here: `dwell=False`).
- [`actions/resistance_softener.py`](../../sinthlab_bringup/sinthlab_bringup/actions/resistance_softener.py): the felt stiffness, and the elbow, joint-limit and floor walls.
- [`actions/park_move.py`](../../../../sinthlab_bringup/sinthlab_bringup/actions/park_move.py): the park move, the quick retreat of the snatch, and the first move's elbow check ([`helpers/smartpad_link.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/smartpad_link.py) `first_move_check`).
- [`actions/perturb_initial_position.py`](../../sinthlab_bringup/sinthlab_bringup/actions/perturb_initial_position.py) and [`actions/grasp_detector.py`](../../sinthlab_bringup/sinthlab_bringup/actions/grasp_detector.py): the perturbation and the grasp.
- [`helpers/start_grid.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/start_grid.py): the random-start positions solved to joints; [`helpers/floor.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/floor.py): the floor checks; `PERTURB_R_MAX` in [`helpers/live_params.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/live_params.py): the perturbation caps; [`helpers/standard_cues.py`](../../../../sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py): the cues every task shares.
- [`diagnostics/solve_start_grid.py`](../../sinthlab_bringup/diagnostics/solve_start_grid.py) and [`diagnostics/check_park.py`](../../../../sinthlab_bringup/diagnostics/check_park.py): layout checks; [`analysis/validate_recording.py`](../../../../analysis/validate_recording.py): the event order per paradigm.
- Tests: [`test_apple_pluck_snatch.py`](../../sinthlab_bringup/test/test_apple_pluck_snatch.py) checks the snatch with the hardware actions mocked (the rest of the trial needs ROS); [`test_standard_cues.py`](../../../../sinthlab_bringup/test/test_standard_cues.py) and [`test_reward_cue.py`](../../../../sinthlab_bringup/test/test_reward_cue.py) check the cues and the white reward ring; [`test_smartpad_settings.py`](../../../../sinthlab_bringup/test/test_smartpad_settings.py) checks the SmartPad settings, the park and the first-move check.

## Open questions and history

- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#25): the snatch replaces the release at the snap, in every paradigm: the arm holds `force_release.snatch_after_sec` (0.5 s), then parks at the quick-retreat speed. The release, its 0.3 s ramp, `force_release_shutdown_delay_sec` and the `release_wait` park wait are gone, as is the switch `force_release.snatch` (Zach). The task runs on "Uniform 400" with the felt stiffness at 100 N/m. Rig-checked without a monkey on 2026-12-04.
- 2026-12-04 (#37): the same cues in every task (Zach, 2026-12-03; every tone 800 ms after the rig test on 2026-12-04). The snap plays the 800 Hz reward tone (it was 2000 Hz, 0.5 s) and the whole ring solid white for 1 s, sent whole instead of the board's saved pattern, which spun and ran long; only when the reward is given. The go tone is 800 ms (it was 1.5 s).
- 2026-12-04 (#39): the SmartPad app hands over at the selected task's own park (elbow negative here) and asks a sixth question, **Park pose**; the dashboard's settings line carries `park=`. Before the first move, ROS refuses to move if the measured elbow is on the other side or within 10 deg of straight (Zach approved the design on 2026-12-04).
- 2026-12-04 (#30): the quiet window needs fresh, valid robot state, and waits (`quiet_state_wait`) when it has none. (#34): **Stop** cancels every reward pulse still to come.
- 2026-12-03: page written from the root README and the code.
- 2026-12-01 and 2026-12-02: the SmartPad app's start-up ends at this task's park pose, for every task; the first move to park slowed to 0.5 (Zach).
- 2026-11-25: quiet window 0.5 s to begin training, with an optional staircase; an early touch gets a quick retreat and yellow flashes (Zach). The apple's force sensor recorded in the trial file (Navin).
- 2026-11-24: one reward cue in every task, the whole ring white; go cues standardized; **Pause** and **Resume** (Zach).
- 2026-11-20: the reward pulse at the snap, through the TTL outputs (Navin).
- 2026-11-09: the response time-out (Navin). 2026-11-02: the guarded quiet window (Navin).
- 2026-10-26: the release at the snap, the elbow wall and the joint-limit wall (Navin).
- 2026-10-16: start pose with the apple pointing at the monkey, tilted 13 deg up (Navin).
- 2026-10-13 to 2026-10-15: the felt-stiffness slider; perturb merged into Apple Pluck as a paradigm; random start and perturb bump added; park between trials (Navin).
- 2026-09-13: the pull measured as a 3-D distance, any direction (Navin).
- 2026-04-28: moved from software admittance to the cabinet's own Cartesian impedance (Navin).
- 2025-10-29: the displacement threshold as the end of the pull (Navin).
- Open: has the task been run with a monkey, and with which settings? (Zach, Navin)
- Open: on "Uniform 400" a 10 cm perturbation pushes a held apple with about 40 N instead of 10 N. Lower `polar_r_m` (2.5 cm gives the old 10 N)?
- Open: no criterion for moving from **Pluck normal** to the other tabs, and no task columns in `trials.csv` (reaction time `snap` minus `armed`, the perturbation per trial).
- Open: the `random_start` comment in the YAML says each trial recovers to its own position; the code parks.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, `live_params.py`, `experiments.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML, then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### `apple_pluck`

| | |
|---|---|
| Dashboard | Experiments › Apple Pluck |
| Tabs | **Pluck normal** · Pluck perturb · Pluck perturb bump · Pluck random start (default in bold). They set `paradigm`, per-run: chosen before Start. |
| Parameter file | [`apple_pluck_impedance.yaml`](../../sinthlab_bringup/config/apple_pluck_impedance.yaml) |
| Launch file | [`iiwa7_apple_pluck_impedance_control.launch.py`](../../sinthlab_bringup/launch/iiwa7_apple_pluck_impedance_control.launch.py) |
| Orchestrator node | `apple_pluck_orchestrator` |
| ROS controller | `lbr_joint_position_command_controller` |
| SmartPad | Uniform 400; damping 0.7 (Standard); elbow 30 (Standard); park elbow negative. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Does not apply: the YAML and today's edits only. |
| Settings | 53 live, 77 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Pull threshold [m] | `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.1` | 0.005 – 0.5 | Live | pull from the baseline that counts as success (snap) [m] |
| Felt stiffness [N/m] | `resistance.stiffness_n_per_m` | `100.0` | 50 – 400 | Live | felt stiffness of the pull [N/m] (live, from the next trial): 50 up to the base; 100 on the 400 base feels like the old Uniform 100 |
| Time to respond [s] | `response_timeout_sec` | `30.0` | 2 – 600 | Live | no pluck within this long after armed (perturb bump: no grasp within this long after the go cue; after the grasp the clock runs again from armed) -> the trial ends (event response_timeout), no reward, park [s] |
| Quiet window [s] | `quiet_window_sec` | `0.5` | 0 – 60 | Live | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | how long the arm holds after the snap cue before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| Perturbation distance [m] | `perturb_start.polar_r_m` | `0.1` | 0 – 0.175 | Live | perturbation distance from the start [m] (~40 N on a held apple at Uniform 400, ~10 N at Uniform 100) *Only in: Pluck perturb, Pluck perturb bump.* |
| Perturbation direction [deg] | `perturb_start.polar_theta_deg` | `0.0` | -360 – 360 | Live | perturbation direction within polar_plane [deg] (frontal: 0 = +Y, 90 = up) *Only in: Pluck perturb, Pluck perturb bump.* |
| Perturbation plane | `perturb_start.polar_plane` | `"frontal"` | `frontal` · `horizontal` · `sagittal` | Live | plane theta turns in: frontal (Y-Z) \| horizontal (X-Y) \| sagittal (X-Z) *Only in: Pluck perturb, Pluck perturb bump.* |
| Delay before the perturbation [s] | `perturb_start.start_delay_sec` | `1.5` | 0 – 10 | Live | the delay in fixed mode [s] *Only in: Pluck perturb.* |
| Grasp force [N] | `grasp.threshold_n` | `2.5` | 0.5 – 30 | Live | force on the apple that counts as a grasp, after the resting force is subtracted [N] *Only in: Pluck perturb bump.* |
| Delay after the grasp [s] | `grasp.delay_sec` | `0.0` | 0 – 10 | Live | the delay after the grasp in fixed mode [s]; 0 = at once *Only in: Pluck perturb bump.* |

<details>
<summary>All live settings (53)</summary>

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
| `resistance.stiffness_n_per_m` | `100.0` | 50 – 400 | felt stiffness of the pull [N/m] (live, from the next trial): 50 up to the base; 100 on the 400 base feels like the old Uniform 100 |
| `force_release.snatch_after_sec` | `0.5` | 0 – 5 | how long the arm holds after the snap cue before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| `apple_pluck_impedance_control_displacement.cartesian_displacement_threshold_m` | `0.1` | 0.005 – 0.5 | pull from the baseline that counts as success (snap) [m] |
| `move_to_start.target_joint_position` | `[0.0, -17.1, 0.0, -65.5, 0.0, 28.5, 0.0]` |  | start pose, joint angles A1..A7 [deg] |
| `move_to_start.speed_scale` | `0.7` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.target_joint_position` | `[0.0, -55.0, 0.0, -95.0, 0.0, 10.0, 0.0]` |  | park pose A1..A7 [deg] (live: first used when the next trial ends) |
| `move_to_park.speed_scale` | `1.0` | 0.25 – 2 | Speed multiplier for the next move (0.25–2). At 0.5 the move takes twice as long. *Applies from the next move.* |
| `move_to_park.early_touch_speed_scale` | `1.25` | 0.25 – 2 | Speed multiplier for the park move after an early touch or a snatch only (0.25-2), so the arm leaves the hand at once; the next park move is back at speed_scale |
| `move_to_park.hold_sec` | `2.0` | 0 – 600 | Time at park before moving to the next trial’s start [s] |
| `perturb_start.polar_r_m` | `0.1` | 0 – 0.175 | perturbation distance from the start [m] (~40 N on a held apple at Uniform 400, ~10 N at Uniform 100) *Only in: Pluck perturb, Pluck perturb bump.* |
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
| `quiet_window_sec` | `0.5` | 0 – 60 | the guarded wait at the start pose before the go cue [s]: short to begin training, then lengthen it by hand or with quiet_ramp; early touches are caught after its first 0.2 s, so 0.3 s is the useful minimum |
| `response_timeout_sec` | `30.0` | 2 – 600 | no pluck within this long after armed (perturb bump: no grasp within this long after the go cue; after the grasp the clock runs again from armed) -> the trial ends (event response_timeout), no reward, park [s] |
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
<summary>All per-run settings (77)</summary>

| Name | Default | Range | Description |
|---|---|---|---|
| `smartpad.send_period_ms` | `10` | `1` · `2` · `5` · `10` | FRI send period [ms]: 1, 2, 5 or 10 |
| `smartpad.remote_ip` | `"172.31.1.148"` | `172.31.1.148` · `192.170.10.100` | where the cabinet sends FRI, this ROS computer: 172.31.1.148 or 192.170.10.100 |
| `smartpad.stiffness_profile` | `"Uniform 400"` | `Uniform 100` · `Uniform 400` · `Uniform 1000` · `Z lock 2500, X/Y 1000, rot 120` | Cartesian stiffness profile {X, Y, Z, A, B, C}, one of the app's (helpers/stiffness_profiles.py) |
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
| `resistance.base_stiffness_n_per_m` | `400.0` | 50 – 5000 | fallback base until the SmartPad app reports its profile [N/m] (per-run): Uniform 400, as smartpad.stiffness_profile |
| `resistance.elbow_min_deg` | `35.0` | 10 – 60 | the equilibrium never follows the elbow (A4) closer to straight than this [deg] |
| `resistance.park_wait_timeout_sec` | `5.0` | 0.5 – 30 | longest wait for a bent elbow before the snatch parks [s] |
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
| `move_to_park.first_move_speed_scale` | `0.5` |  | Speed multiplier for the run's first move, to park from where the SmartPad app left the arm (per-run); a first move across the straight elbow is refused, not slowed |
| `move_to_park.wait_for_physical_arrival` | `true` |  | Wait for the measured arm position to reach the target |
| `move_to_park.cartesian_move_tolerance` | `0.03` |  | Maximum distance from the park target at arrival [m] |
| `move_to_park.physical_arrival_timeout_sec` | `1.5` |  | stop waiting for the measured arm to reach park after this long, with a warning [s]; the hold at park (hold_sec) follows either way |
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

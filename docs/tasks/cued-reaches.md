# Cued Reaches

One reach per trial: along a rail, or free in 3-D with jumps and bumps.

**Status:** To confirm. First run with a monkey by 2026-11-25 (the horizontal rail); most rig checks below are still open, among them those for the changes merged on 2026-12-04, after which Rails (switchable) starts (2026-12-04).

## At a glance

- **What it trains:** reaching from the centre to a goal the ring shows, then choosing between goals. In the Free (3-D) variant, correcting a reach after the apple is moved by a jump or a bump.
- **One trial:** the ring lights the goal (its arc of the ring) or the whole ring, the go tone plays, and he pushes the apple from the start to an end of the rail (or 5 cm in the plane facing him, in Free). One reach ends the trial.
- **Juice:** for a reach to a goal: either end in **Either end**, the lit end in the cued tabs, any direction in **Any direction**, the lit direction (within 15°) in **Cued**. The reward cue is the 800 Hz tone and the whole ring white; a wrong reach that ends the trial gets the 400 Hz wrong-choice tone and a dark ring. These are the [standard cues](../../README.md#the-cues-the-same-in-every-task), the same in every task.
- **Variants:** **Horizontal** (left / right rail), **Vertical** (down / up rail), **Rails (switchable)** (either rail, switched live between trials) and **Free (3-D)** (no rail, jumps and bumps). Each rail variant has four tabs: **Either end**, **Restricted cued**, **Cued, can correct**, **Cued, one choice**; Free has **Any direction** and **Cued**. The tabs are live.
- **Where it sits:** under Cued reaching in the task menu, after Free Move, and before the Color Rule (which assumes reliable cued left / right reaches) and the Maze.
- **Arm:** the free-move node on the CLIK, SmartPad "Z lock 2500, X/Y 1000, rot 120" (the only profile these tasks accept), damping 0.7, elbow 30, for all four variants; the elbow-positive park. The feel is Free Move's (see [free-move.md](free-move.md)), from the monkey's profile.
- **Unusual:** the green cue stays lit after the go tone until the arm has moved 1 cm (`ring_cue.off_at: move`). As in every free-move task, the arm takes the apple back 0.5 s after the outcome (the snatch), so he never has to let go.

## The trial

1. **Park, then the start.** The trial starts at park (`trial_start`). The arm waits `move_to_park.hold_sec` (2 s), moves to the start pose (`at_start`) and hands over to the admittance (`fixture_active`).
2. **The quiet window.** He must keep his hand off the apple for `quiet_window_sec` (0.5 s), guarded (see the root README, [The quiet window](../../README.md#the-quiet-window--hands-off-until-the-go-cue)). A touch ends the trial as `early_touch`. The guard stays on through the cue in step 3, so moving during the cue is an early touch too. The window counts only fresh, valid force readings: if the robot state stalls, it waits (`quiet_state_wait`, "No valid robot state" on the dashboard) until readings return.
3. **The cue.** The goal is drawn now (`target`), and the ring shows it in green (`cue_preview`):
   - **Either end:** both ends' arcs (left and right on Horizontal, down and up on Vertical), showing that either way pays; `target` is `either`.
   - **Restricted cued**, **Cued, can correct**, **Cued, one choice:** one end at random (never more than `centre_out.max_repeats` of the same end in a row); only that end's arc lights ([The rails and the ring](#the-rails-and-the-ring)). **Restricted cued** also closes the other half of the rail (`closed_end`, marked first), so the arm can only move toward the cue.
   - **Free, Any direction:** the whole ring; `target` is `any`. **Free, Cued:** one direction (right, left, down, up) from shuffled blocks; its arc lights.

   On the rails the cue shows for 0.3 s before the go. In Free it shows for a time drawn per trial between `free_reach.cue_delay_min_sec` and `cue_delay_max_sec` (0.3 s each by default; longer gives an instructed delay).
4. **The go.** The go tone (`cue_go`; 1500 Hz, 800 ms), then `armed`: the arm now follows his hand and the response clock starts. With `ring_cue.off_at: move` (the standard in every task but Foraging) the cue stays lit until the arm has moved 1 cm (`cue_off`); `go` puts it out with the tone, `end` keeps it lit until the outcome. On Horizontal and Vertical the apple buzzes harder as it nears the goal end (`haptic.*`; the nearer end with **Either end**), silent around the centre.
5. **The reach.**
   - **Rails:** the arm within `centre_out.end_tol_m` (2 cm) of an end. It is the arm's own position along the rail, not the equilibrium, so a reach counts only when the arm is really there. An end never counts within 5 mm of the centre, so a hand that has not moved cannot score. In **Cued, can correct**, reaching the wrong end marks `wrong_end` and nothing else happens, with no tone: he can go on to the cued end. He must back off that end by twice the tolerance (on a short rail, back past the centre) before another arrival there counts.
   - **Free:** the part of the movement in the plane facing him (sideways and up / down) has gone `free_reach.distance_m` (5 cm) from where it started. Depth (toward or away from him) is free and not scored. In **Cued**, the reach is correct if it ends within `free_reach.cone_deg` (15°) of the cued direction, judged where it ends, so a curved path that corrects after a bump counts. With a perturbation planned, the apple jumps before he grips it (`jump`) or is bumped once he is on his way (`bump`); see [Variants](#free-3-d).
6. **The outcome.** A goal reach is `reach`: the reward pulse, the reward tone (800 Hz, 800 ms), which starts with the pulse, and the whole ring white. A wrong one is `reach_wrong`: no juice, the wrong-choice tone (400 Hz, 800 ms), the ring dark.
7. **Back to park.** The arm holds where it is for `force_release.snatch_after_sec` (0.5 s), then parks at the quick retreat's speed whether or not he still holds the apple (`snatch_wait`, `snatch`); the ring goes dark as it leaves, and the reward tone plays on as it goes. No trial waits for his hand to let go. One exception: a wrong end in **Cued, one choice** parks at once, with no hold, then waits `centre_out.wrong_timeout_sec` (0 s) at park on top of `move_to_park.hold_sec`.
8. **No reach** within `response_timeout_sec` (30 s) of `armed` ends the trial as `response_timeout`: no tone, the ring dark. The arm then holds 0.5 s and snatches, as after a reach.

## Outcomes and reward

| Outcome (event) | When | Juice | Ring and tone | Counts as |
|---|---|---|---|---|
| `reach` | A goal end (rails) or a reach to the target (Free) | Yes | Reward tone (800 Hz, 800 ms); whole ring white until the arm leaves 0.5 s later | Success |
| `reach_wrong` | **Cued, one choice:** the other end. **Free, Cued:** a reach outside the cone | No | Wrong-choice tone (400 Hz, 800 ms); ring dark; holds 0.5 s, then snatches, then `wrong_timeout_sec` at park | Failure |
| `response_timeout` | No reach within `response_timeout_sec` of `armed` | No | No tone; ring dark; holds 0.5 s, then snatches | Failure |
| `early_touch` | Hand on the apple in the quiet window or during the cue | No | Early-touch tone (220 Hz, 800 ms); two yellow flashes; quick park, then `quiet_gate.penalty_sec` (5 s) | Failure |
| `smartpad_mismatch` | The cabinet reports another stiffness profile (checked before the go) | No | No go cue; the arm parks and the run holds at park until **Stop** | Aborted |
| `go_cue_failed` | The ring or the tone was not confirmed in time (the log says which, at which stage) | No | The arm stays at the start; press **Stop** | Aborted |
| `safety_trip`, `stop_requested`, `paused`, `arm_lost` | A safety limit, **Stop**, **Pause** or [the arm lost](../../README.md#arm-lost) | No | Ring dark; the arm parks | Aborted |

`wrong_end` (**Cued, can correct**) is not an outcome: the trial goes on, with no tone and no change to the ring. In **Restricted cued** the wrong end is closed, so the trial ends in `reach` or `response_timeout`. In **Either end** and **Any direction** every reach pays. With a burst reward (`reward_pulse.count` above 1), **Stop** cancels the pulses not yet sent; **Pause** lets an earned burst finish while the arm parks. The trial's `success` in `trials.csv` follows the last column; Pause, Stop and the time-out are described in the root README ([Running an experiment](../../README.md#running-an-experiment), [The response time-out](../../README.md#the-response-time-out--no-response-no-reward)).

## Variants

The variant (the card's row above the tabs) is fixed from **Start** to **Stop**; the card reopens on the one last used. The tabs are live: a click switches from the next trial (the tab shows *next trial* until then), and changing tab restarts the `max_repeats` count.

| Variant (key) | Start pose | The arm | A reach | Haptics; apple force sensor |
|---|---|---|---|---|
| **Horizontal** (`move_horizontal`) | The maze start, EE about (0.38, 0.01, 1.03) m | One rail along base Y (`free_move.rail_axis: y`), ±0.15 m | An end, left or right | Yes (from 10 cm); recorded |
| **Vertical** (`move_vertical`) | 5 cm lower, the middle of the vertical span | One rail along base Z (`z`), ±0.07 m | An end, down or up | Yes (from 5 cm); recorded |
| **Rails (switchable)** (`move_rails`) | Vertical's | Either rail (`switch`), set by `rails.axis`, live | An end of the rail in force | Yes (from 5 cm, on either rail); recorded |
| **Free (3-D)** (`move_free`) | Vertical's | Free in a box (`none`), or the plane facing him (`frontal`), per-run | 5 cm in the plane facing him | No; recorded |

The rail ends come from the monkey's profile (**Left**, **Right**, **Down**, **Up**) and are per-run; every rail and box is checked against the arm's posture limits on the dashboard and again at start-up (root README, [Guards](../../README.md#guards)). From the maze start, up is the arm's limit (it nears a singular pose above +2 cm), which is why the vertical rail starts 5 cm lower ([The rails and the ring](#the-rails-and-the-ring)).

### The rail tabs

| Tab (`centre_out.target`) | Cue | Rail | Wrong end | Use it |
|---|---|---|---|---|
| **Either end** (`either`, default) | Both ends' arcs | Open | Both ends pay | Free choice: both directions shown, neither favoured |
| **Restricted cued** (`restricted`) | Cued end's arc | The other half closed | Cannot be reached | Following the cue with only one way to go |
| **Cued, can correct** (`retry`) | Cued end's arc | Open | `wrong_end`, nothing else; he can go on to the cued end | The first step with both directions open |
| **Cued, one choice** (`cued`) | Cued end's arc | Open | `reach_wrong`: no juice; the hold and the snatch, as a reach | A real choice |

The ends are named by where they are, seen from the front of the arm: left / right on the horizontal rail, down / up on the vertical one. Each end lights the ring's arc on its side, as seen from the chair ([The rails and the ring](#the-rails-and-the-ring)).

### The rails and the ring

**Reach.** Holding the tool's orientation from the maze start, sideways to ±0.15 m and down to −0.12 m are fine (every joint at least 17 deg from its limit; at −0.12 m the apple bottom is at 0.90 m, above the 0.88 m floor). Up is the limit: the arm nears a singular pose above +0.02 m, and +0.08 m is out of reach. So the vertical span is −0.12 to +0.02 m, and **Vertical** starts in its middle, 5 cm below the maze start (A1 to A7 `[1.6, 53.6, 1.0, 63.4, 0.6, 96.1, 118.5]`; the CLIK posture is built from it at launch). Its rail is ±0.07 m: the apple bottom at 0.90 to 1.04 m, every 1 cm of it solved with every joint 17 to 31 deg from its limit. **Horizontal** starts at the maze start, the CLIK posture likewise built from it.

**A7 at the start is 118.5 deg** (Zach, at the rig 2026-12-15; 120 for a day, and 2 before). There the end effector's wires hang at 6 o'clock, seen from the chair, instead of at 10 to 11 o'clock. A7 turns the tool about its own axis, so the apple's position and the tool axis's tilt are the same as at A7 2, and so are the floor checks. Along the rails and the box, A7 moves about ±14 deg around 118.5, so it stays at least 40 deg from its ±175 deg limit (an offline estimate; the dashboard and the node check every rail and box at Start). Saved tare calibrations are kept per start pose, so every task needs a new **Calibrate** after the change.

**The ring.** The 60 LEDs are addressed in data order from the ring's `DIN`, pixels 0 to 59 ([ring addressing](../../end_effector_metro_code/README.md#ring-addressing-on-the-arm)). Each direction lights an arc of the ring centred on that direction, as seen from the chair at the start pose, `ring_cue.arc_deg` wide (90 deg, 15 pixels). Which pixels those are is the ring map, three per-run settings that every task with a ring shares (`helpers/ring_map.py`, written once in `sinthlab_bringup/config_source/shared.yaml`):

| Setting | Default | What it is |
|---|---|---|
| `ring_cue.led0_deg` | `266.5` | Where pixel 0's leading edge is, as an angle from his right (0 = right, 90 = up, 180 = left, 270 = down) |
| `ring_cue.clockwise` | `true` | The pixel numbers run clockwise as he sees the ring |
| `ring_cue.arc_deg` | `90.0` | How wide a direction's arc is (6 to 180 deg) |

Pixel 0 is where the data wires enter the ring, by the end effector's cable. At A7 2 it was at about 150 deg (10 o'clock: up lit from 10 to 1 o'clock), and turning A7 by +116.5 deg to 118.5 turns the ring counter-clockwise as he sees it, to 266.5 deg, by the wires at 6 o'clock. So up is pixels 22 to 36 (Vertical's up end, +Z), right 37 to 51 (Horizontal's right end, +Y), down 52 to 59 and 0 to 6 (Vertical's down end, −Z) and left 7 to 21 (Horizontal's left end, −Y): each crosses a join between the ring's strips of 15. With `led0_deg` 135, the arcs would be the four strips themselves, as they were cued before the map. The ring turns with A7, so the map holds for the start poses' A7 (118.5 deg). If A7 at the start changes, or the ring is remounted, change `ring_cue.led0_deg` in `shared.yaml` and run `build.py`: every task's cue moves with it, and an arc can cross the joins between the ring's four strips. To read it, light pixel 0 alone (Diagnostics › Visual cue › LED-by-LED test, From 0 To 0, Loop) and note its angle from the chair; Diagnostics › **Light an arc** lights any arc.

The arcs go out on whichever path `visual_cue.trigger` selects: `/arcs` over Wi-Fi, or `ARC` over the serial link (each arc a first pixel, a length and a colour; [the board's API](../../end_effector_metro_code/README.md#http-api)). `ring_cue.lit` (live) is what the go cue lights when the task does not say: `all`, or directions such as `["left", "right"]`.

### The hard end

On a rail, one end can be harder to reach than the other (`hard_end.*`, Horizontal, Vertical and Rails; off by default, live from the next trial). The elastic ([The elastic](free-move.md#the-elastic)) then pulls the apple back toward the start with a stiffness per side of the rail: `hard_end.stiffness_n_per_m` (100 N/m: holding the apple 13 cm out takes 13 N) on the hard end's side, and on the easy end's side the elastic's own stiffness (`free_move.spring.stiffness_n_per_m` when the elastic is on, else nothing). With **Either end** it is a choice between an easy and a hard reach; on the cued tabs, a cued reach that is easy or hard. It only resists: with the elastic off, a let-go apple stays where it is, and with it on it comes back at the elastic's `return_speed_mps` at most.

- **Blocks.** The hard end moves to the other end every `hard_end.block_trials` (20) trials, with nothing to tell the animal. A very long block (up to 10000) keeps it at one end for the whole run. `hard_end.first` (YAML, `random` by default, or an end's name) sets the end of block 1; turning the hard end on starts block 1 again. A trial counts toward its block when its go cue is drawn, whatever its outcome.
- **Interleaved** (`hard_end.schedule: interleaved`, **Restricted cued** only; `side_blocks`, the blocks above, is the default and what every other tab runs). Hard and easy reaches are mixed trial by trial, and the cued direction says nothing about which is coming. Direction and difficulty are drawn together from shuffled sets with the same number of left and right trials (up and down on Vertical) and the same number of hard ones each way, so every set is balanced. `hard_end.hard_fraction` (0.5) is the share of hard reaches: 0.5 and 0.25 give sets of 8 (2 or 1 hard of 4 each way), 0.2 sets of 10 (1 of 5), 0.1 sets of 20 (1 of 10). A set holds at most 40 trials. 0.33 is taken as one in three; a fraction no set holds is refused, with the nearest that fit. Runs to one end stay within `centre_out.max_repeats`. A trial is used up when its go cue is drawn, whatever its outcome, so an early touch before it costs nothing and a time-out is not repeated. A new fraction or cap starts a new set.
- **Felt or cued.** `hard_end.cue` off (default): the ring is as without it, so the hard end is felt only. On: at the go cue the hard end's arc lights in `ring_cue.colours.hard` (magenta) instead of green, and the easy end's stays green. With **Either end** both arcs light, so the colour shows which end is hard; on a cued tab only the cued end lights, so it is magenta when the cued reach is the hard one. Not with the Color Rule, whose ring is all one colour.
- **Switchable rails.** The ends are kept by side (left = down, right = up), so a `rails.axis` change keeps the block going.
- **For the operator:** the dashboard's live view labels the rail's ends `hard` and `easy`, updated at each go cue, so a swap shows from the first trial of the new block; the log notes each new block. The monkey sees neither (the ring shows the hard end only with `hard_end.cue`).

`hard_end` in the sidecar records each trial's hard end, block, trial in the block, both stiffnesses and whether it was cued, the `schedule` in force and the `difficulty` of the cued reach (`hard` or `easy`; null with **Either end**). Interleaved, `block` and `trial_in_block` are the set and the place in it, `end` is the cued end on a hard trial and the other, closed, end on an easy one, and `hard_fraction` and `set_trials` give the share the set holds and its length. A recording without `schedule` is from before it existed: side blocks. `spring` records the stiffness on each side (`ends_n_per_m`). Nothing is marked when the hard end moves.

### Rails (switchable)

The two fixed rails start from different poses, and the CLIK reads its posture once at launch, so changing between Horizontal and Vertical needs a new Start. **Rails (switchable)** runs both from Vertical's start, so `rails.axis` (`horizontal` | `vertical`, on the front page) can change between trials with no restart. Both rails are checked at start-up; the horizontal rail from this lower start has been checked only in software. The tab and `centre_out.max_repeats` carry over a switch. Ends: `rails.left_m` / `right_m` (0.15 m), `rails.down_m` / `up_m` (0.07 m), per-run, all four from the profile. Because `rails.axis` is live, all four ends must lie at least 5 mm beyond `centre_out.end_tol_m`, not only the two of the rail in use ([Settings to know](#settings-to-know)). `trials.csv` records each trial's `rail`.

### Free (3-D)

The apple is free inside a box around the start (`free_move.box.*`: 3 cm toward him, 5 cm away, ±15 cm sideways, 7 cm down, 6 cm up). Tabs (`free_reach.cue`): **Any direction** (`either`: whole ring, every reach pays) and **Cued** (`cued`: one direction's arc, `free_reach.directions`). The perturbation is a separate live setting, `perturb.kind`, and acts only in **Cued**:

- `none`: standard cued reaches.
- `jump`: `perturb.jump_delay_min_sec`..`max_sec` (0.1 to 0.3 s) after the go, if he has not gripped yet, the apple jumps `perturb.jump_m` (1.5 cm) in `perturb.jump_sec` (0.1 s); the reach is then measured from where it landed (`jump`, `jump_end`). If he grips first there is no jump (`jump_skipped`).
- `bump`: once he has gone `perturb.bump_at_m` (2.5 cm) along the cue, a force pulse of `perturb.bump_force_n` (5 N) across the cue for `perturb.bump_sec` (0.15 s), added to his own force, so he can push back at once; in 3-D also `perturb.bump_depth_force_n` (3 N) toward or away from him, by `perturb.bump_depth_rules` (`against` or `with` his depth movement at the onset, or a fixed `toward` / `away`). The target stays (`bump`, `bump_end`). Uncorrected, a bump moves the apple force × duration / `free_move.damping_ns_per_m`: 1.5 cm across and 0.9 cm in depth at 50 N s/m.

Angles (`perturb.jump_angles_deg`, `perturb.bump_angles_deg`, default 90° and 270°: perpendicular, both sides) are from the cued direction, counter-clockwise as he sees the plane. Trials come in shuffled blocks: every direction `free_reach.block_trials` (6) times, `round(perturb.probability × block_trials)` of them perturbed (2 at 0.33), never more than `perturb.max_in_row` (1) perturbed in a row. Any change of cue, perturbation or settings starts a new block. The grip (`grip`, the reaction time) is the hand's force on the apple at least `grip.threshold_n` (3 N) for `grip.hold_sec`, or the apple moved `grip.move_m` (5 mm); no touch sensor is read.

The dashboard and the node refuse any setting whose reaches, jumps or bumps would need the apple outside the box (5 mm margin), before a run and on every live change. With all four directions the reach can be 5 cm; without up, 6 cm; left and right only, 12 cm. `frontal` holds the apple to the plane facing him and drops the bump's depth part.

A jump comes before he holds the apple, so it drives the admittance's equilibrium along a minimum-jerk path (`AdmittanceMoveAction.displace()`). A bump comes while he holds it, so it is a force, not a position: added to his hand's force in the admittance (`push()`), like a force pulse on a free manipulandum, with the correction left to him. For the bump's depth rule, his depth movement is his depth velocity if at least `perturb.bump_depth_still_mps` (0.02 m/s), else the depth he has moved the apple so far (if 5 mm or more), else toward or away at random; the rules are balanced with the angles in each block. If the box has less room that way than the depth force would move the apple, the force is scaled down and the log says so.

## Settings to know

**Before the first session**

- The monkey's profile sets the feel, the pacing (quiet window and its guard, time to respond), the reward, and on the rails the ends. Tune the feel in Free Move and save it to the profile first. The posture check refuses a rail end the arm cannot reach safely.
- `force_release.snatch_after_sec` (0.5 s, front page, live): how long the arm holds after the outcome before it takes the apple back. The snatch itself is no longer a setting: every trial ends with it, so he never has to learn to let go. Longer shows the reward ring longer; the 800 ms reward tone plays on as the arm leaves either way.
- `tare_calibration.*` (per-run, on): the force zero is measured with nobody touching the apple, by **Calibrate** before the monkey is in (`source` saved, the default) or at **Start** (`source` here). Leave it on: a resting hand in the quiet window made the untouched arm creep along the rail. The calibration also fails if the robot state drops out during the hold ([the pre-task calibration](free-move.md#the-pre-task-calibration)).
- **SmartPad (Per-run tab):** these tasks run only on "Z lock 2500, X/Y 1000, rot 120" (`required_profile`); the stiffness dropdown offers only that profile, and the edit, the sender and **Start** refuse another. The cabinet's report is still checked before every go (`smartpad_mismatch`).
- **The cues are fixed.** The go, reward, wrong-choice and early-touch tones and colours are shown read-only under **Fixed** and cannot be edited; `audio_cue.enabled` still mutes every tone.
- **Free (3-D):** `free_move.rail_axis` (`none` or `frontal`) and the box are per-run.

**Between sessions, as he learns**

- The tab (above). `centre_out.max_repeats` (3): a lower cap breaks up runs to one end; 0 removes it.
- `centre_out.end_tol_m` (2 cm, 0.5 to 3 cm): larger counts a reach sooner. Every end must lie at least 5 mm beyond it (all four on Rails, switchable), or a hand that has not moved could score; a 1 cm reach needs a tolerance of 0.5 cm. The dashboard refuses a tolerance or a rail end that breaks this, on an edit and at **Start**, the node refuses it as a live change, and the monkey's profile notes it on the tolerance field.
- `wrong_timeout_sec` (where he can be wrong: **Cued, one choice**, Free's **Cued**): a time-out at park after a wrong choice, after the hold and the snatch. 0 s by default. The same setting in every choice task.
- `quiet_window_sec`, or the staircase `quiet_ramp.*`: lengthen the wait as he learns to hold still.
- `response_timeout_sec` (30 s): the Free YAML suggests shortening it over training, toward 1 s.
- **Free:** `free_reach.distance_m`, `cone_deg` (15°, narrower is harder), `directions`, the cue delay, and `perturb.kind` / `probability`. A lower profile damping makes the same bump move the apple further.
- **Elastic** (`free_move.spring.enabled`, `stiffness_n_per_m`, off): harder to push the farther the apple is from the start, along the rail (Free: in the box, toward where a jump put it); see [The elastic](free-move.md#the-elastic).
- **Hard end** (rails: `hard_end.enabled`, `stiffness_n_per_m`, `schedule`, `block_trials`, `hard_fraction`, `cue`, off): one end of the rail stiffer than the other, swapped between blocks or (**Restricted cued**) mixed trial by trial, felt only or cued by the ring; see [The hard end](#the-hard-end).

**Live, during a run**

Every setting on the front page is live and applies from the next trial, as are the tabs and `rails.axis`. The variant, the rail ends, `free_move.rail_axis` and the box are not: change them with **Stop** and a new **Start**, which repeats the tare calibration.

## Training

Suggested. Only the horizontal rail has been run with a monkey (one session, by 2026-11-25); the rest is not yet tried.

1. **Before this task:** Free Move (handling, the feel tuned and saved to the profile). The rail ends come from the profile's reach.
2. **Horizontal**, then **Vertical** (the suggested progression: Free Move, then the horizontal rail, then the vertical rail, then the [Maze](maze.md)).
3. **Within a rail, the tabs can be worked through in one session**, from following the cue to choosing: **Restricted cued**, **Cued, can correct**, **Cued, one choice**, then **Either end** (the order in the rail YAMLs).
4. **Rails (switchable)** once both rails are learned, to mix them without restarts.
5. **Free (3-D):** **Any direction**, then **Cued** with `perturb.kind: none`, then jumps or bumps.

No criterion for moving on is set in the code. The measure to follow on the rails is **First choice correct · last 20** on the Run pane (`first_correct`, the first end reached, in **Cued, can correct** and **Cued, one choice**); in Free, **Standard · last 20** against **Perturbed · last 20**.

If he keeps going to one end whatever the cue, the side-bias tile (**Left reaches · last 20**, or **Up reaches**) shows it; lower `centre_out.max_repeats`, or go back a tab. If he moves during the cue, lengthen the quiet window slowly; every early touch is a time-out.

## Before the first session

Do these without a monkey, from `kuka test`, hand on the E-stop. First do Free Move's checks on its page (the force sign and the untouched arm not creeping; [free-move.md](free-move.md)).

- [ ] **Park and the first move.** With the task selected, *Before you start* lists **Park pose** elbow positive, the SmartPad app (the version with the per-task park) shows the same park in its dialog, and it takes the arm to that park; after **Start** the first move is short and the log says "First move: the arm is on this task's side of the elbow". Started with the elbow-negative park chosen by hand instead, the run shows **First move refused** and does not move; **Stop** ends it at once.
- [ ] **SmartPad profile.** On the Per-run tab the stiffness dropdown lists only "Z lock 2500, X/Y 1000, rot 120", and `experiment` is greyed out.

- [ ] **Tare calibration.** At **Start** the arm goes to the start pose, holds about 4 s and parks; the dashboard says it is calibrated and waits, and **Resume** starts trial 1. Touching the apple during the hold fails it and pauses; **Resume** redoes it. If an untouched arm fails repeatedly, the log line "Pre-task calibration done: tare ... (steady within X N)" gives the real spread for `tare_calibration.steady_n`.
- [ ] **Vertical, hold.** Let go at a few heights on the rail: the arm stays where it is let go.
- [ ] **No creep.** Untouched on either rail, the arm does not drift. If it does, turn on `free_move.debug_log_enabled` (Per-run), push the arm to a few points along the rail, let go and read the force at rest: a reading that changes with position is the cause.
- [ ] **Ring.** From the chair, with the arm at the start pose, each cued end's arc is on the side of its end. If not, light pixel 0 alone (Diagnostics › Visual cue › LED-by-LED test) and set `ring_cue.led0_deg` to its angle (in `config_source/shared.yaml`, then `build.py`): every task follows.
- [ ] **Go cue light.** The cue stays lit after the go tone until the arm moves, then goes out (`ring_cue.off_at: move`, fixed in every task but Foraging).
- [ ] **Restricted cued.** Pushed toward the closed end, the arm stops at the centre (a soft wall).
- [ ] **Cued, can correct.** The wrong end does nothing (`wrong_end` in the log); going on to the cued end pays.
- [ ] **Cued, one choice.** A wrong end plays the low (400 Hz) tone, holds 0.5 s and snatches with no shake, like a cued end; with `wrong_timeout_sec` above 0 the arm then waits that much longer at park. A cued end plays the 800 Hz tone with the white ring.
- [ ] **Tones.** Every tone lasts 800 ms: go, reward, wrong choice and early touch. The reward tone starts with the valve's click, not after it, and plays on as the arm leaves. **Cued, can correct** plays nothing at the wrong end, and a time-out plays nothing.
- [ ] **Snatch.** The arm leaves 0.5 s after the reward cue whether or not the apple is held, and is not violent against a firm grip. Letting a choice window run out while holding the apple: the arm holds 0.5 s, then snatches too.
- [ ] **Stop during a burst.** With `reward_pulse.count` 3, **Stop** right after a rewarded reach: the remaining pulses do not fire, and `trials.csv` shows `1/3` in `reward_bursts`. With **Pause** instead, all three fire.
- [ ] **End tolerance.** A 1 cm reach with a 2 cm `centre_out.end_tol_m` is refused at **Start** with the reason; with 0.5 cm it runs and the start pose does not score.
- [ ] **Rails (switchable).** The start-up log says "Both rails, horizontal and vertical, checked safe at the start pose"; switching `rails.axis` mid-run changes the rail from the next trial.
- [ ] **Free (3-D).** The box passes the start-up check. With a hand on the apple, a jump is felt but not violent, and a bump pushes the hand off course but is easy to resist (set `perturb.jump_m` / `jump_sec`, `bump_force_n`, `bump_depth_force_n` and `bump_sec` by feel). Grip times match the recorded force.
- [ ] With a monkey's profile selected, **Start** uses it: the run file header names the profile version, and the recording folder has `subject_profile.yaml`.

## Running a session

- **Before Start**, the SmartPad app must be running: start it once per session, with this task selected on the dashboard (root README, [The app stays alive across runs](../../README.md#smartpad-app-stays-alive)). If it holds the other park (the elbow-negative park, chosen by hand on the SmartPad), **Start** waits for **Use** on the SmartPad, which moves the arm to this task's park (elbow positive) high over the base; then the run starts by itself. If the dashboard shows **First move refused** anyway (an older app, or one the dashboard cannot hear), nothing moves: press **Stop**, restart the app with this task selected, then **Start** again.
- **Before Start**, with the chair empty: **Calibrate** in the top bar's Set-up step measures the resting force at this start pose (the arm goes there, holds still about 4 s and parks: the [tare calibration](free-move.md#the-pre-task-calibration)). Keep hands off. One calibration serves every task with the same start pose and stiffness profile for 12 h (the work day), so tasks can then be switched with the monkey in. **Start** refuses without one.
- **The Run pane** shows **Mode** (the tab), the side bias (**Left reaches · last 20** or **Up reaches · last 20**), **Rail** (Rails, switchable) and, in the cued tabs, **First choice correct · last 20**. In Free: **Standard · last 20**, **Perturbed · last 20** and **Grip time**. **Misses** counts time-outs and early touches.
- **Pause**, not **Stop**, for a break: it keeps the calibration and costs no restart. A Stop and a new Start repeat the calibration, so do that without the monkey (also to redo the tare in a long session). **Stop** cancels any reward pulses still to come; **Pause** lets an earned burst finish.
- **"No valid robot state"** on the dashboard means the quiet window is waiting for fresh force readings (`quiet_state_wait`); check FRI. **Stop** or **Pause** ends the trial.

Seen so far (the first session with a monkey, by 2026-11-25): the arm crept along the horizontal rail on its own when a resting hand became part of the force zero. The fixes were the per-trial tare check (`free_move.tare_tol_n`), then the pre-task calibration, now on by default. The same session added the snatch and the cue that stays lit until he moves.

## Data

**Events (rails):** `closed_end` (**Restricted cued**: the closed end), `target` (an end's name, or `either`), `cue_preview`, `cue_go`, `armed`, `cue_off` (`off_at: move`), `wrong_end` (**Cued, can correct**, each arrival), then `reach` or `reach_wrong` with the end's name, or `response_timeout`; then `snatch_wait` and `snatch` (not after a wrong end in **Cued, one choice**, which parks at once). Older recordings made with the snatch off have `release_wait` and `released` instead. The common events are in the root README, [The free-move tasks](../../README.md#the-free-move-tasks).

**Events (Free):** `target` (the direction, or `any`), `grip` (the force, N), `jump` (angle) / `jump_end` / `jump_skipped`, `bump` (angle) / `bump_end`, then `reach` or `reach_wrong` with the direction the reach ended in (degrees, 0 = right, 90 = up).

**Per sample:** the free-move tasks' six columns (`eq_dx`..`eq_dz`, the equilibrium from the start; `f_adm_x`..`f_adm_z`, the force that moved it). Every variant also records the apple's force sensor (`fsr_raw`, `fsr_t_ms`, `fsr_age_ms`, `haptic_pct`; `end_effector.fsr_rate_hz`).

**Sidecar:** `tare` (the trial's quiet-window reading and the calibration it was checked against) and `moves` in every variant; on the rails with the hard end on, `hard_end` ([The hard end](#the-hard-end)); in Free, `free_reach` (cue, direction, perturbation, angle, depth rule, block, cue delay) and `free_reach_result` (whether it was delivered, the force, the depth part and its basis, the crossing angle and error).

**Learning measures:** rails, `first_correct` per trial and `pct_right` per session (on the cued tabs, the first end reached was the goal, before any correction); `chosen_end` and `rail` for side bias (`pct_left`, `pct_up`). Free, `correct`, and per session (Cued tab) `pct_right_standard` against `pct_right_perturbed`, and `median_grip_s`. The columns are listed in the reference below.

## Code

- [`orchestrators/free_move_orchestrator.py`](../../sinthlab_bringup/orchestrators/free_move_orchestrator.py): the trial, the outcome, the snatch and the one-choice retreat.
- [`actions/centre_out.py`](../../sinthlab_bringup/sinthlab_bringup/actions/centre_out.py) and [`helpers/reach_targets.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/reach_targets.py): the rail reach, the tabs and which part of the rail is open (tested in [`test_reach_targets.py`](../../sinthlab_bringup/test/test_reach_targets.py) and [`test_centre_out_monitor.py`](../../sinthlab_bringup/test/test_centre_out_monitor.py)).
- [`helpers/switch_rails.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/switch_rails.py): Rails (switchable) ([`test_switch_rails.py`](../../sinthlab_bringup/test/test_switch_rails.py)).
- [`actions/free_reach.py`](../../sinthlab_bringup/sinthlab_bringup/actions/free_reach.py) and [`helpers/free_reach.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/free_reach.py): Free (3-D), the schedule, jumps, bumps and the box check ([`test_free_reach.py`](../../sinthlab_bringup/test/test_free_reach.py)).
- [`actions/admittance_move.py`](../../sinthlab_bringup/sinthlab_bringup/actions/admittance_move.py): the rails, the box, the closed half, and the jump (`displace()`) and bump (`push()`).
- [`actions/haptic_guidance.py`](../../sinthlab_bringup/sinthlab_bringup/actions/haptic_guidance.py), [`actions/go_cue.py`](../../sinthlab_bringup/sinthlab_bringup/actions/go_cue.py), [`helpers/tare_check.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/tare_check.py).
- [`helpers/outcome_tables.py`](../../sinthlab_bringup/sinthlab_bringup/helpers/outcome_tables.py), `CentreOutTables` and `FreeReachTables`: the table columns.

## Open questions and history

- Open: in Free, the `trials.csv` columns `force_n` and `depth_force_n` are always blank (`FreeReachTables` does not fill them); the values are in the sidecar's `free_reach_result`.
- Open: Free has no haptic guidance (no `haptic` block). Its force sensor is recorded; reading it for a release abort is still to build (consolidation plan, Phase 2).
- Open: the criterion for moving from one tab to the next, and whether **Either end** comes last (as the rail YAMLs have it) or first.
- Ideas in the code, not built: trigger the jump from hand proximity once camera tracking is live (the delay after the go stands in for it), and read a touch sensor for the grip.
- 2026-12-11 (Zach, 2026-12-07): `ring_cue.off_at: move`, the setting these tasks already used, is now the standard in every task but Foraging: fixed, and checked by CI in every task YAML. `end` is no longer offered.
- 2026-12-05 (Zach): Rails (switchable) gets Horizontal's and Vertical's haptic guidance and force-sensor recording, so it can replace them once rig-checked. One ramp serves both rails: the buzz starts 5 cm from the goal (Horizontal alone uses 10 cm, which would buzz from the centre of the 7 cm vertical rail).
- 2026-12-04, #26: the SmartPad app stays alive across runs, started once per session (Zach, 2026-12-02). Between runs it holds the park the run ended at; a **Start** on a task of the other park family waits for **Use** on the SmartPad, which moves the arm to the task's park first.
- 2026-12-04 (#40, Zach, after a session on this task): the reward tone starts with the reward pulse in every task: the reward itself starts it, just before it sends the pulse, so the tone and the valve's click come together. Before, the valve clicked first and the tone followed.
- 2026-12-04 (#25): the snatch is the standard in every task and `force_release.snatch` is gone (Zach, after a rig test of Apple Pluck): every trial holds `force_release.snatch_after_sec` (0.5 s), then parks at the quick-retreat speed, missed choices included. #30 had made a missed choice wait for release; #25 removed the release wait.
- 2026-12-04 (#37): the standard cues, the same in every task (Zach): go 1500 Hz, 800 ms (was 500 ms); reward 800 Hz, 800 ms, with the white ring; a new wrong-choice tone, 400 Hz, 800 ms, on `reach_wrong`; early touch 220 Hz, 800 ms. The old end tone for any reach (800 Hz, 350 ms) is gone. **Cued, can correct** stays silent at the wrong end.
- 2026-12-04 (#29): Rails (switchable) starts (the constructor ran the fixed-rail check with the axis `switch` and raised). Every end must lie at least 5 mm beyond `centre_out.end_tol_m`, checked on edits, at **Start**, in the live gate and in the profile; **Cued, can correct** on a short rail counts a second visit to the wrong end once the arm is back past the centre.
- 2026-12-11: every wrong choice holds 0.5 s, then snatches, like a right one (Zach, 2026-12-07: on **Cued, one choice** the arm parked at once while the hand still pushed and shook for about 0.2 s). `centre_out.wrong_timeout_sec` became `wrong_timeout_sec`, one setting for every choice task, applied at park after the snatch.
- 2026-12-04 (#30): the pre-task calibration and the quiet window count only valid, fresh force readings; a dropout fails the calibration or makes the window wait.
- 2026-12-04 (#32, #39): these tasks are held to the Z-lock profile on the Per-run tab, the sender and **Start**. The SmartPad app hands over at the task's own park (the park is the sixth setting in its dialog); a first move across the straight elbow is refused (`park_mismatch`). Deploy the new app with this change.
- 2026-12-04 (#34): **Stop** cancels the reward pulses not yet sent; **Pause** does not (Zach, 2026-12-03). `trials.csv` gains `reward_bursts` and `reward_gap_ms`.
- 2026-12-03: page written.
- 2026-11-25: after the first session with a monkey: the per-trial tare check against arm creep, the snatch (on in every variant), and the go cue lit until he moves; then the pre-task tare calibration at Start (merged in PR #14, 2026-11-27).
- 2026-11-25: **Rails (switchable)** added (PR #13). **Cued, can correct** added, and a wrong end in **Cued, one choice** parks at once (PR #12). Free's bump became a force pulse he can push back against, instead of a set displacement.
- 2026-11-24: Cued Pull folded into Cued Reaches as its Free (3-D) variant. **Restricted cued** replaced the one-end-only modes. **Either end** lights the whole ring. One reward cue in every task, the whole ring white.
- 2026-11-23: Cued Reaches became a card of its own, with Horizontal and Vertical keeping the experiment keys `move_horizontal` / `move_vertical` so recordings stay comparable; the modes became switchable mid-session.

## Settings reference

<!-- BEGIN GENERATED: reference (python3 experiment_ctrl_gui/task_docs.py; do not edit by hand) -->
Generated from the task's YAML, its file in `sinthlab_bringup/helpers/tasks/`, `live_params.py`, `profiles.py` and `outcome_tables.py`. To change a description, edit the comment on the key's line in the YAML's source in `sinthlab_bringup/config_source/` and run its `build.py` ([Task settings files](../../README.md#task-settings-files)), then run `python3 experiment_ctrl_gui/task_docs.py`. **Live** settings can change during a run and apply from the next trial; *Live, next move* settings apply from the arm's next move. **Per-run** settings are fixed from Start to Stop.

### Horizontal (`move_horizontal`)

| | |
|---|---|
| Dashboard | Cued reaching › Cued Reaches › Horizontal |
| Tabs | **Either end** · Restricted cued · Cued, can correct · Cued, one choice (default in bold). They set `centre_out.target`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`move_horizontal.yaml`](../../sinthlab_bringup/config/move_horizontal.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=move_horizontal` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 65 live, 66 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Max repeats at the same end | `centre_out.max_repeats` | `3` | 0 – 20 | Live | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| Time-out after a wrong choice [s] | `wrong_timeout_sec` | `0.0` | 0 – 60 | Live | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued, one choice.* |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| Elastic: harder farther from the start | `free_move.spring.enabled` | `false` |  | Live | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| Elastic stiffness [N/m] | `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| Elastic return speed [m/s] | `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | Live | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go *Shown while `free_move.spring.enabled` is on.* |
| Hard end: one end stiffer | `hard_end.enabled` | `false` |  | Live | on = one end hard, from the next trial (turning it on starts block 1) |
| Hard end stiffness [N/m] | `hard_end.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | the hard end's side: the elastic's stiffness there [N/m] (0-400); 100 takes 13 N to hold the apple 13 cm out |
| Hard end schedule | `hard_end.schedule` | `"side_blocks"` | `side_blocks` · `interleaved` | Live | restricted cued only: side_blocks = the hard end stays at one end for a block \| interleaved = hard and easy reaches mixed, the direction says nothing about which *Only in: Restricted cued.* *Shown while `hard_end.enabled` is on.* |
| Hard end swaps every [trials] | `hard_end.block_trials` | `20` | 1 – 10000 | Live | the hard end moves to the other end after this many trials (no signal); very long = one end for the whole run *Shown while `hard_end.schedule` is `side_blocks`.* |
| Hard reaches, fraction of trials | `hard_end.hard_fraction` | `0.5` | 0 – 1 | Live | interleaved: the hard reaches, as a fraction of the trials; left and right get the same share *Only in: Restricted cued.* *Shown while `hard_end.enabled` is on and `hard_end.schedule` is `interleaved`.* |
| Cue the hard end (ring colour) | `hard_end.cue` | `false` |  | Live | on = at the go cue the hard end's arc lights in ring_cue.colours.hard instead of green; off = felt only |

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
<summary>All live settings (65)</summary>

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
| `centre_out.enabled` | `true` |  | off = plain free movement on the rail, one session per trial (the session's end rewards) |
| `centre_out.max_repeats` | `3` | 0 – 20 | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| `hard_end.enabled` | `false` |  | on = one end hard, from the next trial (turning it on starts block 1) |
| `hard_end.stiffness_n_per_m` | `100.0` | 0 – 400 | the hard end's side: the elastic's stiffness there [N/m] (0-400); 100 takes 13 N to hold the apple 13 cm out |
| `hard_end.schedule` | `"side_blocks"` | `side_blocks` · `interleaved` | restricted cued only: side_blocks = the hard end stays at one end for a block \| interleaved = hard and easy reaches mixed, the direction says nothing about which *Only in: Restricted cued.* |
| `hard_end.block_trials` | `20` | 1 – 10000 | the hard end moves to the other end after this many trials (no signal); very long = one end for the whole run |
| `hard_end.first` | `"random"` | `random` · `left` · `right` · `down` · `up` | the hard end in block 1: random \| left / right |
| `hard_end.hard_fraction` | `0.5` | 0 – 1 | interleaved: the hard reaches, as a fraction of the trials; left and right get the same share *Only in: Restricted cued.* |
| `hard_end.cue` | `false` |  | on = at the go cue the hard end's arc lights in ring_cue.colours.hard instead of green; off = felt only |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; a time-out ends the trial (no reward) and the arm parks after force_release.snatch_after_sec, taking the apple from the hand; in plain rail sessions this is the initial movement deadline |
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued, one choice.* |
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
| `haptic.enabled` | `true` |  | off = no buzz |
| `haptic.min_pct` | `30` | 0 – 100 | strength as the goal comes within ramp_start_m [%] -- a coin ERM needs some drive to spin at all |
| `haptic.max_pct` | `100` | 0 – 100 | strength at ramp_full_m and closer [%] |
| `haptic.ramp_start_m` | `0.1` | 0.005 – 0.3 | the buzz starts this far from the goal [m] |
| `haptic.ramp_full_m` | `0.02` | 0 – 0.1 | full strength this close to the goal [m] |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.lit` | `["left", "right"]` |  | the left and right arcs, with no choice; all, or directions (up, right, down, left) |
| `ring_cue.colours.hard` | `[255, 0, 255, 0]` | 0 – 255 | the hard end's arc at the go cue, with hard_end.cue on -- magenta |

</details>

<details>
<summary>All per-run settings (66)</summary>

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
| `experiment` | `"move_horizontal"` |  | Cued Reaches, horizontal: the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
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
| `free_move.rail_axis` | `"y"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | quoted: a bare y is read as true. The rail: the base Y axis through the start (none = free in every direction, as Free Move) |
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

- `target`: the goal: an end's name, or either
- `closed_end`: the end closed off this trial (restricted cued), else blank
- `chosen_end`: the end the arm reached, blank if none
- `correct`: 1 = reached a goal end, 0 = the other end, blank = no reach
- `first_correct`: 1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: before he corrected), blank = no reach
- `n_wrong_end`: cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)
- `rail`: the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)
- `end_tol_m`: how close to an end counted as reaching it [m]

**sessions.csv**

- `pct_left`: side bias: reaches that went to this end, of all reaches [%]

</details>

### Vertical (`move_vertical`)

| | |
|---|---|
| Dashboard | Cued reaching › Cued Reaches › Vertical |
| Tabs | **Either end** · Restricted cued · Cued, can correct · Cued, one choice (default in bold). They set `centre_out.target`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`move_vertical.yaml`](../../sinthlab_bringup/config/move_vertical.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=move_vertical` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 65 live, 66 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Max repeats at the same end | `centre_out.max_repeats` | `3` | 0 – 20 | Live | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| Time-out after a wrong choice [s] | `wrong_timeout_sec` | `0.0` | 0 – 60 | Live | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued, one choice.* |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| Elastic: harder farther from the start | `free_move.spring.enabled` | `false` |  | Live | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| Elastic stiffness [N/m] | `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| Elastic return speed [m/s] | `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | Live | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go *Shown while `free_move.spring.enabled` is on.* |
| Hard end: one end stiffer | `hard_end.enabled` | `false` |  | Live | on = one end hard, from the next trial (turning it on starts block 1) |
| Hard end stiffness [N/m] | `hard_end.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | the hard end's side: the elastic's stiffness there [N/m] (0-400); 100 takes 13 N to hold the apple 13 cm out |
| Hard end schedule | `hard_end.schedule` | `"side_blocks"` | `side_blocks` · `interleaved` | Live | restricted cued only: side_blocks = the hard end stays at one end for a block \| interleaved = hard and easy reaches mixed, the direction says nothing about which *Only in: Restricted cued.* *Shown while `hard_end.enabled` is on.* |
| Hard end swaps every [trials] | `hard_end.block_trials` | `20` | 1 – 10000 | Live | the hard end moves to the other end after this many trials (no signal); very long = one end for the whole run *Shown while `hard_end.schedule` is `side_blocks`.* |
| Hard reaches, fraction of trials | `hard_end.hard_fraction` | `0.5` | 0 – 1 | Live | interleaved: the hard reaches, as a fraction of the trials; left and right get the same share *Only in: Restricted cued.* *Shown while `hard_end.enabled` is on and `hard_end.schedule` is `interleaved`.* |
| Cue the hard end (ring colour) | `hard_end.cue` | `false` |  | Live | on = at the go cue the hard end's arc lights in ring_cue.colours.hard instead of green; off = felt only |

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
<summary>All live settings (65)</summary>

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
| `centre_out.enabled` | `true` |  | off = plain free movement on the rail, one session per trial (the session's end rewards) |
| `centre_out.max_repeats` | `3` | 0 – 20 | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| `hard_end.enabled` | `false` |  | on = one end hard, from the next trial (turning it on starts block 1) |
| `hard_end.stiffness_n_per_m` | `100.0` | 0 – 400 | the hard end's side: the elastic's stiffness there [N/m] (0-400); 100 takes 13 N to hold the apple 13 cm out |
| `hard_end.schedule` | `"side_blocks"` | `side_blocks` · `interleaved` | restricted cued only: side_blocks = the hard end stays at one end for a block \| interleaved = hard and easy reaches mixed, the direction says nothing about which *Only in: Restricted cued.* |
| `hard_end.block_trials` | `20` | 1 – 10000 | the hard end moves to the other end after this many trials (no signal); very long = one end for the whole run |
| `hard_end.first` | `"random"` | `random` · `left` · `right` · `down` · `up` | the hard end in block 1: random \| down / up |
| `hard_end.hard_fraction` | `0.5` | 0 – 1 | interleaved: the hard reaches, as a fraction of the trials; left and right get the same share *Only in: Restricted cued.* |
| `hard_end.cue` | `false` |  | on = at the go cue the hard end's arc lights in ring_cue.colours.hard instead of green; off = felt only |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; a time-out ends the trial (no reward) and the arm parks after force_release.snatch_after_sec, taking the apple from the hand; in plain rail sessions this is the initial movement deadline |
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued, one choice.* |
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
| `haptic.enabled` | `true` |  | off = no buzz |
| `haptic.min_pct` | `30` | 0 – 100 | strength as the goal comes within ramp_start_m [%] -- a coin ERM needs some drive to spin at all |
| `haptic.max_pct` | `100` | 0 – 100 | strength at ramp_full_m and closer [%] |
| `haptic.ramp_start_m` | `0.05` | 0.005 – 0.3 | the buzz starts this far from the goal [m] |
| `haptic.ramp_full_m` | `0.02` | 0 – 0.1 | full strength this close to the goal [m] |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.lit` | `["down", "up"]` |  | the down and up arcs, with no choice; all, or directions (up, right, down, left) |
| `ring_cue.colours.hard` | `[255, 0, 255, 0]` | 0 – 255 | the hard end's arc at the go cue, with hard_end.cue on -- magenta |

</details>

<details>
<summary>All per-run settings (66)</summary>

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
| `experiment` | `"move_vertical"` |  | Cued Reaches, vertical: the experiment this YAML runs, on the free-move node |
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
| `free_move.rail_axis` | `"z"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | the rail: the base Z axis through the start (none = free in every direction, as Free Move) |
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

- `target`: the goal: an end's name, or either
- `closed_end`: the end closed off this trial (restricted cued), else blank
- `chosen_end`: the end the arm reached, blank if none
- `correct`: 1 = reached a goal end, 0 = the other end, blank = no reach
- `first_correct`: 1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: before he corrected), blank = no reach
- `n_wrong_end`: cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)
- `rail`: the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)
- `end_tol_m`: how close to an end counted as reaching it [m]

**sessions.csv**

- `pct_up`: side bias: reaches that went to this end, of all reaches [%]

</details>

### Rails (switchable) (`move_rails`)

| | |
|---|---|
| Dashboard | Cued reaching › Cued Reaches › Rails (switchable) |
| Tabs | **Either end** · Restricted cued · Cued, can correct · Cued, one choice (default in bold). They set `centre_out.target`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`move_rails.yaml`](../../sinthlab_bringup/config/move_rails.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=move_rails` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 66 live, 68 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Rail | `rails.axis` | `"horizontal"` | `horizontal` · `vertical` | Live | horizontal \| vertical: the rail in force (live, from the next trial; no restart) |
| Max repeats at the same end | `centre_out.max_repeats` | `3` | 0 – 20 | Live | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| End tolerance [m] | `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | Live | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| Time-out after a wrong choice [s] | `wrong_timeout_sec` | `0.0` | 0 – 60 | Live | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued, one choice.* |
| Snatch after the outcome cue [s] | `force_release.snatch_after_sec` | `0.5` | 0 – 5 | Live | how long the arm holds after the outcome (the reward cue) before it leaves for park, taking the apple from the hand; the 0.8 s reward tone plays on as the arm leaves [s] |
| Elastic: harder farther from the start | `free_move.spring.enabled` | `false` |  | Live | true = a spring pulls the apple back toward the trial's start (live, from the next trial) |
| Elastic stiffness [N/m] | `free_move.spring.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | how much harder per metre from the start [N/m]: at 100, holding the apple 10 cm out takes 10 N |
| Elastic return speed [m/s] | `free_move.spring.return_speed_mps` | `0.0` | 0 – 0.1 | Live | with no hand on it the spring takes the apple back toward the start at most this fast [m/s]; 0 = it stays where he lets go *Shown while `free_move.spring.enabled` is on.* |
| Hard end: one end stiffer | `hard_end.enabled` | `false` |  | Live | on = one end hard, from the next trial (turning it on starts block 1) |
| Hard end stiffness [N/m] | `hard_end.stiffness_n_per_m` | `100.0` | 0 – 400 | Live | the hard end's side: the elastic's stiffness there [N/m] (0-400); 100 takes 13 N to hold the apple 13 cm out |
| Hard end schedule | `hard_end.schedule` | `"side_blocks"` | `side_blocks` · `interleaved` | Live | restricted cued only: side_blocks = the hard end stays at one end for a block \| interleaved = hard and easy reaches mixed, the direction says nothing about which *Only in: Restricted cued.* *Shown while `hard_end.enabled` is on.* |
| Hard end swaps every [trials] | `hard_end.block_trials` | `20` | 1 – 10000 | Live | the hard end moves to the other end after this many trials (no signal); very long = one end for the whole run *Shown while `hard_end.schedule` is `side_blocks`.* |
| Hard reaches, fraction of trials | `hard_end.hard_fraction` | `0.5` | 0 – 1 | Live | interleaved: the hard reaches, as a fraction of the trials; left and right get the same share *Only in: Restricted cued.* *Shown while `hard_end.enabled` is on and `hard_end.schedule` is `interleaved`.* |
| Cue the hard end (ring colour) | `hard_end.cue` | `false` |  | Live | on = at the go cue the hard end's arc lights in ring_cue.colours.hard instead of green; off = felt only |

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
<summary>All live settings (66)</summary>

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
| `centre_out.enabled` | `true` |  | off = plain free movement on the rail, one session per trial (the session's end rewards) |
| `centre_out.max_repeats` | `3` | 0 – 20 | restricted / cued: at most this many trials in a row to the same end (0 = no cap) *Only in: Cued, one choice, Cued, can correct, Restricted cued.* |
| `centre_out.end_tol_m` | `0.02` | 0.005 – 0.03 | this close to an end counts as reaching it [m] *Only in: Either end, Cued, one choice, Cued, can correct, Restricted cued.* |
| `rails.axis` | `"horizontal"` | `horizontal` · `vertical` | horizontal \| vertical: the rail in force (live, from the next trial; no restart) |
| `hard_end.enabled` | `false` |  | on = one end hard, from the next trial (turning it on starts block 1) |
| `hard_end.stiffness_n_per_m` | `100.0` | 0 – 400 | the hard end's side: the elastic's stiffness there [N/m] (0-400); 100 takes 13 N to hold the apple 13 cm out |
| `hard_end.schedule` | `"side_blocks"` | `side_blocks` · `interleaved` | restricted cued only: side_blocks = the hard end stays at one end for a block \| interleaved = hard and easy reaches mixed, the direction says nothing about which *Only in: Restricted cued.* |
| `hard_end.block_trials` | `20` | 1 – 10000 | the hard end moves to the other end after this many trials (no signal); very long = one end for the whole run |
| `hard_end.first` | `"random"` | `random` · `left` · `right` · `down` · `up` | the hard end in block 1: random \| left / right on the horizontal rail, down / up on the vertical one (left = down, right = up) |
| `hard_end.hard_fraction` | `0.5` | 0 – 1 | interleaved: the hard reaches, as a fraction of the trials; left and right get the same share *Only in: Restricted cued.* |
| `hard_end.cue` | `false` |  | on = at the go cue the hard end's arc lights in ring_cue.colours.hard instead of green; off = felt only |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | maximum choice time from armed [s]; a time-out ends the trial (no reward) and the arm parks after force_release.snatch_after_sec, taking the apple from the hand; in plain rail sessions this is the initial movement deadline |
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued, one choice.* |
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
| `haptic.enabled` | `true` |  | off = no buzz |
| `haptic.min_pct` | `30` | 0 – 100 | strength as the goal comes within ramp_start_m [%] -- a coin ERM needs some drive to spin at all |
| `haptic.max_pct` | `100` | 0 – 100 | strength at ramp_full_m and closer [%] |
| `haptic.ramp_start_m` | `0.05` | 0.005 – 0.3 | the buzz starts this far from the goal [m]; one value for both rails: 0.1 (Horizontal's) would buzz from the centre of the 7 cm vertical rail |
| `haptic.ramp_full_m` | `0.02` | 0 – 0.1 | full strength this close to the goal [m] |
| `visual_cue.enabled` | `true` |  | master switch for the ring; false = dark throughout |
| `visual_cue.brightness` | `0.02` | 0 – 0.3 | the ONE control of how bright the ring is (0.02 = about 5 of 255; the LEDs' lowest steps are near 0.005): every colour is at full value, this scales them all; 0-0.3 (0 = leave the board's own); sent to the board at every run start and change, RAM only [fraction] |
| `visual_cue.trigger` | `"serial"` | `serial` · `wifi` | serial (the RS-422 link) or wifi (the board's access point) |
| `ring_cue.lit` | `["all"]` |  | the whole ring, with no choice (a choice lights the cued end's arc); all, or directions (up, right, down, left) |
| `ring_cue.colours.hard` | `[255, 0, 255, 0]` | 0 – 255 | the hard end's arc at the go cue, with hard_end.cue on -- magenta |

</details>

<details>
<summary>All per-run settings (68)</summary>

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
| `experiment` | `"move_rails"` |  | Cued Reaches, rails (switchable): the experiment this YAML runs, on the free-move node |
| `state_topic` | `"lbr_state"` |  | LBRState topic, relative to the robot namespace |
| `base_link` | `"lbr_link_0"` |  | URDF base link the motion is computed in |
| `end_effector_link` | `"lbr_link_ee"` |  | URDF end-effector link that is moved |
| `rails.left_m` | `0.15` | 0.02 – 0.3 | the horizontal rail's left end, from the start [m] (per-run; checked safe at start-up) |
| `rails.right_m` | `0.15` | 0.02 – 0.3 | the horizontal rail's right end, from the start [m] (per-run) |
| `rails.down_m` | `0.07` | 0.02 – 0.3 | the vertical rail's lower end, from the start [m] (per-run; apple bottom 0.90 m) |
| `rails.up_m` | `0.07` | 0.02 – 0.3 | the vertical rail's upper end, from the start [m] (per-run): the arm's reach ends just above |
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
| `free_move.rail_axis` | `"switch"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | the rail: horizontal or vertical as the rails block says, switched between trials |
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

- `target`: the goal: an end's name, or either
- `closed_end`: the end closed off this trial (restricted cued), else blank
- `chosen_end`: the end the arm reached, blank if none
- `correct`: 1 = reached a goal end, 0 = the other end, blank = no reach
- `first_correct`: 1 = the FIRST end reached was a goal end, 0 = it was the other end (cued, can correct: before he corrected), blank = no reach
- `n_wrong_end`: cued, can correct: arrivals at the wrong end before the trial ended (0 otherwise)
- `rail`: the rail: horizontal or vertical (Rails, switchable: rails.axis; else the task's own)
- `end_tol_m`: how close to an end counted as reaching it [m]

**sessions.csv**

- `pct_left`: side bias: reaches that went to this end, of all reaches on the horizontal rail [%]
- `pct_up`: side bias: reaches that went to this end, of all reaches on the vertical rail [%]

</details>

### Free (3-D) (`move_free`)

| | |
|---|---|
| Dashboard | Cued reaching › Cued Reaches › Free (3-D) |
| Tabs | **Any direction** · Cued (default in bold). They set `free_reach.cue`, live: clicking a tab during a run switches from the next trial. |
| Parameter file | [`move_free.yaml`](../../sinthlab_bringup/config/move_free.yaml) |
| Launch | [`free_move.launch.py`](../../sinthlab_bringup/launch/free_move.launch.py) `task:=move_free` |
| Orchestrator node | `free_move_orchestrator` |
| ROS controller | `kuka_clik_controller` |
| SmartPad | Z lock 2500, X/Y 1000, rot 120; damping 0.7 (Standard); elbow 30 (Standard); park elbow positive. Sent by the dashboard; tap **Use** on the SmartPad. |
| Monkey profile | Applies: the feel, reach, pacing and reward below come from the monkey's profile. |
| Settings | 73 live, 71 per-run |

#### On the front page (Task tab)

| Setting | Name | Default | Range | When | Description |
|---|---|---|---|---|---|
| Reach length [m] | `free_reach.distance_m` | `0.05` | 0.02 – 0.15 | Live | a reach ends when the apple has gone this far, in the plane facing him, from where it started [m] |
| Target cone [deg] | `free_reach.cone_deg` | `15.0` | 1 – 44 | Live | cued: the reach is correct if it ends within this angle of the cued direction [deg] *Only in: Cued.* |
| Cued directions | `free_reach.directions` | `["right", "left", "down", "up"]` |  | Live | cued directions, from the monkey's side (right, left, down, up); each lights its arc of the ring *Only in: Cued.* |
| Cue before go, min [s] | `free_reach.cue_delay_min_sec` | `0.3` | 0 – 5 | Live | the cue shows at least this long before the go tone [s]; 0.3 = the standard flash (ring_cue.off_at sets when its light goes out) |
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
<summary>All live settings (73)</summary>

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
| `session_sec` | `0.0` | 0 – 3600 | Session length [s]. Unused: every trial is one reach |
| `free_reach.directions` | `["right", "left", "down", "up"]` |  | cued directions, from the monkey's side (right, left, down, up); each lights its arc of the ring *Only in: Cued.* |
| `free_reach.distance_m` | `0.05` | 0.02 – 0.15 | a reach ends when the apple has gone this far, in the plane facing him, from where it started [m] |
| `free_reach.cone_deg` | `15.0` | 1 – 44 | cued: the reach is correct if it ends within this angle of the cued direction [deg] *Only in: Cued.* |
| `free_reach.block_trials` | `6` | 1 – 50 | trials per direction in each shuffled block *Only in: Cued.* |
| `free_reach.cue_delay_min_sec` | `0.3` | 0 – 5 | the cue shows at least this long before the go tone [s]; 0.3 = the standard flash (ring_cue.off_at sets when its light goes out) |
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
| `response_timeout_sec` | `30.0` | 2 – 600 | longest time from the go to the end of the reach [s]; shorten over training, toward 1 s |
| `wrong_timeout_sec` | `0.0` | 0 – 60 | a wrong choice (no reward: a wrong end or direction, an unpaid choice) holds and snatches like any outcome, then waits this long at park before the next trial; the same in every choice task [s] *Only in: Cued.* |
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
| `ring_cue.lit` | `["all"]` |  | with no cue, the whole ring; a cued trial lights its direction's arc |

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
| `experiment` | `"move_free"` |  | Cued Reaches, free (3-D): the experiment this YAML runs, on the free-move node |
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
| `free_move.rail_axis` | `"none"` | `none` · `x` · `y` · `z` · `frontal` · `rays` · `switch` · `maze` · `chain` | none = free in 3-D inside the box (depth free, not scored) \| frontal = held to the plane facing the monkey. Per-run |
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

- `pct_right_standard`: cued reaches with no jump or bump [%]
- `pct_right_perturbed`: cued reaches with a jump or bump [%]
- `pct_right_depth_against`: cued reaches with a bump against his depth movement [%]
- `pct_right_depth_with`: cued reaches with a bump with his depth movement [%]
- `median_grip_s`: median, from the go cue to the grip [s]

</details>
<!-- END GENERATED: reference -->

#!/usr/bin/env python3

import rclpy
from rclpy.node import Node as rclpyNode

from sinthlab_bringup.actions.move_to_position_joint_space import MoveToPositionJointSpace
from sinthlab_bringup.actions.park_move import ParkMove
from sinthlab_bringup.actions.switch_controller import SwitchControllerAction
from sinthlab_bringup.actions.admittance_move import AdmittanceMoveAction
from sinthlab_bringup.actions.safety_stop_monitor import SafetyStopMonitor
from sinthlab_bringup.actions.command_watch import CommandWatch
from sinthlab_bringup.helpers.live_params import CHOICE_GEOMETRY, choice_geometry_problem
from sinthlab_bringup.helpers.stiffness_profiles import GUARD_PARAM, SMARTPAD_PROFILES, guard_requirement
from sinthlab_bringup.actions.audio_cue import AudioCue
from sinthlab_bringup.actions.go_cue import GoCue
from sinthlab_bringup.actions.visual_cue import VisualCue
from sinthlab_bringup.actions.ring_state_cue import RingStateCue
from sinthlab_bringup.actions.task_runner import make_runner
from sinthlab_bringup.actions.still_wait import StillWait
from sinthlab_bringup.actions.wait_action import WaitAction
from sinthlab_bringup.actions.quiet_gate import QuietGate, record_state_wait
from sinthlab_bringup.actions.trial_recorder import TrialRecorder
from sinthlab_bringup.helpers.node_utils import get_required_param, get_launch_param, build_node
from sinthlab_bringup.helpers import outcome_tables, tare_store
from sinthlab_bringup.helpers.stiffness_profiles import park_of
from sinthlab_bringup.helpers.experiment_control import ExperimentControl
from sinthlab_bringup.helpers.standard_cues import REWARD_FLASH_SEC, WRONG_CHOICES, outcome_tone

JOINT_CTRL = "lbr_joint_position_command_controller"
CLIK_CTRL = "kuka_clik_controller"
MOVE_ONSET_M = 0.01         # ring_cue.off_at move: the go cue's light goes out once the arm has moved this far [m]
OFF_AT = ("go", "move", "end")


class FreeMoveOrchestratorNode(rclpyNode):
    """The node every task runs on: the arm in admittance -- it goes wherever it is pushed and stays where it
    is let go. In Free Move and the Reach Map a trial is one free-movement SESSION that runs for
    session_sec, or, with session_sec 0, until Stop.

    One node, several tasks, set by the YAML's `experiment`: free_move (in a box around the start);
    move_horizontal / move_vertical / move_rails (the Cued Reaches card: the same admittance on one rail through
    the start, free_move.rail_axis, with one centre-out reach per trial); colour_rule; n_choice; reach_map (Free Move in the frontal
    plane, rewarding long movements or each new best reach per direction: maps how far the monkey reaches);
    move_free (the Cued Reaches card's free variant: one reach per trial, free in 3-D, with jump and bump
    perturbations: actions/free_reach.py); forage (search a felt arena for hidden reward zones, one
    environment per session: actions/forage.py); maze_gen (a generated maze, felt only, one reward at the goal:
    actions/maze_monitor.py, helpers/maze_gen.py); chained_reach (two cued reaches at a right angle, the second
    cue lit at the corner: actions/chain_reach.py, helpers/chain_reach.py).

    REWARD. Free Move: a session that runs its full session_sec (the reward tone with the pulse, at its end). Move Vertical / Horizontal with
    centre_out.enabled: ONE CENTRE-OUT REACH PER TRIAL (actions/centre_out.py) -- the go cue lights
    both ends' quarters (either end) or the cued end's quarter; the first end the arm reaches ends the trial: a goal
    end gives the reward (`reach`), the other end none (`reach_wrong`); then the snatch to park, as
    any trial. No reach within response_timeout_sec ends it too; session_sec does not apply. Restricted
    cued (centre_out.target restricted) closes the other half of the rail, so the arm only moves toward
    the cue; cued end leaves it open. Free Move with long_move.reward
    each_move (actions/long_move.py): every movement of at least long_move.min_m is rewarded as it ends,
    with the reward tone, and the session's end pays nothing.

    [first: move_park, slowly, from wherever the arm is]
    [then, with tare_calibration.enabled: the tare for the whole run. tare_calibration.source saved (the
     default) or saved_or_here: the newest standalone calibration for this start pose and stiffness profile,
     at most max_age_h old (helpers/tare_store.py; the dashboard's Calibrate, with the chair empty); saved
     with none refuses the run before the first move. Otherwise (here, or saved_or_here with none) THE
     PRE-TASK CALIBRATION, before the monkey is there: move_to_start -> CLIK -> hold untouched
     tare_calibration.hold_sec (the reading after settle_sec, if steady, is the tare for the whole run;
     helpers/tare_check.py) -> JOINT -> park; then, with wait_for_resume, the run pauses at park
     ("calibrated") until Resume. A reading that was not steady pauses it too, and Resume redoes it. The
     launch argument tare_calibration_only:=true runs that calibration alone, saves it and ends.]
    move_to_start (JOINT) -> switch to CLIK -> hold + measure the resting force (tare) during the
    quiet window -> go cue (ring GREEN) -> admittance + runaway (speed) monitor
    -> session ended or a reach / choice: with a reward, the reward cue (the 800 Hz tone and the whole ring
       WHITE; the tone starts with the reward's pulse: ExperimentControl.set_reward_tone); a choice not
       paid, the wrong-choice cue (the low tone, the ring dark); the same in every task
       (helpers/standard_cues.py): the arm holds where it is
    -> the snatch: after force_release.snatch_after_sec the arm leaves at once, taking the apple from the
       hand (ring dark as it goes). A missed choice (response_timeout, a Foraging probe's end) too: no
       trial waits for the hand to let go
    -> switch to JOINT -> park (out of reach) -> the next session.

    PARK NOW (the dashboard's emergency button, ExperimentControl ~/park_now): end the trial at once and park at the
    quick retreat's speed, then hold, paused. A park move already under way goes on (it is parking).

    THE ARM LOST (actions/command_watch.py, the whole run): if what the cabinet receives stops following what ROS
    commands (upstream lbr_fri_ros2's command guard latching, which left the arm limp on 2026-12-11; FRI not
    commanding; a controller not active), no park move can help: the trial ends (`arm_lost`) and so does the run
    (phase arm_lost); the dashboard ends the launch at once, FRI closes, and the SmartPad app takes the arm, holds it
    and asks Move to park.

    THE GO CUE'S LIGHT (ring_cue.off_at): go = it goes out with the go tone (the go is light-off plus the
    tone); move = it stays lit through the go tone until the arm has moved MOVE_ONSET_M, so a monkey who
    does not start at once still sees the cue; end = it stays lit until the trial's outcome. Foraging
    always uses go (its ring shows the warm-zone cue during the search).
    """

    def __init__(self) -> None:
        super().__init__("free_move_orchestrator", automatically_declare_parameters_from_overrides=True)
        AudioCue.warmup()
        VisualCue.warmup(self)
        self.experiment = str(get_required_param(self, "experiment"))   # see the class doc
        # The dashboard's Calibrate: measure the tare, save it (helpers/tare_store.py), park, end; no trials.
        self._cal_only = str(get_launch_param(self, "tare_calibration_only", False)).strip().lower() == "true"

        geometry = {k: get_required_param(self, k) for k in CHOICE_GEOMETRY if self.has_parameter(k)}
        problem = choice_geometry_problem(geometry)
        if problem:
            raise ValueError(problem)

        self.trial_count = 0
        self._trial_ending = False
        self._ended = False

        self.move_to_start = MoveToPositionJointSpace(
            self, param_prefix="move_to_start", on_complete=self.on_move_complete)
        self.switch_to_fixture = SwitchControllerAction(
            self, activate=[CLIK_CTRL], deactivate=[JOINT_CTRL],
            on_complete=self.on_switched_to_fixture, name="switch->clik")
        self.admittance = AdmittanceMoveAction(self, param_prefix="free_move")
        self.ring = RingStateCue(self)
        # The quiet window, guarded: moving or pushing the apple in it ends the trial (on_early_touch).
        self.quiet_window = QuietGate(
            self, on_complete=self.on_quiet_window_complete, on_broken=self.on_early_touch,
            on_state_wait=record_state_wait(self))
        # No response: the arm not moved more than quiet_gate.move_m within the trial's time limit after the go
        # cue (_response_limit, set at each go) ends the session. Once it has been moved, the session runs on.
        self.response_timeout = WaitAction(self, duration_sec=1.0, on_complete=self.on_response_timeout,
                                           name="response_timeout")
        self.go_cue = AudioCue(
            self, param_prefix="audio_cue_play", on_complete=None,
            on_finished=lambda secs: self.recorder.mark("cue_audio_end", round(secs, 4)))

        self.control = ExperimentControl(self, self.experiment)
        # A live start / park pose whose move would take the end effector below the floor is refused.
        self.control.add_validator(lambda n, v, c: self.move_park.check_live(n, v, c))
        self.control.on_reload(self._reload_live)
        self.control.on_stop_request(self._stop_now)   # Stop: end the trial, park, hold
        self.control.on_park_now(self._park_now)       # Park now: the same, at once and quickly, then hold paused
        self.control.settle_with(StillWait(self).start)   # the run ends only once the parked arm is still
        self._stopping = False
        self._session_live = False
        self.recorder = TrialRecorder(
            self, experiment=self.experiment,
            extra_header=self.admittance.record_extra_header(), extra_fn=self.admittance.record_extra,
            # A calibration-only launch keeps its folder with the calibrations, and sends no NSP pulse.
            save_dir=str(tare_store.folder(outcome_tables.data_dir())) if self._cal_only else None,
            on_event=None if self._cal_only else self.control.on_event)
        self.control.on_rewards_cancelled(self.recorder.note_rewards_cancelled)   # Stop's cut bursts, per trial
        self.go = GoCue(self, self.recorder, self.quiet_window, self.go_cue, self.on_go_complete)
        # The task's own part of each trial (actions/task_runner.py): what the go cue shows, the monitor that
        # watches the response, how the trial can end, what its sidecar records. One task block per YAML.
        self.task = make_runner(self, self.admittance, self.recorder, self.ring)
        self.control.add_validator(self.task.check_live)
        self.control.set_reward_p_source(self.task.reward_p)   # the live view's end labels (N-Choice), operator only
        # A reward during the response (a long movement): the reward cue for REWARD_FLASH_SEC.
        self.reward_flash = WaitAction(self, duration_sec=REWARD_FLASH_SEC, on_complete=self._end_reward_flash,
                                       name="reward_flash")
        self._set_reward_events()

        self.safety = SafetyStopMonitor(self, param_prefix="free_move_safety", on_trip=self.on_safety_trip)
        # The reward and wrong-choice tones, the same in every task (helpers/standard_cues.py). Only a task with
        # choices has the wrong-choice tone.
        self.reward_cue = AudioCue(self, param_prefix="audio_cue_reward", on_complete=lambda: None)
        self.control.set_reward_tone(self.reward_cue)   # the reward starts it, with its first pulse
        self.wrong_cue = (AudioCue(self, param_prefix="audio_cue_wrong", on_complete=lambda: None)
                          if self.has_parameter("audio_cue_wrong.frequency_hz") else None)
        self.session = WaitAction(          # only used when session_sec > 0
            self, duration_sec=max(float(get_required_param(self, "session_sec")), 1.0),
            on_complete=self.on_session_over, name="session")
        self._session_sec = float(get_required_param(self, "session_sec"))
        # The snatch: the hold after the outcome (force_release.snatch_after_sec), before the arm leaves.
        self.snatch_wait = WaitAction(self, duration_sec=0.5, on_complete=self.on_snatch, name="snatch")
        self._read_trial_end()
        self._read_trial_limits()
        self.move_park = ParkMove(self, on_complete=self.on_park_complete)
        # Before the joint controller is back on: hold where the CLIK left the arm, not the last start move's end.
        self.switch_to_joint = SwitchControllerAction(
            self, activate=[JOINT_CTRL], deactivate=[CLIK_CTRL],
            on_complete=self.on_switched_to_joint, name="switch->joint", before=self.move_park.hold_commanded)
        # Is the arm following what ROS sends? Every command is reported to the watch as it is published.
        self._lost = False
        self.watch = CommandWatch(self, on_lost=self.on_arm_lost)
        self.admittance.report_commands_to(self.watch.expect_ee)
        for move in (self.move_to_start, self.move_park):
            move.report_setpoints_to(self.watch.expect_joints)
        self._calibrating, self._cal_rec = False, None
        self.calibration_wait = WaitAction(self, duration_sec=4.0, on_complete=self.on_calibration_done,
                                           name="tare_calibration")

        # Move speed sliders act at once, from each move's next start (live_params.IMMEDIATE).
        self.control.apply_immediately({
            "move_to_start.speed_scale": self.move_to_start.set_speed_scale,
            "move_to_park.speed_scale": self.move_park.set_speed_scale,
        }, log=self.recorder.note_change)
        # Every move's actual speed (scaled limits, duration) goes into the trial sidecar's `moves`.
        for move in (self.move_to_start, self.move_park):
            move.report_moves_to(self.recorder.note_move)
        self.get_logger().info(f"=== PRE-TRAINING: {self.experiment.replace('_', ' ').upper()} INITIALIZED ===")
        # The run's first move: to park, out of reach, from wherever the arm is; then the trial loop.
        first = self._first_step()
        self.move_park.start_first(lambda: self.control.begin_trial(first), self.control)

    # ------------------------------------------------------------------ the pre-task calibration
    def _calibration_on(self) -> bool:
        return self.has_parameter("tare_calibration.enabled") and bool(
            get_required_param(self, "tare_calibration.enabled"))

    def _first_step(self):
        """After the first move: the calibration (in this run, or alone), or the first trial with a saved
        calibration (helpers/tare_store.py), or the first trial with the quiet-window tare (enabled false).
        tare_calibration.source saved with no usable calibration holds the run before the first move."""
        if self._cal_only:
            self.get_logger().info("Calibration only: measuring the tare at the start pose with the chair empty, "
                                   "then saving it and parking. No trials.")
            return self._start_calibration
        if not self._calibration_on():
            self.recorder.add_to_experiment_start(tare_calibration={"source": "off"})
            return self._next_trial
        source = tare_store.source_of(get_required_param(self, "tare_calibration.source"))
        if source == "here":
            return self._start_calibration
        rec, why = tare_store.choose(
            tare_store.load_all(outcome_tables.data_dir()),
            list(get_required_param(self, "move_to_start.target_joint_position")),
            str(get_required_param(self, "smartpad.stiffness_profile")),
            float(get_required_param(self, "tare_calibration.max_age_h")),
            tool=(self.control.smartpad().snapshot().get("settings") or {}).get("tool"))
        if rec is not None:
            self.admittance.use_calibration(rec["tare_n"], rec["rest_offset_mm"])
            self._cal_rec = {"ok": True, **tare_store.used(rec)}
            self.recorder.add_to_experiment_start(tare_calibration=self._cal_rec)
            self.get_logger().info(
                f"Tare: the saved calibration {rec['id']} ({tare_store.age_text(self._cal_rec['age_min'] * 60)} old, "
                f"measured by {rec.get('experiment')}): tare {rec['tare_n']} N, resting sag {rec['rest_offset_mm']} mm.")
            return self._next_trial
        if source == "saved_or_here":
            self.get_logger().warn(f"Tare: {why}; calibrating in this run instead. Keep clear of the apple.")
            return self._start_calibration
        self.control.hold(f"{why}. Calibrate first: Stop, then press Calibrate in the dashboard's top bar with the "
                          f"chair empty (or set tare_calibration.source to saved_or_here)")
        return self._next_trial

    def _start_calibration(self):
        """At park, before the first trial (or on Resume after one that failed): to the start pose, to hold
        there untouched while the force reading is measured. No trial: nothing is recorded."""
        self._stopping = False
        self._calibrating, self._cal_rec = True, None
        self.control.on_event("tare_calibration")
        self.get_logger().info("Pre-task calibration: moving to the start pose to measure the force reading at "
                               "rest. Keep clear of the apple.")
        self.ring.show("off")
        self.move_to_start.start()

    def _calibration_hold(self):
        self.admittance.start(calibrate=True)
        self.calibration_wait.set_duration(max(0.5, float(get_required_param(self, "tare_calibration.hold_sec"))))
        self.calibration_wait.start()

    def on_calibration_done(self):
        if self._stopping:
            return
        self._cal_rec = self.admittance.finish_calibration(
            float(get_required_param(self, "tare_calibration.settle_sec")),
            float(get_required_param(self, "tare_calibration.steady_n")))
        self.admittance.stop()
        r = self._cal_rec
        if r["ok"]:
            self.get_logger().info(f"Pre-task calibration done: tare {r['tare_n']} N (steady within "
                                   f"{r['spread_n']:g} N), resting sag {r['rest_offset_mm']} mm. Parking.")
        else:
            self.get_logger().error(f"Pre-task calibration not usable: {r['why']} Parking.")
        self.switch_to_joint.start()

    def _calibration_parked(self):
        """Back at park after the calibration (or after Stop / Pause during it)."""
        self._calibrating = False
        self._stopping = False
        r = self._cal_rec
        if r is None:                                  # cut short: Resume redoes it
            self.control.begin_trial(self._start_calibration)
            return
        if not r["ok"]:
            self.control.pause_at_park("calibration_failed",
                                       f"Calibration failed ({r['why']}) Keep clear of the apple and press Resume "
                                       "to try again.")
            self.control.begin_trial(self._start_calibration)
            return
        if self._cal_only:
            self._save_standalone(r)
            return
        self.recorder.add_to_experiment_start(tare_calibration={"source": "this_run", **r})
        if bool(get_required_param(self, "tare_calibration.wait_for_resume")):
            self.control.pause_at_park("calibrated", "Calibrated. Holding at park: bring the monkey in, then press "
                                       "Resume to start the first trial.")
        self.control.begin_trial(self._next_trial)

    def _save_standalone(self, r: dict):
        """Calibration only, back at park: save the calibration (helpers/tare_store.py) and end the run. Not
        saved if the cabinet does not report the task's stiffness profile: the resting sag depends on it."""
        profile = str(get_required_param(self, "smartpad.stiffness_profile"))
        link = self.control.smartpad()
        problem = link.stiffness_problem(SMARTPAD_PROFILES[profile]) if profile in SMARTPAD_PROFILES else (
            f"unknown stiffness profile {profile}")
        if problem:
            self.control.end_run("tare_not_saved", problem,
                                 f"Calibration NOT saved: {problem} (this task needs {profile}). Restart the SmartPad "
                                 "app with this task selected on the dashboard, then Calibrate again.", settle=True)
            return
        start = list(get_required_param(self, "move_to_start.target_joint_position"))
        rec = tare_store.make_record(
            r, experiment=self.experiment, start_pose_deg=start, stiffness_profile=profile,
            park=park_of(get_required_param(self, "move_to_park.target_joint_position")),
            smartpad=link.snapshot().get("settings"),
            settings={k: float(get_required_param(self, f"tare_calibration.{k}"))
                      for k in ("hold_sec", "settle_sec", "steady_n")} | {
                "tare_max_n": float(get_required_param(self, "free_move.tare_max_n"))},
            start_id=str(get_launch_param(self, "start_id", "")) or None)
        try:
            path = tare_store.save(rec, self.recorder.run_dir)
        except OSError as exc:
            self.control.end_run("tare_not_saved", str(exc), f"Calibration NOT saved: {exc}.", settle=True)
            return
        self.control.end_run("tare_saved", path.parent.name,
                             f"Calibration saved: tare {rec['tare_n']} N (steady within {rec['spread_n']:g} N), resting "
                             f"sag {rec['rest_offset_mm']} mm, under {profile} -> {path}. Every run at this start pose "
                             "and profile uses it from now on.", settle=True)

    def _read_trial_end(self):
        """The live settings of the go cue's light, of the hold before the snatch and of the time-out after a
        wrong choice (read at the trial boundary, so a change applies from the next trial)."""
        def get(name, default):
            return get_required_param(self, name) if self.has_parameter(name) else default
        off_at = str(get("ring_cue.off_at", "go")).strip().lower()
        self._off_at = off_at if off_at in OFF_AT else "go"
        self._snatch_sec = max(0.0, float(get("force_release.snatch_after_sec", 0.5)))
        self._wrong_timeout = max(0.0, float(get("wrong_timeout_sec", 0.0)))

    def _read_trial_limits(self):
        """Live settings used during a trial (at the go, a time-out, an early touch), read at the trial boundary
        like every live setting: the node's parameter store takes a change at once, so reading it there would
        apply the change to the trial under way although the log says "from trial N+1" (review B8)."""
        self._response_timeout_sec = float(get_required_param(self, "response_timeout_sec"))
        self._quiet_move_m = float(get_required_param(self, "quiet_gate.move_m"))
        self._penalty_sec = float(get_required_param(self, "quiet_gate.penalty_sec"))

    def _keep_lit(self) -> bool:
        """The go cue's light stays on through the go tone (ring_cue.off_at move or end)."""
        return self._off_at != "go" and self.ring.enabled()

    def start_trial(self):
        self.ring.show("off")
        self.move_to_start.start()

    def on_move_complete(self):
        if self._lost:
            return
        if not self._calibrating:
            self.recorder.mark("at_start")
        self.switch_to_fixture.start()

    def on_switched_to_fixture(self):
        if self._lost:
            return
        if self._stopping:                 # Stop came during the switch: straight back
            self.switch_to_joint.start()
            return
        if self._calibrating:
            self._calibration_hold()
            return
        # Hold still and measure the resting force while the quiet window runs; the arm only
        # starts following the hand at the go cue (the tare is the mean over the window so far, up to free_move.tare_sec).
        self.recorder.mark("fixture_active")
        self.admittance.start()
        self.quiet_window.start()

    def on_quiet_window_complete(self):
        if not self._smartpad_ok():        # checked before the go cue: no "go" for an arm that will not move
            return
        # The task draws this trial (its marks and sidecar fields) and says what the go cue shows.
        go = self.task.prepare(self.trial_count)
        self.go.start(lambda label: self.ring.show(go.state, go.quarters, label=label, accent=go.accent),
                      visual_enabled=self.ring.enabled(), preview_sec=go.preview_sec,
                      keep_lit=self._keep_lit() if go.keep_lit else False)

    def _choice_on(self) -> bool:
        """One choice per trial (every task but Free Move and the Reach Map), rather than a free session."""
        return self.task.choice

    def _response_limit(self) -> float:
        """The trial's time limit: the task's own (a Foraging probe's length, Foraging's search limit), else
        response_timeout_sec."""
        limit = self.task.response_limit()
        return self._response_timeout_sec if limit is None else limit

    def _set_reward_events(self):
        """The task's reward events: a reach, a choice, the maze's goal, a zone (sequenced), a long movement; else
        a session that runs its full session_sec."""
        tokens, sequence = self.task.reward_events()
        self.control.set_reward_events(tokens, sequence=sequence)

    def _on_task(self, token: str, arg=None, *, quarters=None):
        """What the task's monitor reports after the go. An outcome ends the trial; anything else (a wrong end
        under can correct, Chained Reaches' corner, a long movement) is marked, lights `quarters` if given, and
        shows the reward cue for REWARD_FLASH_SEC if it paid (the pulse, and its tone, went with the mark)."""
        if token in self.task.outcomes:
            self._end_trial(token, arg)
            return
        if self._trial_ending:
            return
        self.recorder.mark(token, arg)
        if quarters is not None:
            self.ring.show("go", quarters)
        if self.control.pays(token):
            self.ring.reward()
            self.reward_flash.start()

    def _end_reward_flash(self):
        if self._session_live and self.ring.state() == "reward":
            self.ring.show("off")

    def on_go_complete(self):
        if self._stopping:
            return
        self.recorder.mark("armed")
        self.admittance.enable_motion()
        tare = self.admittance.tare_record()
        if self._cal_rec is not None and self._cal_rec.get("ok"):
            tare["calibration"] = self._cal_rec
        self.recorder.annotate(tare=tare)
        self._note_spring()
        if self._off_at == "move" and self._keep_lit() and self.task.cue_off_at_move():
            self.admittance.notify_moved(MOVE_ONSET_M, self._cue_out)
        self.safety.start()
        self.response_timeout.set_duration(self._response_limit())    # per trial: a probe has its own length
        self.response_timeout.start()
        self._session_live = True
        if not self._choice_on() and self._session_sec > 0:
            self.session.start()
        line = self.task.start(self._on_task)
        if line is None:
            line = (f"Free move: the arm follows the hand for {self._session_sec:.0f} s." if self._session_sec > 0
                    else "Free move: the arm follows the hand until Stop.")
        self.get_logger().info(line)

    def _cue_out(self):
        """ring_cue.off_at move: he has started (the arm moved MOVE_ONSET_M): the go cue's light goes out, unless
        the task shows its own cue by now (Chained Reaches' second leg)."""
        if self._session_live and not self._trial_ending and not self.task.holds_ring():
            self.ring.show("off")
            self.recorder.mark("cue_off", MOVE_ONSET_M)

    def _smartpad_ok(self) -> bool:
        """Check the task's six-axis stiffness diagonal before opening the response window."""
        need = float(get_required_param(self, GUARD_PARAM))
        name, problem = guard_requirement(self.experiment, need)   # the dashboard checks the same
        if name is None:
            return True
        problem = problem or self.control.smartpad().stiffness_problem(SMARTPAD_PROFILES[name])
        if problem is None:
            return True
        self.get_logger().error(f"Cannot start trial: {problem}. Check the cabinet report and select {name}.")
        self.control.hold(problem)
        self._end_trial("smartpad_mismatch")
        return False

    def on_session_over(self):
        self._end_trial("session_end")

    def on_response_timeout(self):
        """The trial's time limit after the go cue (_response_limit). A task with one choice per trial: no
        response by then ends it (`response_timeout`), or, for a Foraging probe, the probe is over (`probe_end`).
        A free session: if the arm has not been moved more than quiet_gate.move_m, end it without the end cue and
        park; if it has, nothing happens."""
        if self._trial_ending or self._stopping:
            return
        instead = self.task.timeout_outcome()
        if instead is not None:
            self.get_logger().info(f"{instead}: the trial's {self.response_timeout.duration_sec():g} s are up.")
            self._end_trial(instead)
            return
        if self._choice_on():
            self.get_logger().warn(f"NO REACH within {self.response_timeout.duration_sec():g} s: the arm holds, then parks.")
            self._end_trial("response_timeout")
            return
        moved = self.admittance.max_excursion_m()
        if moved > self._quiet_move_m:
            return
        self.get_logger().warn(
            f"NO RESPONSE within {self.response_timeout.duration_sec():g} s (arm moved "
            f"{moved * 100:.1f} cm): parking.")
        self._end_trial("response_timeout")

    def on_early_touch(self, why: str):
        """The apple was moved or pushed during the quiet window (actions/quiet_gate.py): end the trial
        without reward, park, and add the penalty wait before the next trial."""
        self.go.cancel()
        self.get_logger().warn(f"EARLY TOUCH ({why}): no reward, parking, then a penalty wait.")
        self.move_park.penalize(self._penalty_sec)
        self._end_trial("early_touch")
        self.go.warn_early_touch()         # after _end_trial darkens the ring, so the flashes are not cut short

    def on_safety_trip(self, reason: str):
        self._end_trial("safety")

    def _end_trial(self, reason: str, arg=None):
        if self._trial_ending:
            return
        self._trial_ending = True
        self._session_live = False
        self._trial_over(reason if reason != "safety" else "safety_trip", arg)
        if reason in self.task.outcomes or reason == "response_timeout":   # how far it got (maze_result, ...)
            result = self.task.result(reason)
            if result:
                self.recorder.annotate(**result)
        self.task.stop()
        self.session.stop()
        self.response_timeout.stop()
        self.safety.stop()
        self.admittance.stop()          # holds where it is
        # The reward cue, the same in every task: the whole ring white with a reward that is given, until the
        # arm leaves. No reward (a wrong reach, an unpaid choice, a time-out): the ring goes dark.
        if self.control.pays(reason) or self.task.reward_shown(reason):     # Foraging: the last zone's
            self.ring.reward()
        else:
            self.ring.show("off")
        if reason in ("safety", "early_touch", "smartpad_mismatch") or (
                reason == "response_timeout" and not self._choice_on()):
            if reason == "safety":
                self.get_logger().error("SAFETY ABORT: parking immediately.")
            self.switch_to_joint.start()
            return
        # The wrong-choice tone for a choice not paid. The reward tone went with the reward's pulse, in the
        # outcome's mark above (ExperimentControl.set_reward_tone), a paid session end's included.
        self._play_outcome_tone(reason)
        # A completed session, a reach or a choice, right or wrong (Zach, 2026-12-07: a right and a wrong outcome
        # differ only in the reward and the tones): the arm holds where it is for snatch_after_sec, then parks,
        # taking the apple from the hand (the snatch). A wrong choice then waits wrong_timeout_sec at park.
        if reason in WRONG_CHOICES and self._wrong_timeout > 0:
            self.move_park.penalize(self._wrong_timeout)
            self.get_logger().info(f"Wrong choice: no reward; {self._wrong_timeout:g} s at park after the snatch.")
        self.get_logger().info(f"The arm holds {self._snatch_sec:g} s, then parks (snatch).")
        self.recorder.mark("snatch_wait", self._snatch_sec)
        self.snatch_wait.set_duration(max(0.02, self._snatch_sec))
        self.snatch_wait.start()

    def _play_outcome_tone(self, reason: str):
        """The wrong-choice tone for a choice not paid (reach_wrong, choice_unrewarded; helpers/standard_cues.py),
        else none. The reward tone is not played here: the reward starts it with its first pulse, in the outcome's
        mark (ExperimentControl.set_reward_tone), so the tone and the valve start together."""
        if outcome_tone(reason, self.control.pays(reason)) == "wrong" and self.wrong_cue is not None:
            self.wrong_cue.start()

    def on_snatch(self):
        """The snatch: the outcome cue has had its time: leave now, at the quick retreat's speed,
        whether or not the hand still holds the apple."""
        if self._stopping:
            return
        self.recorder.mark("snatch")
        self.ring.show("off")
        self.move_park.retreat()
        self.switch_to_joint.start()

    def on_switched_to_joint(self):
        if self._lost:
            return
        self.move_park.start()

    def on_park_complete(self):
        if self._lost:
            return
        if self._calibrating:
            self._calibration_parked()
            return
        self.get_logger().info(f"--- {'TRIAL' if self._choice_on() else 'SESSION'} {self.trial_count} COMPLETE ---")
        self._mark_end()                # normally sent already, at the outcome
        self.recorder.stop_and_save()
        self.control.begin_trial(self._next_trial)   # holds at park instead once stopped

    def _next_trial(self):
        """The trial starts at park: its file opens and trial_start goes to the NSP as the wait before the
        move to the start pose begins (move_to_park.hold_sec, plus any early-touch penalty wait)."""
        self._stopping = False
        self._trial_ending = False
        self._ended = False
        self.trial_count += 1
        self.recorder.start(trial_index=self.trial_count)
        self.recorder.mark("trial_start", self.trial_count)
        self.get_logger().info(f"--- STARTING {'TRIAL' if self._choice_on() else 'SESSION'} {self.trial_count} ---")
        self.move_park.wait_then(self.start_trial)    # wait move_to_park.hold_sec at park, then move to start

    def _trial_over(self, why: str, arg=None):
        """The trial's outcome -- success or failure: log it and send trial_end (NSP sync), once a trial.
        The park move that follows is still in the trial's file."""
        self.go.cancel()
        self.recorder.mark(why, arg)
        self._note_spring()
        self._mark_end()

    def _note_spring(self):
        """The elastic's settings and centre in the sidecar, when it is on (AdmittanceMoveAction.spring_record): at
        the go, and again at the outcome, after any jump moved its centre."""
        spring = self.admittance.spring_record()
        if spring:
            self.recorder.annotate(spring=spring)

    def _mark_end(self):
        if not self._ended:
            self._ended = True
            self.recorder.mark("trial_end", self.trial_count)

    def _park_now(self):
        """Park now (the dashboard's emergency button; helpers/experiment_control.py, PARK NOW): end the trial at once,
        as Stop does, and park at the quick retreat's speed (move_to_park.early_touch_speed_scale); the run then holds
        there, paused. A park move already under way goes on: it is parking. If the arm does not follow, the command
        watch ends the run (on_arm_lost)."""
        if self._lost:
            return
        self.recorder.mark("park_now")
        if self.move_park.active():
            return
        # Stop or Pause already under way, park not started yet (switching back to joint, or mid-switch to the CLIK
        # and about to turn back): its park move is the quick retreat.
        if self.switch_to_joint.active() or (self._stopping and self.switch_to_fixture.active()):
            self.move_park.retreat()
            return
        self._stop_now(quick=True)

    def on_arm_lost(self, why: str):
        """The arm is not following ROS's commands (actions/command_watch.py): nothing ROS sends reaches it, so no
        park move can help. Stop everything, end the trial (`arm_lost`) and the run (phase arm_lost): the dashboard
        ends the launch at once, FRI closes, and the SmartPad app takes the arm, holds it and asks Move to park."""
        if self._lost:
            return
        self._lost = True
        self._stopping = self._trial_ending = True
        self._session_live = False
        for action in (self.quiet_window, self.task, self.session, self.response_timeout, self.safety, self.admittance,
                       self.snatch_wait, self.calibration_wait, self.reward_flash):
            action.stop()
        self.go.cancel()
        self.move_to_start.cancel()
        self.move_park.cancel()
        self.move_park.cancel_hold()
        self.ring.show("off")
        self.recorder.mark("arm_lost", why)
        self._mark_end()
        self.recorder.stop_and_save()
        self.control.end_run(
            "arm_lost", why,
            f"ARM LOST: {why}. ROS cannot move the arm, so the run ends now: the launch stops, FRI closes and the "
            "SmartPad app takes the arm and holds it. Clear the space around the arm, then choose Move to park on the "
            "SmartPad. Check the lbr log for 'Velocity not in limits' (the command guard; README, Building the Stack, step 4).")

    def _stop_now(self, quick: bool = False):
        """Stop (the dashboard's Stop, or ~/stop): end the trial at once and park -- no cue, no snatch
        hold. No further trial starts, so the arm then holds at park and the launch can end. quick (Park now): the
        trial's park move, started here or after the switch back to the joint controller, is the quick retreat (not
        the pre-task calibration's: the chair is empty then)."""
        if self._lost:
            return
        if self._stopping:
            return
        if self._calibrating:                      # the pre-task calibration: no trial to end; back to park
            if self._cal_rec is not None:          # measured already, on its way to park: let it finish
                return
            self._stopping = True
            self.calibration_wait.stop()
            self.admittance.stop()
            if self.move_to_start.active():
                self.move_to_start.cancel()
                self.move_park.start()
            elif not (self.switch_to_fixture.active() or self.switch_to_joint.active() or self.move_park.active()):
                self.switch_to_joint.start()
            return
        if self.move_park.cancel_hold():          # at park, waiting for the next trial: end it there, hold
            self._trial_over(self.control.stop_token())
            self.recorder.stop_and_save()
            self.control.begin_trial(self._next_trial)
            return
        if self.move_park.active() or self.switch_to_joint.active():
            return                                # already on the way to park
        self._stopping = True
        self._trial_over(self.control.stop_token())
        self._trial_ending = True
        self._session_live = False
        self.quiet_window.stop()
        self.task.stop()
        self.session.stop()
        self.response_timeout.stop()
        self.safety.stop()
        self.admittance.stop()
        self.snatch_wait.stop()
        self.ring.show("off")
        if quick:
            self.move_park.retreat()
        if self.move_to_start.active():           # still on the joint controller
            self.move_to_start.cancel()
            self.recorder.mark("recover_start")
            self.move_park.start()
        elif not self.switch_to_fixture.active():  # on the CLIK: back to joint, then park
            self.switch_to_joint.start()
        # (mid-switch to the CLIK, on_switched_to_fixture turns back)

    def _reload_live(self):
        for cue in (self.go_cue, self.reward_cue, self.wrong_cue):
            if cue is not None:
                cue.reload()
        self._read_trial_end()
        self._read_trial_limits()
        self.ring.reload()
        self.quiet_window.set_duration(float(get_required_param(self, "quiet_window_sec")))
        self.quiet_window.reload()
        self.move_to_start.reload()
        self.move_park.reload()
        self._session_sec = float(get_required_param(self, "session_sec"))
        self.session.set_duration(max(self._session_sec, 1.0))
        self.response_timeout.set_duration(self._response_limit())
        self.admittance.reload()
        self.task.reload()
        self._set_reward_events()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = build_node(FreeMoveOrchestratorNode)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if rclpy.ok():
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

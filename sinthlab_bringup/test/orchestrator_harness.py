"""The real Free Move orchestrator, run on a Mac: no ROS, no robot, a simulated clock.

What is real: FreeMoveOrchestratorNode itself, built from a task's YAML; every task monitor (centre_out, n_choice,
free_reach, forage, maze, chain, long_move, haptic); the admittance (AdmittanceMoveAction, its per-tick maths
included); the quiet window (QuietGate); the go cue (GoCue); the ring (RingStateCue); the reward and Stop / Pause
logic (ExperimentControl); WaitAction.

What is simulated:
- ROS: a node with the YAML's parameters, timers and subscriptions on a simulated clock, run event by event
  (Sim.run), so a run is deterministic and takes a fraction of its simulated time.
- The arm: a point that follows the admittance's commanded position (first-order lag ARM_TAU_SEC) while the
  CLIK controller is active, and jumps to the start or park pose when a joint move ends. Its forward kinematics
  are a translation: the first three joint angles, in radians from the start pose, are the offset in metres.
- The hand: Sim.hand, a function of the run returning where the hand pulls the apple to (an offset from the
  start [m]), or None to let go. A spring (HAND_K) capped at HAND_MAX_N: it pushes until it gets there.
- The hardware: joint moves, controller switches, the safety monitor (tripped by Run.trip), the tones, the cue
  ring, the reward pulses and the trial recorder are stand-ins that log what was asked of them.

Run.record() gives what the run did: per trial its events, sidecar annotations, rewards and trials.csv row; the
park moves; the ring and tones; the reward pulses; the end state. test_orchestrator_scenarios.py compares that
with reference files in test/golden/orchestrator/.
"""
from __future__ import annotations

import heapq
import importlib.util
import math
import random
import sys
import time as _real_time
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np

import experiments as ex
from params import ExperimentParams
from sinthlab_bringup.actions import (admittance_move, chain_reach, command_watch, forage as forage_action, free_reach,
                                      go_cue, haptic_guidance, long_move, maze_monitor, n_choice, quiet_gate,
                                      ring_state_cue, still_wait)
from sinthlab_bringup.helpers import (end_effector, experiment_control, forage as forage_helper, maze_gen,
                                      outcome_tables)

ROOT = Path(__file__).resolve().parents[2]

STEP_SEC = 0.005            # the robot state's period (200 Hz)
ARM_TAU_SEC = 0.02          # the arm follows the commanded position with this lag
MOVE_SEC = 1.0              # a joint move to the start or to park
SWITCH_SEC = 0.05           # a controller switch
HAND_K = 400.0              # the hand's spring [N/m]
HAND_MAX_N = 12.0           # ...and its strongest pull [N]
START_XYZ = np.array([0.60, 0.0, 1.25])           # the start pose's flange position [m, base frame]
TOOL_R = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])   # tool axis toward the monkey (+x)
HARDWARE = ("move_to_position_joint_space", "park_move", "switch_controller", "safety_stop_monitor", "audio_cue",
            "visual_cue", "trial_recorder")
TIMED = (admittance_move, chain_reach, command_watch, forage_action, free_reach, go_cue, haptic_guidance, long_move,
         maze_monitor, n_choice, quiet_gate, ring_state_cue, still_wait, experiment_control)


# ---------------------------------------------------------------- the clock and ROS
class Sim:
    """The simulated clock, its timers, the arm and the hand."""

    def __init__(self, params: dict):
        self.t = 0.0
        self._queue: list = []
        self._seq = 0
        self.params = params
        self.subs: list = []                 # (topic, callback)
        self.log: list = []                  # (t, level, message)
        self.cues: list = []                 # (t, what, detail): ring states and tones
        self.pulses: list = []               # (t, output, ms, label)
        self.calls: list = []                # (t, what, arg): the joint moves, switches and safety monitor
        self.controller = "joint"
        self.q0 = np.radians(np.asarray(params["move_to_start.target_joint_position"], dtype=float))
        self.arm = self.fk_xyz(np.radians(np.asarray(params["move_to_park.target_joint_position"], dtype=float)))
        self.target = None                   # the CLIK's commanded position
        self.hand = None                     # callable(run) -> goal offset from the start [m] or None
        # The limp arm (lbr's command guard latched): no spring, so the arm goes where the hand takes it, whatever ROS
        # commands, and the cabinet reports the measured pose as commanded (actions/command_watch.py).
        self.limp = False
        self.run = None
        self.current_timer = None
        self._stamp = 0
        self.every(STEP_SEC, self._robot_state)

    # -- the kinematics
    def fk_xyz(self, q) -> np.ndarray:
        return START_XYZ + (np.asarray(q, dtype=float)[:3] - self.q0[:3])

    def fk(self, q) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3] = TOOL_R
        T[:3, 3] = self.fk_xyz(q)
        return T

    def q_of(self, xyz) -> np.ndarray:
        q = self.q0.copy()
        q[:3] = self.q0[:3] + (np.asarray(xyz, dtype=float) - START_XYZ)
        return q

    # -- timers
    def at(self, delay: float, fn, timer=None):
        self._seq += 1
        due = round(self.t + max(0.0, delay), 9)
        if delay > 0 and due <= self.t:     # never at "now" for a positive delay (rounding): a timer that re-arms for
            due = round(self.t + 1e-9, 9)   # what is left would otherwise fire forever without the clock moving
        heapq.heappush(self._queue, (due, self._seq, fn, timer))

    def every(self, period: float, fn) -> "FakeTimer":
        timer = FakeTimer(self, period, fn)
        self.at(period, timer._fire, timer)
        return timer

    def run_until(self, done, limit: float) -> bool:
        """Fire timers in time order until done() or `limit` simulated seconds from now. True if done."""
        end = self.t + limit
        while self._queue and self._queue[0][0] <= end:
            due, _, fn, timer = heapq.heappop(self._queue)
            if timer is not None and timer.cancelled:
                continue
            self.t = due
            self.current_timer = timer
            fn()
            self.current_timer = None
            if done():
                return True
        self.t = max(self.t, end)
        return bool(done())

    def run_for(self, sec: float) -> None:
        self.run_until(lambda: False, sec)

    # -- the arm and the hand
    def _robot_state(self):
        if self.limp:                        # no spring: the arm goes where the hand takes it
            goal = self.hand(self.run) if self.hand is not None else None
            if goal is not None:
                self.arm = self.arm + (1.0 - math.exp(-STEP_SEC / ARM_TAU_SEC)) * (
                    START_XYZ + np.asarray(goal, dtype=float) - self.arm)
        else:
            if self.controller == "clik" and self.target is not None:
                self.arm = self.arm + (1.0 - math.exp(-STEP_SEC / ARM_TAU_SEC)) * (self.target - self.arm)
            goal = self.hand(self.run) if self.hand is not None else None   # after the move: some hands read it
        force = np.zeros(3)
        if goal is not None:
            pull = HAND_K * (START_XYZ + np.asarray(goal, dtype=float) - self.arm)
            n = float(np.linalg.norm(pull))
            force = pull * (HAND_MAX_N / n) if n > HAND_MAX_N else pull
        self._stamp += 1
        q = self.q_of(self.arm)
        msg = SimpleNamespace(measured_joint_position=list(q), commanded_joint_position=list(q),
                              external_torque=list(force) + [0.0] * 4, time_stamp_sec=self._stamp // 1000,
                              time_stamp_nano_sec=(self._stamp % 1000) * 1_000_000)
        for _, cb in list(self.subs):
            cb(msg)

    def haptic(self, pct) -> None:
        """The haptic motor, logged as it starts and stops (its strength follows the admittance tick by tick)."""
        on = float(pct) > 0.0
        if on != getattr(self, "_haptic", False):
            self._haptic = on
            self.cues.append((round(self.t, 3), "haptic", "on" if on else "off"))

    def offset(self) -> np.ndarray:
        """The arm from the start pose [m]."""
        return self.arm - START_XYZ


class FakeTimer:
    def __init__(self, sim: Sim, period: float, fn):
        self.sim, self.period, self.fn, self.cancelled = sim, float(period), fn, False

    def _fire(self):
        self.sim.at(self.period, self._fire, self)      # rclpy timers are periodic
        self.fn()

    def cancel(self):
        self.cancelled = True


class _Clock:
    def __init__(self, sim):
        self.sim = sim

    def now(self):
        ns = int(round(self.sim.t * 1e9))
        return SimpleNamespace(nanoseconds=ns, to_msg=lambda: SimpleNamespace(sec=ns // 10**9, nanosec=ns % 10**9))


class _Logger:
    def __init__(self, sim):
        self.sim = sim

    def _log(self, level, msg):
        self.sim.log.append((round(self.sim.t, 3), level, str(msg)))

    def info(self, msg, *a, **k):
        self._log("info", msg)

    def warn(self, msg, *a, **k):
        self._log("warn", msg)

    warning = warn

    def error(self, msg, *a, **k):
        self._log("error", msg)

    def fatal(self, msg, *a, **k):
        self._log("fatal", msg)

    def debug(self, msg, *a, **k):
        pass


class FakeNode:
    """rclpy's Node, as much of it as the orchestrator uses. SIM is the run being built."""
    SIM: Sim = None

    def __init__(self, name="node", **kwargs):
        self._sim = FakeNode.SIM
        self._parameters = {n: SimpleNamespace(name=n, value=v) for n, v in self._sim.params.items()}
        self._param_callbacks = []
        self._services = {}
        self._logger = _Logger(self._sim)

    def has_parameter(self, name):
        return name in self._parameters

    def get_parameter(self, name):
        return self._parameters[name]

    def set_parameters(self, params):
        results = []
        for cb in self._param_callbacks:
            r = cb(params)
            if not r.successful:
                return [r]
        for p in params:
            self._parameters[p.name] = SimpleNamespace(name=p.name, value=p.value)
            results.append(SimpleNamespace(successful=True, reason=""))
        return results

    def add_on_set_parameters_callback(self, cb):
        self._param_callbacks.append(cb)

    def get_logger(self):
        return self._logger

    def get_clock(self):
        return _Clock(self._sim)

    def get_namespace(self):
        return "/"

    def get_fully_qualified_name(self):
        return "/free_move_orchestrator"

    def create_timer(self, period, cb):
        return self._sim.every(period, cb)

    def destroy_timer(self, timer):
        if timer is not None:
            timer.cancel()

    def create_subscription(self, msg_type, topic, cb, qos):
        self._sim.subs.append((topic, cb))
        return SimpleNamespace(topic=topic, cb=cb)

    def destroy_subscription(self, sub):
        self._sim.subs.remove((sub.topic, sub.cb))

    def create_publisher(self, msg_type, topic, qos):
        sim = self._sim

        class Publisher:
            def publish(self, msg):
                if topic.endswith("target_frame"):                 # the CLIK's target: the arm follows it
                    p = msg.pose.position
                    sim.target = np.array([p.x, p.y, p.z])
                else:
                    self.last = msg
        pub = Publisher()
        if topic.endswith("experiment_status"):
            sim.status_pub = pub
        return pub

    def create_service(self, srv_type, name, cb):
        self._services[name] = cb

    def call(self, name):
        """Call one of the node's Trigger services (~/stop, ~/pause, ~/resume)."""
        return self._services[name](None, SimpleNamespace(success=False, message=""))


class FakeTime:
    """The `time` module for the code under test: monotonic() and time() are the simulated clock."""

    def __init__(self, sim):
        self._sim = sim

    def monotonic(self):
        return self._sim.t

    def time(self):
        return self._sim.t

    perf_counter = monotonic

    def sleep(self, sec):
        raise AssertionError("time.sleep in code run by the orchestrator harness")

    def __getattr__(self, name):
        return getattr(_real_time, name)


class FakeThreading:
    """experiment_control's threading: its burst and sequenced-reward timers run on the simulated clock."""

    def __init__(self, sim):
        import threading
        self._sim = sim
        self.Lock = threading.Lock

        class Timer:
            def __init__(self, wait, fn, args=()):
                self.wait, self.fn, self.args, self.cancelled, self.daemon = float(wait), fn, args, False, True

            def start(timer):
                sim.at(timer.wait, lambda: timer.fn(*timer.args), timer)

            def cancel(timer):
                timer.cancelled = True
        self.Timer = Timer

    def current_thread(self):
        return self._sim.current_timer


# ---------------------------------------------------------------- the robot model, the hand force
def fake_optas(sim):
    class RobotModel:
        def __init__(self, urdf_string=""):
            pass

        def get_link_transform_function(self, link=None, base_link=None, numpy_output=True):
            return sim.fk

        def get_global_link_transform_function(self, link=None, numpy_output=True):
            return sim.fk
    return SimpleNamespace(RobotModel=RobotModel)


class FakeHandForce:
    """The hand's force on the apple: the simulated robot state carries it in its first three joint torques."""

    def __init__(self, robot_description="", ee_link="", jacobian_damping=0.0):
        pass

    def measure(self, tau_ext, q):
        f = np.asarray(tau_ext, dtype=float)[:3]
        return f.copy() if np.all(np.isfinite(f)) else None

    force = measure


class FakeStartGrid:
    """The posture checks need the real robot model: every rail, ray, box and maze area is taken as safe."""

    def __init__(self, *a, **k):
        pass

    def rail_problem(self, *a, **k):
        return None

    box_problem = directed_rail_problem = rail_problem


class FakePose:
    def __init__(self):
        self.header = SimpleNamespace(frame_id="", stamp=None)
        self.pose = SimpleNamespace(position=SimpleNamespace(x=0.0, y=0.0, z=0.0),
                                    orientation=SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0))


class FakeSmartPad:
    """The SmartPad app's report: the task's own stiffness profile, so every check passes."""
    _instance = None

    @classmethod
    def get(cls, log=None):
        if cls._instance is None:
            cls._instance = cls()
        return cls._instance

    def snapshot(self):
        return {"settings": {}}

    def stiffness_problem(self, expected):
        return None

    def report_age(self):
        return 0.0


# ---------------------------------------------------------------- the hardware stand-ins
def hardware(sim):
    """Modules standing in for the hardware actions, logging what the orchestrator asks of them."""

    def call(what, arg=None):
        sim.calls.append((round(sim.t, 3), what, arg))

    class MoveToPositionJointSpace:
        def __init__(self, node, *, param_prefix="move_to_start", on_complete=None, **kw):
            self._node, self._prefix, self._on_complete, self._timer = node, param_prefix, on_complete, None
            self._setpoints = None

        def report_setpoints_to(self, fn):
            self._setpoints = fn

        def hold_commanded(self):
            """Before the switch back to the joint controller: the arm's commanded pose as its first command."""
            sim.primed = getattr(sim, "primed", 0) + 1
            if self._setpoints is not None:
                self._setpoints(sim.q_of(sim.arm))
            return True

        def _target_q(self):
            return np.radians(np.asarray(self._node.get_parameter(f"{self._prefix}.target_joint_position").value,
                                         dtype=float))

        def start(self):
            call(self._prefix)
            self._go(self._on_complete)

        def _go(self, then):
            box = {}

            def arrive():
                if box.get("cancelled"):
                    return
                self._timer = None
                if not sim.limp:
                    sim.arm = sim.fk_xyz(self._target_q())
                sim.target = None
                if self._setpoints is not None:     # its last setpoint: the watch compares it with the cabinet's
                    self._setpoints(self._target_q())
                then()
            self._timer = box
            sim.at(MOVE_SEC, arrive)

        def active(self):
            return self._timer is not None

        def cancel(self):
            if self._timer is not None:
                self._timer["cancelled"] = True
                self._timer = None
                call(f"{self._prefix}.cancel")

        def reload(self):
            pass

        def set_speed_scale(self, scale):
            pass

        def report_moves_to(self, fn):
            pass

    class ParkMove(MoveToPositionJointSpace):
        def __init__(self, node, *, on_complete=None, **kw):
            super().__init__(node, param_prefix="move_to_park", on_complete=on_complete)
            self._penalty, self._retreat, self._hold, self._then = 0.0, False, None, None

        def start_first(self, on_parked, control):
            if control.halted():
                on_parked()
                return
            control.on_event("parking")
            call("park.first")
            self._go(on_parked)

        def start(self):
            call("park", "retreat" if self._retreat else "normal")
            self._retreat = False
            self._go(self._on_complete)

        def retreat(self):
            self._retreat = True

        def penalize(self, sec):
            self._penalty, self._retreat = max(0.0, float(sec)), True

        def wait_then(self, fn):
            hold = float(self._node.get_parameter("move_to_park.hold_sec").value) + self._penalty
            self._penalty = 0.0
            call("park.hold", round(hold, 3))
            box = {"fn": fn}
            self._hold = box

            def done():
                if box.get("cancelled"):
                    return
                self._hold = None
                box["fn"]()
            sim.at(hold, done)

        def cancel_hold(self):
            if self._hold is None:
                return False
            self._hold["cancelled"] = True
            self._hold = None
            call("park.hold_cancelled")
            return True

        def check_live(self, name, value, context):
            return None

    class SwitchControllerAction:
        def __init__(self, node, *, activate, deactivate, on_complete, name="switch", before=None, **kw):
            self._to = "clik" if any("clik" in c for c in activate) else "joint"
            self._on_complete, self._busy, self._before = on_complete, False, before

        def start(self):
            call("switch", self._to)
            self._busy = True
            if self._before is not None:
                self._before()

            def done():
                self._busy = False
                sim.controller = self._to
                if self._to == "clik":
                    sim.target = sim.arm.copy()
                self._on_complete()
            sim.at(SWITCH_SEC, done)

        def active(self):
            return self._busy

    class SafetyStopMonitor:
        def __init__(self, node, *, param_prefix="", on_trip):
            self._on_trip, self.on = on_trip, False
            sim.safety = self

        def start(self):
            self.on = True

        def stop(self):
            self.on = False

        def trip(self, reason):
            if self.on:
                call("safety.trip", reason)
                self._on_trip(reason)

    class AudioCue:
        def __init__(self, node, *, param_prefix="", on_complete=None, on_finished=None):
            self._node, self._channel = node, param_prefix.rstrip(".")
            self._on_complete, self._on_finished = on_complete, on_finished
            self.reload()

        @classmethod
        def warmup(cls, channel="audio_cue_play"):
            pass

        @classmethod
        def play_early_touch(cls, node):
            sim.cues.append((round(sim.t, 3), "tone", "early_touch"))

        def reload(self):
            self._enabled = bool(self._node.get_parameter("audio_cue.enabled").value)
            self._ms = int(self._node.get_parameter(f"{self._channel}.duration_ms").value)

        def enabled(self):
            return self._enabled

        def start(self, *, on_started=None):
            if self._enabled:
                sim.cues.append((round(sim.t, 3), "tone", self._channel))
                if on_started is not None:
                    on_started()
                if self._on_finished is not None:
                    sim.at(self._ms / 1000.0, lambda: self._on_finished(self._ms / 1000.0))
            if self._on_complete is not None:
                self._on_complete()

    class VisualCue:
        _sink = None

        @staticmethod
        def warmup(node):
            pass

        @classmethod
        def apply_brightness(cls, node):
            pass

        @classmethod
        def set_result_sink(cls, fn):
            cls._sink = fn

        @classmethod
        def sender(cls, node):
            return "ring" if node.get_parameter("visual_cue.enabled").value else None

        @classmethod
        def send(cls, sender, path, label):
            sim.cues.append((round(sim.t, 3), label, path))
            if cls._sink is not None:                 # the board's acknowledgement, 2 ms later
                sink = cls._sink
                sim.at(0.002, lambda: sink(label, True, 2.0))

        @classmethod
        def clear_ring(cls, node, *, label="ring_off"):
            sender = cls.sender(node)
            if sender is not None:
                cls.send(sender, "/off", label)

    class TrialRecorder:
        """Keeps each trial's sidecar as the real recorder builds it: events, annotations, rewards."""

        def __init__(self, node, *, experiment, on_event=None, **kw):
            self._node, self._experiment, self._on_event = node, experiment, on_event
            self._active, self._meta = False, None
            self.trials, self.experiment_start = [], {}
            self.run_dir = "/nonexistent"
            sim.recorder = self
            if on_event is not None:
                on_event("experiment_start", None)

        def start(self, trial_index=0, **sidecar):
            if self._active:
                self.stop_and_save()
            params = {n: p.value for n, p in self._node._parameters.items()}
            self._meta = {"experiment": self._experiment, "trial_index": trial_index, "events": [],
                          "params": params, **sidecar}
            self.trials.append(self._meta)
            self._active = True

        def mark(self, event, arg=None):
            if not self._active:
                return None
            reward = self._on_event(event, arg) if self._on_event is not None else None
            entry = None
            if isinstance(reward, dict):
                entry = {**reward, "event": event}
                self._meta.setdefault("rewards", []).append(entry)
            self._meta["events"].append({"event": event, "arg": arg, "t": round(sim.t, 3),
                                         "t_wall": round(sim.t, 3)})
            return entry

        def annotate(self, **fields):
            if self._meta is not None:
                self._meta.update(fields)

        def note_change(self, name, value):
            if self._active:
                self._meta.setdefault("live_changes", []).append({"name": name, "value": value})

        def note_move(self, move):
            pass

        def note_rewards_cancelled(self, cut):
            todo = {c["burst"]: c for c in cut}
            for meta in reversed(self.trials):
                for r in meta.get("rewards") or []:
                    c = todo.pop(r.get("burst"), None)
                    if c is not None:
                        r["issued"], r["cancelled"] = c["issued"], c["cancelled"]

        def stop_and_save(self):
            if not self._active:
                return None
            self._active = False
            self._meta["saved"] = round(sim.t, 3)
            return "saved"

        def add_to_experiment_start(self, **fields):
            self.experiment_start.update(fields)

        def recording(self):
            return self._active

    classes = dict(move_to_position_joint_space=dict(MoveToPositionJointSpace=MoveToPositionJointSpace),
                   park_move=dict(ParkMove=ParkMove),
                   switch_controller=dict(SwitchControllerAction=SwitchControllerAction),
                   safety_stop_monitor=dict(SafetyStopMonitor=SafetyStopMonitor),
                   audio_cue=dict(AudioCue=AudioCue),
                   visual_cue=dict(VisualCue=VisualCue, colour_param=ring_state_cue.colour_param),
                   trial_recorder=dict(TrialRecorder=TrialRecorder))
    modules = {}
    for name in HARDWARE:
        mod = types.ModuleType(f"sinthlab_bringup.actions.{name}")
        for k, v in classes[name].items():
            setattr(mod, k, v)
        modules[name] = mod
    return modules


class FakePulser:
    def __init__(self, sim):
        self.sim = sim

    def set_target(self, host, enabled):
        pass

    def pulse(self, output, ms, label):
        self.sim.pulses.append((round(self.sim.t, 3), int(output), int(ms), label))


class _SeededRandom(random.Random):
    """random.Random() with no seed draws one from the OS; here each new one takes the next of a fixed sequence."""
    counter = [0]

    def __init__(self, x=None):
        if x is None:
            _SeededRandom.counter[0] += 1
            x = 1000 + _SeededRandom.counter[0]
        super().__init__(x)


# ---------------------------------------------------------------- one run
def task_params(task: str, overrides: dict) -> dict:
    params = dict(ExperimentParams(ex.BY_KEY[task]).defaults)
    params.update({"tare_calibration.enabled": False,   # the run's own quiet-window tare: no saved calibration
                   "subject": "SIM", "robot_description": ""})
    params.update(overrides)
    return params


class Run:
    """One orchestrator run: Run(monkeypatch, "move_horizontal") builds it; run_until / run_for drive it."""

    def __init__(self, monkeypatch, task: str, overrides: dict | None = None):
        self.task = task
        self.sim = sim = Sim(task_params(task, overrides or {}))
        sim.run = self
        fake_time = FakeTime(sim)
        for mod in TIMED:
            if hasattr(mod, "time"):
                monkeypatch.setattr(mod, "time", fake_time)
        for mod in (admittance_move, quiet_gate):
            monkeypatch.setattr(mod, "optas", fake_optas(sim))
            monkeypatch.setattr(mod, "HandForce", FakeHandForce)
        monkeypatch.setattr(command_watch, "optas", fake_optas(sim))
        monkeypatch.setattr(admittance_move, "StartGrid", FakeStartGrid)
        fakes = hardware(sim)
        for mod in (go_cue, ring_state_cue):              # bound when they were imported: the stand-ins instead
            monkeypatch.setattr(mod, "VisualCue", fakes["visual_cue"].VisualCue)
        monkeypatch.setattr(go_cue, "AudioCue", fakes["audio_cue"].AudioCue)
        monkeypatch.setattr(end_effector, "link", lambda node: SimpleNamespace(set_haptic=sim.haptic))
        monkeypatch.setattr(admittance_move, "PoseStamped", FakePose)
        ec = experiment_control
        monkeypatch.setattr(ec, "NspPulser", lambda log: FakePulser(sim))
        monkeypatch.setattr(ec, "SmartPadLink", FakeSmartPad)
        monkeypatch.setattr(ec, "threading", FakeThreading(sim))
        monkeypatch.setattr(ec, "QoSProfile", lambda **k: None)
        monkeypatch.setattr(ec, "DurabilityPolicy", SimpleNamespace(TRANSIENT_LOCAL=1))
        monkeypatch.setattr(ec, "ReliabilityPolicy", SimpleNamespace(RELIABLE=1))
        monkeypatch.setattr(ec, "String", lambda data: SimpleNamespace(data=data))
        monkeypatch.setattr(ec, "SetParametersResult", lambda successful=True, reason="": SimpleNamespace(
            successful=successful, reason=reason))
        for helper in (forage_helper, maze_gen):           # today's zones and maze: the same every test day
            monkeypatch.setattr(helper, "day_seed", lambda subject, date=None: 20261205)
        monkeypatch.setattr(random, "Random", _SeededRandom)
        _SeededRandom.counter[0] = 0
        rclpy_node = types.ModuleType("rclpy.node")
        rclpy_node.Node = FakeNode
        monkeypatch.setitem(sys.modules, "rclpy.node", rclpy_node)
        rclpy_param = types.ModuleType("rclpy.parameter")
        rclpy_param.Parameter = lambda name, value=None: SimpleNamespace(name=name, value=value)
        monkeypatch.setitem(sys.modules, "rclpy.parameter", rclpy_param)
        for name, mod in fakes.items():
            monkeypatch.setitem(sys.modules, f"sinthlab_bringup.actions.{name}", mod)
        path = ROOT / "sinthlab_bringup" / "orchestrators" / "free_move_orchestrator.py"
        spec = importlib.util.spec_from_file_location(f"orchestrator_harness_{task}", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        FakeNode.SIM = sim
        self.node = module.FreeMoveOrchestratorNode()
        self.recorder = sim.recorder

    # -- what the run has done
    def trial(self) -> int:
        return self.node.trial_count

    def events(self, trial: int | None = None) -> list:
        """(token, arg) of one trial (default: the current one)."""
        n = self.trial() if trial is None else trial
        for meta in self.recorder.trials:
            if meta["trial_index"] == n:
                return [(e["event"], e["arg"]) for e in meta["events"]]
        return []

    def marked(self, token: str, trial: int | None = None) -> bool:
        return any(e == token for e, _ in self.events(trial))

    def arg(self, token: str, trial: int | None = None):
        return next((a for e, a in self.events(trial) if e == token), None)

    def when(self, token: str, trial: int | None = None):
        """When `token` was first marked in a trial (default: the current one) [simulated s], or None."""
        meta = self.meta(trial)
        return next((e["t"] for e in meta.get("events", []) if e["event"] == token), None)

    def meta(self, trial: int | None = None) -> dict:
        n = self.trial() if trial is None else trial
        return next((m for m in self.recorder.trials if m["trial_index"] == n), {})

    def status(self) -> dict:
        import json
        pub = getattr(self.sim, "status_pub", None)
        return json.loads(pub.last.data) if pub is not None and hasattr(pub, "last") else {}

    # -- driving it
    def run_until(self, done, limit: float = 60.0) -> None:
        if not self.sim.run_until(done, limit):
            tail = "\n".join(f"{t:8.3f} {lvl}: {m}" for t, lvl, m in self.sim.log[-25:])
            raise AssertionError(f"{self.task}: not done within {limit:g} s of simulated time "
                                 f"(t = {self.sim.t:.3f}, trial {self.trial()}):\n{tail}")

    def run_for(self, sec: float) -> None:
        self.sim.run_for(sec)

    def until_marked(self, token: str, limit: float = 60.0, trial: int | None = None) -> None:
        self.run_until(lambda: self.marked(token, trial), limit)

    def stop(self):
        return self.node.call("~/stop")

    def pause(self):
        return self.node.call("~/pause")

    def resume(self):
        return self.node.call("~/resume")

    def park_now(self):
        return self.node.call("~/park_now")

    def trip(self, reason="test trip"):
        self.sim.safety.trip(reason)

    # -- the record
    def record(self) -> dict:
        """What the run did, as plain JSON: compared with the reference files."""
        trials = []
        for meta in self.recorder.trials:
            row = outcome_tables.trial_row({**meta, "partial": "saved" not in meta})
            for k in ("run", "session_id", "git_sha", "git_dirty", "subject"):
                row.pop(k, None)
            annotations = {k: v for k, v in meta.items() if k not in ("experiment", "trial_index", "events",
                                                                       "params", "rewards", "saved")}
            trials.append({"trial": meta["trial_index"],
                           "events": [[e["t"], e["event"], e["arg"]] for e in meta["events"]],
                           "annotations": annotations, "rewards": meta.get("rewards", []), "row": row,
                           "saved": meta.get("saved")})
        status = self.status()
        return plain({"task": self.task, "trials": trials,
                      "moves": [list(c) for c in self.sim.calls],
                      "cues": [list(c) for c in self.sim.cues],
                      "pulses": [list(p) for p in self.sim.pulses],
                      "experiment_start": self.recorder.experiment_start,
                      "end": {"t": round(self.sim.t, 3), "phase": status.get("phase"), "held": status.get("held"),
                              "paused": status.get("paused")}})


def plain(x, nd=4):
    """JSON-ready: numpy to lists, floats rounded, tuples to lists."""
    if isinstance(x, dict):
        return {str(k): plain(v, nd) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [plain(v, nd) for v in x]
    if isinstance(x, np.ndarray):
        return plain(x.tolist(), nd)
    if isinstance(x, (np.bool_, bool)):
        return bool(x)
    if isinstance(x, (np.integer, int)):
        return int(x)
    if isinstance(x, (np.floating, float)):
        v = float(x)
        return None if not math.isfinite(v) else round(v, nd) + 0.0
    return x

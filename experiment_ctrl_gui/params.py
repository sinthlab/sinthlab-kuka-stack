"""Experiment YAML <-> the flat, typed parameter list the dashboard shows and edits.

ROS names a nested YAML parameter by joining the keys with dots (visual_cue.colours.play), so that
is the name used everywhere here -- the same one `ros2 param set` takes.

The package YAML is never written. Per-run edits go into a generated copy under runs/, which the
launch then loads through its `params_file` argument; the orchestrator's trial sidecar records the
full resolved parameter set either way.
"""
from __future__ import annotations

import copy
import json
import re
import tempfile
import time
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import yaml

import experiments as ex
import profiles

RUNS_DIR = Path(__file__).resolve().parent / "runs"
# Settings that no longer exist, which a monkey's saved live edits may still hold: dropped on load (in a task
# that no longer has the setting), with a warning, and the file saved without them (server.select_subject),
# not left to block Start. Name -> why it went.
RETIRED_SETTINGS = {
    "force_release.snatch": "the snatch is the standard in every task (no release option)",
    # The ring's quarters became arcs anywhere on the ring (2026-12-14): each direction lights the arc centred on it,
    # placed by the ring map every task shares (ring_cue.led0_deg, clockwise, arc_deg; helpers/ring_map.py).
    **{f"centre_out.quarter_{d}": "each direction lights its own arc, placed by the ring map ring_cue.led0_deg "
       "(one map for every task)" for d in ("left", "right", "down", "up")},
    **{f"ring_cue.quarter_of.{d}": "each direction lights its own arc, placed by the ring map ring_cue.led0_deg "
       "(one map for every task)" for d in ("left", "right", "down", "up")},
    "ring_cue.quarters": "the arcs the go cue lights are ring_cue.lit (all, or directions such as left and right); "
                         "the task's default applies",
    "reward_pulse.enabled": "every successful outcome pays; only Stop prevents a reward (2026-12-11)",
}
# Settings that were renamed: a monkey's saved live edits are carried over to the new name on load (with one line
# in the log, and the file saved under the new name), and an older session's value is read under the new name
# where "Use last session's settings" reads the history (server.history). Old name -> new name.
RENAMED_SETTINGS = {
    "centre_out.wrong_timeout_sec": "wrong_timeout_sec",    # one time-out for every choice task
}


def renamed(values: Dict[str, object]) -> Dict[str, object]:
    """values with every old name (RENAMED_SETTINGS) under its new one; a value already under the new name wins."""
    out = dict(values)
    for old, new in RENAMED_SETTINGS.items():
        if old in out:
            value = out.pop(old)
            out.setdefault(new, value)
    return out


class _RosDumper(yaml.SafeDumper):
    """safe_dump, but quoting the strings ROS's YAML parser reads as booleans and PyYAML does not: y, n
    (YAML 1.1). Unquoted, `rail_axis: y` reaches the node as true and Move Horizontal refuses to start."""


def _str(dumper, value):
    style = "'" if value in ("y", "Y", "n", "N") else None
    return dumper.represent_scalar("tag:yaml.org,2002:str", value, style=style)


_RosDumper.add_representer(str, _str)


def ros_dump(doc, **kw) -> str:
    return yaml.dump(doc, Dumper=_RosDumper, **kw)

# A mapping key: a plain name, or a node key such as `/**/controller_manager`.
_KEY_LINE = re.compile(r"^(\s*)([A-Za-z_/*][\w/*]*):(.*)$")


def _params_root(doc: dict) -> dict:
    """The `ros__parameters` dict under the node-name key (`/**` in every experiment YAML)."""
    for node_block in doc.values():
        if isinstance(node_block, dict) and "ros__parameters" in node_block:
            return node_block["ros__parameters"]
    raise ValueError("no ros__parameters block")


def flatten(d: dict, prefix: str = "") -> Dict[str, object]:
    out: Dict[str, object] = {}
    for k, v in d.items():
        name = f"{prefix}{k}"
        if isinstance(v, dict):
            out.update(flatten(v, name + "."))
        else:
            out[name] = v
    return out


def yaml_docs(text: str) -> Tuple[Dict[str, str], Dict[str, str]]:
    """The YAML's own documentation, per dotted name (parameters AND blocks):

      description  the `# comment` on the key's line -- one line: what it is, with units
      notes        the comment lines directly above the key (no blank line between) -- the why,
                   measurements and knobs. A comment that heads a block therefore belongs to that block.

    Every parameter must have a description; check_param_docs.py enforces it."""
    stack: List[Tuple[int, str]] = []
    desc: Dict[str, str] = {}
    notes: Dict[str, str] = {}
    above: List[str] = []
    for line in text.splitlines():
        stripped = line.strip()
        if stripped.startswith("#"):
            c = stripped[1:]
            above.append((c[1:] if c.startswith(" ") else c).rstrip())   # keep deeper indentation
            continue
        if not stripped:
            above = []
            continue
        m = _KEY_LINE.match(line)
        if not m:
            continue                   # a list item ("- 0.0") keeps any notes pending for nothing
        indent, key, rest = len(m.group(1)), m.group(2), m.group(3)
        while stack and stack[-1][0] >= indent:
            stack.pop()
        stack.append((indent, key))
        # Drop the `/**` node key and ros__parameters: what is left is the ROS parameter name.
        name = ".".join(k for _, k in stack if k not in ("ros__parameters", "/**"))
        hash_at = _comment_start(rest)
        if hash_at >= 0:
            desc[name] = rest[hash_at + 1:].strip()
        if above:
            notes[name] = _reflow(above)
        above = []
    return desc, notes


def _reflow(lines: List[str]) -> str:
    """Join a comment's wrapped prose lines into paragraphs; keep indented lines (tables, lists,
    diagrams) and lines starting a list or banner on lines of their own."""
    out: List[str] = []
    for ln in lines:
        structural = (not ln or ln[0].isspace() or ln[:1] in "-*>|+=#" or ln[:2].rstrip(".):").isdigit()
                      or ln.startswith(("R1", "a:", "b ")))
        prev_structural = not out or not out[-1] or out[-1][0].isspace()
        if out and not structural and not prev_structural:
            out[-1] += " " + ln
        else:
            out.append(ln)
    return "\n".join(out).strip()


def _comment_start(rest: str) -> int:
    """Index of a `#` that starts a comment (not one inside quotes), else -1."""
    quote = None
    for i, c in enumerate(rest):
        if quote:
            if c == quote:
                quote = None
        elif c in "\"'":
            quote = c
        elif c == "#" and (i == 0 or rest[i - 1].isspace()):
            return i
    return -1


def type_name(v) -> str:
    if isinstance(v, bool):
        return "bool"
    if isinstance(v, int):
        return "int"
    if isinstance(v, float):
        return "float"
    if isinstance(v, str):
        return "str"
    if isinstance(v, list):
        if v and all(isinstance(x, bool) for x in v):
            return "bool[]"
        if v and all(isinstance(x, int) and not isinstance(x, bool) for x in v):
            return "int[]"
        if all(isinstance(x, (int, float)) and not isinstance(x, bool) for x in v):
            return "float[]"
        return "str[]"
    return "str"


def coerce(value, like):
    """Convert a value from the browser (often a string) to the type of `like`, the YAML default.
    ROS refuses a set that changes a parameter's type, so this has to be exact."""
    t = type_name(like)
    if isinstance(value, str) and t not in ("str",):
        value = value.strip()
        if t.endswith("[]"):
            value = yaml.safe_load(value if value.startswith("[") else f"[{value}]")
        elif t == "bool":
            if value.lower() not in ("true", "false"):
                raise ValueError(f"expected true or false, got {value!r}")
            value = value.lower() == "true"
        else:
            value = yaml.safe_load(value)
    if t == "bool":
        if not isinstance(value, bool):
            raise ValueError(f"expected true or false, got {value!r}")
        return value
    if t == "int":
        if isinstance(value, float) and not value.is_integer():
            raise ValueError(f"expected an integer, got {value}")
        return int(value)
    if t == "float":
        return float(value)
    if t == "int[]":
        return [int(v) for v in value]
    if t == "float[]":
        return [float(v) for v in value]
    if t == "bool[]":
        return [bool(v) for v in value]
    if t == "str[]":
        return [str(v) for v in value]
    return str(value)


# Parameters the Per-run tab shows but does not edit, with why. `experiment` names the task to the
# free-move orchestrator, which picks the task's behaviour and its SmartPad requirement from it; the
# dashboard's checks and records assume it is the task's own (each YAML sets it).
READ_ONLY: Dict[str, str] = {
    "experiment": "it names the task the orchestrator runs; choose another task instead",
}


class ExperimentParams:
    """One experiment's YAML: its defaults, the per-run edits made in the dashboard, and the
    classification of every parameter."""

    def __init__(self, exp: ex.Experiment) -> None:
        self.exp = exp
        self.path = ex.CONFIG / exp.params_yaml
        self.session_edits: Dict[str, object] = {}
        self.live_edits: Dict[str, object] = {}
        # The monkey's profile (profiles.load), applied under today's edits: YAML < profile < edits.
        self.profile: Optional[dict] = None
        self.reload()

    @property
    def edits(self) -> Dict[str, object]:
        return {**self.live_edits, **self.session_edits}

    def live_edits_path(self, subject: str) -> Path:
        return ex.DATA / "live-edits" / subject / f"{self.exp.key}.json"

    def load_live_edits(self, subject: str) -> Dict[str, object]:
        self.retired_edits: List[str] = []      # saved settings that no longer exist (RETIRED_SETTINGS), dropped
        self.discarded_edits: List[str] = []    # saved values of standard cues, dropped (see below)
        self.renamed_edits: List[Tuple[str, str]] = []   # saved under an old name (RENAMED_SETTINGS), carried over
        try:
            stored = json.loads(self.live_edits_path(subject).read_text(encoding="utf-8"))
        except FileNotFoundError:
            return {}
        if not isinstance(stored, dict):
            raise ValueError("expected a mapping of parameter names to values")
        self.renamed_edits = [(old, new) for old, new in RENAMED_SETTINGS.items()
                              if old in stored and old not in self.defaults and new in self.defaults and new not in stored]
        stored = renamed(stored) if any(old in stored and old not in self.defaults for old in RENAMED_SETTINGS) else stored
        self.retired_edits = sorted(name for name in stored if name in RETIRED_SETTINGS and name not in self.defaults)
        # A saved value of a standard cue (the go or reward colour, from before the cues were fixed) is dropped,
        # as is any setting no longer live: the cues are the same in every task (standard_cues).
        self.discarded_edits = sorted(name for name in stored if ex.standard_cues.is_standard(name)
                                      and stored[name] != ex.standard_cues.standard_value(name))
        return {name: value for name, value in stored.items()
                if name in self.defaults and ex.tier(self.exp, name) == "live"
                and not ex.standard_cues.is_standard(name)}

    def save_live_edits(self, subject: str) -> None:
        path = self.live_edits_path(subject)
        if not self.live_edits:
            path.unlink(missing_ok=True)
            return
        path.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as file:
            tmp = Path(file.name)
            try:
                json.dump(self.live_edits, file, allow_nan=False, sort_keys=True, indent=2)
                file.write("\n")
                file.close()
                tmp.replace(path)
            finally:
                tmp.unlink(missing_ok=True)

    def reload(self) -> None:
        text = self.path.read_text()
        self.doc = yaml.safe_load(text)
        self.defaults = flatten(_params_root(self.doc))
        self.desc, self.notes = yaml_docs(text)

    def overlay(self):
        """What the profile sets here: (values, notes, sources) -- see profiles.overlay. The reach's
        translation depends on today's edits (the N-Choice layout, the Colour Rule's rail), so it is
        worked out from them each time."""
        return profiles.overlay(self.profile, self.exp, {**self.defaults, **self.edits})

    def base(self) -> Dict[str, object]:
        """The values before today's edits: the YAML with the profile applied."""
        return {**self.defaults, **self.overlay()[0]}

    def current(self) -> Dict[str, object]:
        out = self.base()
        out.update(self.edits)
        return out

    def profile_tag(self) -> str:
        """"M1 v3" for the run file and the log, or "" when no profile applies."""
        if not self.profile or not profiles.applies_to(self.exp):
            return ""
        return f"{self.profile['subject']} v{self.profile['version']}"

    def describe(self) -> List[dict]:
        over, notes, sources = self.overlay()
        base = {**self.defaults, **over}
        edits = self.edits
        cur = {**base, **edits}
        task = set(self.exp.task_settings)
        rows = []
        for name, yaml_default in self.defaults.items():
            default = base[name]
            lim = ex.live_params.limits_for(name, cur)
            rows.append({
                "name": name,
                "group": name.split(".")[0] if "." in name else "general",
                "tier": ex.tier(self.exp, name),
                "type": type_name(default),
                "default": default,                  # before today's edits: the profile's, else the YAML's
                "yaml_default": yaml_default,
                "value": cur[name],
                # The layer it belongs to: today's task settings, the monkey's profile, or the rest
                # (rig and fine tuning), shown only under All settings.
                "layer": "task" if name in task else "profile" if name in sources else "other",
                "label": ex.LABELS.get(name, ""),
                "profile_field": sources.get(name),
                "profile_note": notes.get(name, ""),
                "edited": name in edits,
                "read_only": READ_ONLY.get(name),
                "saved_live": name in self.live_edits and name not in self.session_edits,
                "help": self.desc.get(name, ""),
                "notes": self._notes_for(name),
                "caution": ex.caution(name),
                "linked": (["kuka_clik_controller.nullspace_desired_configuration"]
                           if name == ex.START_POSE and self.exp.ros_controller == "kuka_clik_controller" else []),
                "choices": self._choices(name, cur),
                "limits": list(lim) if lim else None,
                "step": ex.live_params.step_for(name),     # set -> the dashboard draws a slider
                "immediate": ex.live_params.is_immediate(name),  # live and applied at once (next move), not next trial
                # Paradigm experiments (the rails' centre-out target, Cued Reaches Free's cue): the paradigm is chosen with the card's nested tabs,
                # and parameters of one paradigm only are shown only under it.
                # The go, reward and wrong-choice cues are the same in every task (standard_cues): not settings.
                "hidden": ((bool(self.exp.paradigms) and self.exp.paradigm_tabs and name == self.exp.paradigm_param)
                           or name in self.exp.hidden
                           or ex.standard_cues.is_standard(name)),
                "paradigm_only": ex.live_params.paradigm_of(name) if self.exp.paradigms else None,
                "shown_when": ex.live_params.SHOWN_WHEN.get(name),   # Task view: only while these have these values
            })
        return rows

    def _choices(self, name: str, values: Dict[str, object]) -> Optional[List[str]]:
        """The values `name` may take. The SmartPad stiffness profile is narrowed to what this task's
        trial guard accepts (stiffness_profiles.allowed_profiles), so the page never offers one it refuses.
        A current profile it refuses (from the YAML or a saved edit) stays listed, first, so the dropdown
        shows it and choosing the allowed one is a change the page sends."""
        if name == "smartpad.stiffness_profile":
            allowed = ex.sp.allowed_profiles(self.exp.key, values)
            current = str(values.get(name))
            return allowed if current in allowed else [current] + allowed
        return ex.choices(self.exp, name, self.defaults)

    def _notes_for(self, name: str) -> str:
        """The key's own notes; failing that, a sibling's notes that discuss it by name. One comment
        block often explains several keys (the perturbation's r / theta / plane) but sits above only
        the first of them."""
        if self.notes.get(name):
            return self.notes[name]
        parent, _, leaf = name.rpartition(".")
        for other, text in self.notes.items():
            if other.rpartition(".")[0] == parent and re.search(rf"\b{re.escape(leaf)}\b", text):
                return text
        return ""

    def groups(self) -> Dict[str, dict]:
        """Description and notes for each block (the group headings in the dashboard)."""
        out = {}
        for name in {n.rsplit(".", 1)[0] for n in self.defaults if "." in n}:
            parts = name.split(".")
            for i in range(1, len(parts) + 1):
                g = ".".join(parts[:i])
                out.setdefault(g, {"help": self.desc.get(g, ""), "notes": self.notes.get(g, "")})
        return out

    def set_edit(self, name: str, raw) -> object:
        """Edit one parameter for the next Start."""
        if name not in self.defaults:
            raise KeyError(f"unknown parameter {name}")
        if name in READ_ONLY:
            raise ValueError(f"{name} cannot be edited here: {READ_ONLY[name]}")
        default = self.defaults[name]
        value = coerce(raw, default)
        context = {**self.current(), name: value}
        problem = ex.live_params.check_value(name, value, context)
        if problem is None:
            ch = ex.choices(self.exp, name, self.defaults)
            items = value if isinstance(value, list) else [value]     # a list setting: each item one of them
            if ch is not None and any(str(v) not in ch for v in items):
                problem = f"{name} must be one of {ch}" if items is not value else f"{name}: each must be one of {ch}"
        if problem is None and (name in ex.sp.SETTINGS or name == ex.sp.GUARD_PARAM):
            # The SmartPad settings together, as this task's trial guard will check them (the same check
            # runs before they are sent to the app and at Start). A problem that was there before this
            # edit and is about another setting does not block it; Start still refuses it.
            problem = ex.sp.edit_problem(self.exp.key, name, self.current(), context)
        if problem:
            raise ValueError(problem)
        # Editing a saved value replaces it on disk. Reverting the row removes it from both layers.
        self.record_edit(name, value, save=name in self.live_edits)
        return value

    def record_edit(self, name: str, value: object, *, save: bool) -> None:
        base_value = self.base()[name]
        self.session_edits.pop(name, None)
        if value == base_value:
            self.live_edits.pop(name, None)
        elif save:
            self.live_edits[name] = value
        else:
            self.session_edits[name] = value

    def saved_edits_problem(self, current: Dict[str, object]) -> Optional[str]:
        """Check restored values together against the current launch settings."""
        for name in self.live_edits:
            if name not in self.defaults or ex.tier(self.exp, name) != "live":
                return f"{name} is no longer a live setting"
            default = self.defaults[name]
            effective = current[name]
            if type(effective) is not type(default) or type_name(effective) != type_name(default):
                return f"{name} must be of type {type_name(default)}"
            problem = ex.live_params.check_value(name, effective, current)
            if problem:
                return problem
        return None

    def start_pose(self):
        return self.current().get(ex.START_POSE)

    def reset(self) -> None:
        self.session_edits.clear()
        self.live_edits.clear()

    def launch_overrides(self) -> Dict[str, str]:
        """Launch arguments for this Start: the edited YAML, or nothing when nothing was edited. The launch
        builds the CLIK posture from whichever file it runs (free_move.launch.py), so an edited start pose
        carries its posture with it."""
        out: Dict[str, str] = {}
        over = self.overlay()[0]
        if not self.edits and all(self.defaults[k] == v for k, v in over.items()):
            return out
        out["params_file"] = str(self.write_run_file())
        return out

    def write_run_file(self) -> Path:
        """The YAML with the edits applied, for this launch only. Returns its path."""
        doc = copy.deepcopy(self.doc)
        root = _params_root(doc)
        over = self.overlay()[0]
        for name, value in {**over, **self.edits}.items():
            node = root
            *parents, leaf = name.split(".")
            for p in parents:
                node = node[p]
            node[leaf] = value
        RUNS_DIR.mkdir(exist_ok=True)
        out = RUNS_DIR / f"{self.exp.key}_{time.strftime('%Y%m%d_%H%M%S')}.yaml"
        tag = self.profile_tag()
        header = (f"# Generated by experiment_ctrl_gui from sinthlab_bringup/config/{self.exp.params_yaml}\n"
                  + (f"# Profile {tag}: {json.dumps(over)}\n" if tag else "")
                  + f"# Per-run edits: {json.dumps(self.edits)}\n")
        out.write_text(header + ros_dump(doc, sort_keys=False, default_flow_style=None))
        return out


SMARTPAD_HELP = {
    "SmartPad application": "the Sunrise app that runs the Cartesian impedance spring in the cabinet at 1 kHz",
    "FRI send period [ms]": "how often the cabinet and ROS exchange FRI messages",
    "Remote IP address": "where the cabinet sends FRI -- this ROS computer",
    "Damping ratio (D0)": "Cartesian damping ratio of the cabinet spring; 0.7 = standard, lower = lighter to move",
    "Null-space (elbow) stiffness": "how firmly the cabinet holds the elbow posture [Nm/rad]; lower = lighter to move",
    "Cartesian stiffness (K diagonal)": "stiffness profile {X, Y, Z, A, B, C} chosen at the SmartPad for this experiment",
}
SMARTPAD_SOURCE = ("the task YAML's smartpad.* (Per-run tab), sent to the app by the dashboard "
                   "(smartpad_sender.py); confirm with Use on the SmartPad")
LAUNCH_HELP = {
    "robot_type": "robot model used for the description (URDF)",
    "robot_name": "ROS namespace of the arm: topics are /<robot_name>/...",
    "startup_delay": "seconds to hold the orchestrator back so the controllers are active first",
    "orchestrator": "the experiment's state machine node",
    "ctrl": "controller spawned ACTIVE (moves to start and park)",
    "extra_inactive_ctrl": "second controller spawned INACTIVE; the orchestrator switches to it for the fixture",
    "task": "the settings file free_move.launch.py runs: config/<task>.yaml",
    "clik_nullspace_cfg": "CLIK redundancy posture: built at launch from the start pose it must equal",
    "params_file": "the experiment parameter YAML loaded onto the orchestrator",
}


def _documented_rows(path: Path, block: str, params: dict) -> List[dict]:
    desc, notes = yaml_docs(path.read_text())
    return [{"name": k, "value": v, "help": desc.get(f"{block}.{k}", ""), "notes": notes.get(f"{block}.{k}", "")}
            for k, v in flatten(params).items()]


def read_fixed_config(exp: ex.Experiment, p: "ExperimentParams") -> List[dict]:
    """Hardware, FRI and controller configuration: read-only in the dashboard."""
    sections = [{
        "title": "SmartPad (FRI): sent to the app; tap Use (or select these if it asks)",
        "source": SMARTPAD_SOURCE,
        "rows": [{"name": k, "value": v, "help": SMARTPAD_HELP.get(k, "")}
                 for k, v in exp.smartpad(p.current()).items()],
    }, {
        "title": "Launch arguments",
        "source": f"sinthlab_bringup/launch/{exp.launch_file} → experiment_base.launch.py",
        "rows": [{"name": k, "value": v, "help": LAUNCH_HELP.get(k, "")} for k, v in
                 {"task": exp.task, **ex.COMMON_LAUNCH_ARGS, "orchestrator": exp.node + ".py",
                  **exp.launch_args,
                  "params_file": (f"copy of config/{exp.params_yaml} with "
                                  + " and ".join(x for x in (f"profile {p.profile_tag()}" if p.profile_tag() else "",
                                                             "today's edits" if p.edits else "") if x)
                                  + ", written to runs/ at Start"
                                  if p.edits or p.profile_tag() else f"config/{exp.params_yaml}"),
                  **({"clik_nullspace_cfg": "built at launch from move_to_start.target_joint_position"}
                     if exp.ros_controller == "kuka_clik_controller" else {})}.items()],
    }]
    # The go, reward and wrong-choice cues (tones, go and reward colours): the same in every task, so shown here
    # and not editable.
    cues = [{"name": n, "value": v, "help": p.desc.get(n, "")}
            for n, v in p.defaults.items() if ex.standard_cues.is_standard(n)]
    if cues:
        sections.insert(1, {"title": "Cues: the same in every task",
                            "source": "sinthlab_bringup/sinthlab_bringup/helpers/standard_cues.py", "rows": cues})
    hw_path = ex.CONFIG / "iiwa7_hardware_controllers.yaml"
    hw = yaml.safe_load(hw_path.read_text())
    for block, body in hw.items():
        params = body.get("ros__parameters", {}) if isinstance(body, dict) else {}
        name = block.split("/")[-1]
        if exp.ros_controller != "kuka_clik_controller" and name == "kuka_clik_controller":
            continue
        rows = _documented_rows(hw_path, block, params)
        if rows:
            sections.append({"title": f"{name}", "source": "sinthlab_bringup/config/iiwa7_hardware_controllers.yaml",
                             "rows": rows})
    if exp.ros_controller == "kuka_clik_controller":
        sections.append({"title": "kuka_clik_controller — redundancy posture",
                         "source": "built at launch from move_to_start.target_joint_position "
                                   "(sinthlab_bringup/sinthlab_bringup/helpers/clik_posture.py)",
                         "rows": [{"name": "nullspace_desired_configuration", "value": p.start_pose(),
                                   "help": "preferred arm posture A1..A7 [deg]: the CLIK resolves the arm's "
                                           "redundant joint toward it, so it equals the start pose", "notes": ""}]})
    return sections

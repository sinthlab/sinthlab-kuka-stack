"""Are the code and settings `ros2 launch` will use the ones in this checkout?

The dashboard reads its settings (the task YAMLs) from the checkout it runs from, but `ros2 launch
sinthlab_bringup ...` runs whatever sinthlab_bringup the shell sourced (run_gui.sh sources
<workspace>/install/setup.bash). If that install was built from older code -- not rebuilt after a pull, or
another workspace first on AMENT_PREFIX_PATH -- the arm runs old behaviour, silently. The same goes for the
config YAMLs: with no edits the launch loads the installed task YAML (and builds the CLIK posture from its
start pose) and the controller YAMLs from there, while the dashboard shows and sends the checkout's values. So before a run the dashboard compares the
installed orchestrators, package modules, launch files and git-tracked config files with the checkout's, and
refuses to start if they differ. A --symlink-install build links straight to the checkout, so it always
matches.

THE LBR STACK'S COMMAND GUARD (lbr_guard_problem). Upstream lbr_fri_ros2 (jazzy-v2.4.3) latches its velocity
check: after one fast joint sample it replaces every later ROS command with the measured position, and under the
cabinet's Cartesian impedance the arm goes limp until ROS restarts (a monkey's early grab, 2026-12-11). This repo's
patch (patches/lbr_fri_ros2/, tools/apply_lbr_patches.sh) replaces only that one command. Start is refused while
the lbr_fri_ros2 library the launch would load lacks it: its error message carries GUARD_MARK.
"""
from __future__ import annotations

import os
import subprocess
from pathlib import Path
from typing import List, Optional, Tuple

PACKAGE = "sinthlab_bringup"
LBR_PACKAGE = "lbr_fri_ros2"
GUARD_MARK = b"sinthlab no-latch guard"
ALLOW_UNPATCHED = "SINTHLAB_ALLOW_UNPATCHED_LBR"   # =1: Start without the fix (lbr_guard_problem)     # in the patched library's error message (patches/lbr_fri_ros2/)


def installed_prefix(package: str = PACKAGE) -> Optional[Path]:
    """The install prefix `ros2 launch` resolves `package` from: the first on AMENT_PREFIX_PATH."""
    for p in os.environ.get("AMENT_PREFIX_PATH", "").split(os.pathsep):
        if p and (Path(p) / "share" / package).is_dir():
            return Path(p)
    return None


def lbr_guard_problem() -> Optional[str]:
    """None if the lbr_fri_ros2 library the launch would load has this repo's command-guard fix (module doc), or
    if there is no lbr_fri_ros2 on AMENT_PREFIX_PATH to check (no ROS here), or if SINTHLAB_ALLOW_UNPATCHED_LBR=1
    (the way back if the patch itself causes trouble: tools/apply_lbr_patches.sh <ws> --revert, then start the
    dashboard with it set); else why not, and what to do."""
    if os.environ.get(ALLOW_UNPATCHED) == "1":
        return None
    prefix = installed_prefix(LBR_PACKAGE)
    if prefix is None:
        return None
    libs = sorted((prefix / "lib").glob(f"lib{LBR_PACKAGE}*.so*"))
    if not libs:
        return None
    try:
        if any(GUARD_MARK in lib.read_bytes() for lib in libs):
            return None
    except OSError as exc:
        return f"cannot read {libs[0]} to check the lbr_fri_ros2 command-guard fix ({exc})"
    ws = prefix.parent.parent if prefix.parent.name == "install" else prefix.parent
    return (f"the lbr_fri_ros2 in {prefix} lacks this repo's command-guard fix: without it a fast tug on the apple "
            f"can leave the arm limp, out of ROS's control, until the run restarts (README, Building the Stack, step 4). "
            f"Apply it and rebuild: tools/apply_lbr_patches.sh {ws}, then press Start again")


def _site_package(prefix: Path) -> Optional[Path]:
    for pattern in (f"lib/python3*/site-packages/{PACKAGE}", f"local/lib/python3*/dist-packages/{PACKAGE}",
                    f"lib/python3*/dist-packages/{PACKAGE}"):
        found = sorted(prefix.glob(pattern))
        if found:
            return found[0]
    return None


def _config_files(repo: Path) -> List[Path]:
    """The checkout's config files that a build installs: the git-tracked ones, so a stray file (an editor's
    autosave or backup, a merge tool's .orig, a Windows :Zone.Identifier) cannot block Start. Without git:
    every file but dot-files and *~ backups."""
    config = repo / PACKAGE / "config"
    try:
        out = subprocess.run(["git", "-C", str(repo), "ls-files", "-z", "--", f"{PACKAGE}/config"],
                             capture_output=True, text=True, timeout=10)
        tracked = [repo / f for f in out.stdout.split("\0") if f] if out.returncode == 0 else []
    except (OSError, subprocess.SubprocessError):
        tracked = []
    if tracked:
        return sorted(f for f in tracked if f.is_file())
    return [f for f in sorted(config.rglob("*")) if f.is_file() and not f.name.endswith("~")
            and not any(part.startswith(".") for part in f.relative_to(config).parts)]


def _pairs(repo: Path, prefix: Path) -> List[Tuple[str, Path, Optional[Path]]]:
    """(name, the checkout's file, the installed file or None) for every file the launch runs or reads."""
    src = repo / PACKAGE
    out = [(f"orchestrators/{f.name}", f, prefix / "lib" / PACKAGE / f.name)
           for f in sorted((src / "orchestrators").glob("*.py"))]
    out += [(f"launch/{f.name}", f, prefix / "share" / PACKAGE / "launch" / f.name)
            for f in sorted((src / "launch").glob("*.py"))]
    # install(DIRECTORY config): the task YAMLs, CLIK postures and controller settings the launch reads.
    for f in _config_files(repo):
        rel = f.relative_to(src / "config")
        out.append((f"config/{rel.as_posix()}", f, prefix / "share" / PACKAGE / "config" / rel))
    site = _site_package(prefix)
    for f in sorted((src / PACKAGE).rglob("*.py")):
        rel = f.relative_to(src / PACKAGE)
        out.append((f"{PACKAGE}/{rel}", f, None if site is None else site / rel))
    return out


def differing(repo: Path, prefix: Path) -> List[str]:
    """The files whose installed copy is missing or differs from the checkout's."""
    bad = []
    for name, mine, inst in _pairs(repo, prefix):
        if inst is None or not inst.exists():
            bad.append(name)
        elif inst.resolve() != mine.resolve() and inst.read_bytes() != mine.read_bytes():
            bad.append(name)
    return bad


def problem(repo: Path) -> Optional[str]:
    """None if the installed sinthlab_bringup is this checkout's code; else why not, and what to do."""
    prefix = installed_prefix()
    ws = repo.parent.parent
    rebuild = f"cd {ws} && colcon build --symlink-install --packages-select {PACKAGE}, then restart the dashboard"
    if prefix is None:
        return f"{PACKAGE} is not in the sourced workspace (AMENT_PREFIX_PATH). Build it: {rebuild}."
    bad = differing(repo, prefix)
    if not bad:
        return None
    shown = ", ".join(bad[:4]) + (f" and {len(bad) - 4} more" if len(bad) > 4 else "")
    differs = (f"the arm would run the code and settings installed in {prefix}, which differ from this checkout "
               f"({repo}) in {len(bad)} file(s): {shown}.")
    own = {(ws / "install" / PACKAGE).resolve(), (ws / "install").resolve()}     # isolated or --merge-install
    if prefix.resolve() not in own:
        # Another workspace is first on AMENT_PREFIX_PATH: rebuilding this one would not change what runs.
        return (f"{differs} That install belongs to another workspace, sourced ahead of this one ({ws}), so "
                f"rebuilding here changes nothing. Start the dashboard from a new terminal (kuka), or run "
                f"source {ws}/install/setup.bash and then restart the dashboard (if {ws}/install/{PACKAGE} "
                f"is missing, build it first: cd {ws} && colcon build --symlink-install --packages-select "
                f"{PACKAGE}).")
    return f"{differs} Rebuild: {rebuild}."

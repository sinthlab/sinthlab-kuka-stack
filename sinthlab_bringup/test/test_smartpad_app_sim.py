"""The SmartPad app's keep-alive logic, run off the rig (sunrise_controller_code/sim/KeepAliveHarness.java).

Compiles LbrImpedanceControlServer.java against stand-ins for the Sunrise API (sim/stubs) and runs the harness:
the app's own code decides, the stand-ins record what it reports, moves and asks. Skipped where no JDK is
installed. The rig check still decides how the cabinet really behaves.
"""
import shutil
import subprocess
from pathlib import Path

import pytest

SUNRISE = Path(__file__).resolve().parents[2] / "sunrise_controller_code"


@pytest.mark.skipif(not (shutil.which("javac") and shutil.which("java")), reason="no JDK")
def test_keep_alive_harness(tmp_path):
    stubs = sorted(str(p) for p in (SUNRISE / "sim" / "stubs").rglob("*.java"))
    sources = [str(SUNRISE / "LbrImpedanceControlServer.java"), str(SUNRISE / "TtlPulser.java"),
               str(SUNRISE / "sim" / "KeepAliveHarness.java")]
    built = subprocess.run(["javac", "-nowarn", "-d", str(tmp_path), *stubs, *sources], capture_output=True, text=True)
    assert built.returncode == 0, built.stderr
    run = subprocess.run(["java", "-cp", str(tmp_path), "lbr_fri_ros2.KeepAliveHarness"],
                         capture_output=True, text=True, timeout=60)
    checks = [l for l in run.stdout.splitlines() if not l.startswith(("INFO ", "WARN ", "ERR "))]
    assert run.returncode == 0 and "ALL OK" in run.stdout, "\n".join(checks) + run.stderr

"""One reward-volume rule in both languages (review B7, duplication item 2): the Python one
(analysis/reward_calibration.volume_for, behind reward_volume.py, calibration.py and the CLI) and the page's
(static/juice.js profileVolume, behind app.js and calib.js) against one table of hand-worked cases,
golden/reward_volume_cases.json. The Node half is skipped where Node is not installed.

    python3 -m pytest sinthlab_bringup/test/test_reward_volume_cases.py
"""
import json
import shutil
import subprocess
from pathlib import Path

import pytest

import reward_calibration as rc
import reward_volume as rv

HERE = Path(__file__).resolve().parent
TABLE = json.loads((HERE / "golden" / "reward_volume_cases.json").read_text())
CASES = [pytest.param(c, id=f"{c['profile']}-{c['ms']}ms") for c in TABLE["cases"]]
JUICE = HERE.parents[1] / "experiment_ctrl_gui" / "static" / "juice.js"


def profile(name):
    return TABLE["profiles"][name]


@pytest.mark.parametrize("case", CASES)
def test_python(case):
    p = profile(case["profile"])
    assert rc.volume_for(p, case["ms"]) == pytest.approx(case["ul"], abs=0.01)
    assert rc.in_range(p, case["ms"]) is not case["extrapolated"]


@pytest.mark.parametrize("case", CASES)
def test_the_dashboard_python_reports_the_same(case):
    p = {**profile(case["profile"]), "gap_ms": 0}
    got = rv.volume_ml({"set": "t", "profiles": [p]}, case["ms"], p["burst"])
    assert got["ml"] == pytest.approx(case["ul"] / 1000, abs=0.0006)
    assert got["status"] == ("extrapolated" if case["extrapolated"] else "calibrated")


@pytest.mark.parametrize("case", [c for c in TABLE["cases"] if c["ul"] > 0], ids=lambda c: f"{c['profile']}-{c['ms']}ms")
def test_the_width_for_a_volume_inverts_it(case):
    assert rc.exact_width_for(profile(case["profile"]), case["ul"]) == pytest.approx(case["ms"], abs=0.01)


@pytest.mark.skipif(shutil.which("node") is None, reason="Node is not installed")
def test_javascript_gives_the_same_table():
    script = f"""
const {{ profileVolume, rewardVolumeFrom }} = require({json.dumps(str(JUICE))});
const t = {json.dumps(TABLE)};
console.log(JSON.stringify(t.cases.map((c) => {{
  const p = t.profiles[c.profile];
  return [profileVolume(p, c.ms), rewardVolumeFrom({{ set: "t", profiles: [p] }}, c.ms, p.burst)];
}})));
"""
    out = json.loads(subprocess.run(["node", "-e", script], check=True, capture_output=True, text=True).stdout)
    for case, (v, r) in zip(TABLE["cases"], out):
        label = f"{case['profile']} {case['ms']} ms"
        assert v["ul"] == pytest.approx(case["ul"], abs=0.01), label
        assert v["extrapolated"] is case["extrapolated"], label
        assert r["ml"] == pytest.approx(case["ul"] / 1000, abs=1e-5), label
        assert r["status"] == ("extrapolated" if case["extrapolated"] else "calibrated"), label

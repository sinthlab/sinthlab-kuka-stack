"""The dashboard's juice estimate (experiment_ctrl_gui/static/juice.js) and where it shows: the Juice tile and
the copied session notes (run_view.js renderRunSummary / renderMonitor), run under Node with a stand-in page.
Rows come from sidecars through trials.csv, as the dashboard reads them. Skipped where Node is not installed.

    python3 -m pytest sinthlab_bringup/test
"""
import json
import os
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from sinthlab_bringup.helpers import outcome_tables as ot

ROOT = Path(__file__).resolve().parents[2]
STATIC = ROOT / "experiment_ctrl_gui" / "static"

NODE = shutil.which("node")
pytestmark = pytest.mark.skipif(NODE is None, reason="Node is not installed")

# Loads the dashboard's scripts, in index.html's order, into one context with a stand-in page (every element accepts
# anything; nothing loads from the server; the trial text is trial_text.py's), then runs each case: {fn: "juice", d, cal} or {fn: "summary"/"monitor", d, key, cal}.
HARNESS = r"""
const fs = require("fs"), vm = require("vm");
process.on("unhandledRejection", () => {});
const els = new Map();
function element(sel) {
  const el = { innerHTML: "", textContent: "", value: "", title: "", dataset: {}, style: {}, children: [],
    classList: { add() {}, remove() {}, toggle() {}, contains() { return false; } },
    addEventListener() {}, setAttribute() {}, appendChild() {}, querySelector: (s) => element(sel + " " + s),
    querySelectorAll: () => [], closest: () => null, contains: () => false, focus() {}, close() {}, showModal() {} };
  return el;
}
const $el = (sel) => { if (!els.has(sel)) els.set(sel, element(sel)); return els.get(sel); };
const ctx = {
  console, URLSearchParams, Date, Math, JSON, Number, String, Array, Object, Set, Map, Promise, RegExp, Error,
  document: { querySelector: $el, querySelectorAll: () => [], addEventListener() {}, createElement: element,
              body: element("body"), activeElement: null },
  location: { search: "", pathname: "/", hostname: "localhost" },
  localStorage: { getItem: () => null, setItem() {}, removeItem() {} },
  navigator: {}, fetch: () => new Promise(() => {}), EventSource: class { close() {} },
  setInterval: () => 0, setTimeout: () => 0, clearTimeout() {}, clearInterval() {}, requestAnimationFrame() {},
  confirm: () => false, alert() {}, matchMedia: () => ({ matches: false }),
};
ctx.window = ctx; ctx.window.isSecureContext = false; ctx.window.addEventListener = () => {};
vm.createContext(ctx);
for (const f of JSON.parse(process.env.JUICE_SCRIPTS)) vm.runInContext(fs.readFileSync(process.env.JUICE_STATIC + "/" + f, "utf8"), ctx, { filename: f });
vm.runInContext(`S.text = ${process.env.JUICE_TEXT};`, ctx);
const cases = JSON.parse(fs.readFileSync(0, "utf8"));
const out = cases.map((c) => {
  ctx.__c = c;
  return vm.runInContext(`(() => {
    const c = __c; S.cal = c.cal; S.experiments = [{ key: c.key || "move_horizontal", label: "Task", paradigms: [] }];
    if (c.fn === "juice") { const j = juiceTotal(c.d, c.cal, 0); return { state: j.state, ml: j.ml, unsure: j.unsure, tile: juiceText(j), notes: juiceText(j, true) }; }
    const box = document.querySelector("#session-view");
    if (c.fn === "summary") renderRunSummary(c.d, c.key, c.d.rows);
    else { SV.view = "monitor"; SV.data = c.d; renderMonitor(); }
    const html = box.innerHTML;
    const tile = (html.match(/<div class="k">Juice<\\/div><div class="v">([^<]*)<\\/div>/) || [])[1];
    const copy = (html.match(/id="copy-summary" title="([^"]*)"/) || [])[1];
    return { tile, copy };
  })()`, ctx);
});
process.stdout.write(JSON.stringify(out));
"""


def page_scripts():
    """The dashboard's scripts, in the order index.html loads them."""
    return re.findall(r'<script src="([^"]+)"></script>', (STATIC / "index.html").read_text())


def run(cases):
    import trial_text
    got = subprocess.run([NODE, "-e", HARNESS], input=json.dumps(cases), capture_output=True, text=True, timeout=60,
                         env={**os.environ, "JUICE_STATIC": str(STATIC), "JUICE_SCRIPTS": json.dumps(page_scripts()),
                              "JUICE_TEXT": json.dumps(trial_text.served())})
    assert got.returncode == 0, got.stderr
    return json.loads(got.stdout)


def profile(burst, gap_ms=0, points=((20, 300.0), (50, 600.0))):
    """A fitted profile as /api/reward/calibration serves it: volume PER REWARD [uL] by pulse width [ms]."""
    (w0, v0), (w1, v1) = points
    slope = (v1 - v0) / (w1 - w0)
    return {"burst": burst, "gap_ms": gap_ms, "points": [list(p) for p in points], "slope_ul_per_ms": slope,
            "intercept_ul": v0 - slope * w0, "valid_width_ms": [w0, w1]}


# Calibrated for one-, two- and three-pulse rewards, as shipped (2026-11-23): 3 pulses of 30 ms = 1.2 mL.
CAL = {"set": "test", "profiles": [profile(1), profile(2, 100, ((20, 600.0), (50, 1200.0))),
                                   profile(3, 100, ((20, 900.0), (50, 1800.0)))]}


def table(tmp_path, rewards_by_trial, legacy=False):
    """trials.csv rows (as the server reads them) for trials with these `rewards` sidecar entries, each call in
    its own run folder. legacy: the columns as written before reward_bursts / reward_gap_ms existed."""
    folder = tmp_path / f"run{len(list(tmp_path.iterdir()))}"
    folder.mkdir()
    for k, rewards in enumerate(rewards_by_trial, 1):
        ev = [{"event": "trial_start", "t_wall": 1000.0 + 60 * k}, {"event": "cue_go", "t_wall": 1003.0 + 60 * k},
              {"event": "reach" if rewards else "reach_wrong", "arg": "left", "t_wall": 1005.0 + 60 * k},
              {"event": "trial_end", "t_wall": 1006.0 + 60 * k}]
        ot.append_trial(folder, {"experiment": "move_horizontal", "trial_index": k, "session_id": "s", "events": ev,
                                 "params": {"centre_out.target": "either"}, "rewards": rewards})
    rows = ot.read_trials(folder)
    if legacy:
        for r in rows:
            r.pop("reward_bursts"), r.pop("reward_gap_ms")
    return rows


def burst(count, ms=30, gap=100, **cut):
    return {"output": 4, "ms": ms, "count": count, "gap_ms": gap, **cut}


def juice(rows, cal=CAL):
    return run([{"fn": "juice", "d": {"rows": rows, "running": False}, "cal": cal}])[0]


def test_uncalibrated_bursts_are_unknown_not_zero(tmp_path):
    """The review's case: three four-pulse rewards (12 pulses) with calibration for 1-3 pulses only."""
    j = juice(table(tmp_path, [[burst(4)], [burst(4)], [burst(4)]]))
    assert (j["state"], j["ml"], j["tile"]) == ("unknown", None, "unknown")
    assert j["notes"] == "unknown (no calibration for 4-pulse rewards)"
    import reward_volume
    shipped = reward_volume.calibration()                      # the committed one, as the dashboard serves it
    if shipped is None or any(p["burst"] == 4 for p in shipped["profiles"]):
        pytest.skip("the committed calibration now covers 4-pulse rewards")
    assert juice(table(tmp_path, [[burst(4, ms=50)]] * 3), cal=shipped)["tile"] == "unknown"


def test_a_mixed_run_reports_a_labelled_calibrated_subtotal(tmp_path):
    j = juice(table(tmp_path, [[burst(3)], [burst(3)], [burst(4)]]))
    assert j["state"] == "subtotal" and j["ml"] == pytest.approx(2.4)
    assert j["tile"] == "≥ 2.40 mL"
    assert j["notes"] == "≥ 2.40 mL (calibrated subtotal: 2 of 3 rewards; no calibration for 4-pulse rewards)"


def test_a_valid_zero_needs_no_calibration(tmp_path):
    rows = table(tmp_path, [[], []])
    assert juice(rows)["tile"] == juice(rows, cal=None)["tile"] == "0 mL"
    assert juice([])["state"] == "none" and juice([])["tile"] == ""


def test_every_reward_calibrated_is_a_total_and_a_gap_unlike_the_calibration_is_approximate(tmp_path):
    j = juice(table(tmp_path, [[burst(3), burst(3)], [burst(1, gap=300)]]))     # 1.2 + 1.2 + 0.4
    assert (j["state"], j["unsure"], j["tile"]) == ("total", False, "2.80 mL") and j["notes"] == j["tile"]
    k = juice(table(tmp_path, [[burst(3, gap=300)]]))
    assert (k["state"], k["unsure"], k["tile"]) == ("total", True, "≈ 1.20 mL")       # calibrated at 100 ms


def test_older_tables_keep_their_pulse_counts(tmp_path):
    """trials.csv from before reward_bursts: each reward is the trial's mean burst, the gap not known."""
    rows = table(tmp_path, [[burst(3), burst(3)], [{"output": 4, "ms": 30}]], legacy=True)
    assert [(r["n_rewards"], r["reward_pulses"], r["reward_ms"]) for r in rows] == [("2", "6", "180"), ("1", "1", "30")]
    j = juice(rows)
    assert (j["state"], j["unsure"]) == ("total", False) and j["ml"] == pytest.approx(2.8)


def test_a_burst_cut_short_by_stop_counts_what_was_commanded(tmp_path):
    rows = table(tmp_path, [[burst(3), burst(3, issued=1, cancelled=2)]])
    assert (rows[0]["reward_bursts"], rows[0]["reward_pulses"]) == ("3/3 1/3", "4")
    j = juice(rows)
    assert j["state"] == "total" and j["ml"] == pytest.approx(1.2 + 0.4)


def test_the_volume_matches_the_python_estimate():
    import reward_volume
    got = run([{"fn": "juice", "d": {"rows": [{"n_rewards": "1", "reward_pulses": str(n), "reward_ms": str(n * w),
                                               "reward_bursts": f"{n}/{n}", "reward_gap_ms": "100"}]}, "cal": CAL}
               for n in (1, 2, 3) for w in (25, 45, 70)])
    want = [reward_volume.volume_ml(CAL, w, n, 100)["ml"] for n in (1, 2, 3) for w in (25, 45, 70)]
    assert [g["ml"] for g in got] == pytest.approx(want, abs=1e-3)


def test_the_tile_and_the_copied_notes(tmp_path):
    """renderRunSummary (a finished run) and renderMonitor (a running one), from the server's summary."""
    import run_summary
    mixed = table(tmp_path, [[burst(3)], [burst(3)], [burst(4)]])
    unknown = table(tmp_path, [[burst(4)], [burst(4)], [burst(4)]])
    zero = table(tmp_path, [[]])
    cases = []
    for rows in (mixed, unknown, zero):
        sm = run_summary.summarize(rows, "move_horizontal", "Move Horizontal", {})
        cases.append({"fn": "summary", "key": "move_horizontal", "cal": CAL, "d": {"rows": rows, "running": False, "summary": sm}})
    cases.append({"fn": "monitor", "key": "move_horizontal", "cal": CAL, "d": {"rows": unknown, "running": True}})
    got = run(cases)
    assert got[0]["tile"] == "≥ 2.40 mL"
    assert got[0]["copy"].endswith("juice ≥ 2.40 mL (calibrated subtotal: 2 of 3 rewards; no calibration for 4-pulse rewards)")
    assert got[1]["tile"] == "unknown" and got[1]["copy"].endswith("juice unknown (no calibration for 4-pulse rewards)")
    assert "0 mL" not in got[1]["copy"]
    assert got[2]["tile"] == "0 mL" and got[2]["copy"].endswith("juice 0 mL")
    assert got[3]["tile"] == "unknown"

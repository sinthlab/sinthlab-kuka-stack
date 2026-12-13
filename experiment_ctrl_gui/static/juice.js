// Juice: mL from the valve calibration (GET /api/reward/calibration; reward_volume.py does the same sums in
// Python). Pure functions of their arguments, loaded before app.js and calib.js, which pass the calibration in.
// sinthlab_bringup/test/test_juice_estimate.py runs them under Node.

// THE REWARD VOLUME for one profile and width: {ul, extrapolated}. The rule, and why it extrapolates rather than
// clamps, is analysis/reward_calibration.py's volume_for, which this mirrors line for line: the profile's model
// inside the calibrated widths (interp: segments between the per-width means; linear: the fitted line); outside,
// from the calibrated end along the fit's slope; never below 0. One table of cases
// (sinthlab_bringup/test/golden/reward_volume_cases.json) is checked against both.
function profileVolume(p, ms) {
  ms = Number(ms);
  if (ms <= 0) return { ul: 0, extrapolated: !(ms >= p.valid_width_ms[0] && ms <= p.valid_width_ms[1]) };   // no pulse
  const interp = (p.model || "interp") === "interp", pts = p.points, s = p.slope_ul_per_ms, c = p.intercept_ul;
  const [lo, hi] = p.valid_width_ms;
  const [w0, v0] = interp ? pts[0] : [lo, s * lo + c], [w1, v1] = interp ? pts[pts.length - 1] : [hi, s * hi + c];
  let ul;
  if (ms < w0) ul = v0 + s * (ms - w0);
  else if (ms > w1) ul = v1 + s * (ms - w1);
  else if (interp) {
    let i = 0;
    while (i < pts.length - 2 && ms > pts[i + 1][0]) i++;
    const [a, va] = pts[i], [b, vb] = pts[Math.min(i + 1, pts.length - 1)];
    ul = b === a ? va : va + (vb - va) * (ms - a) / (b - a);
  } else ul = s * ms + c;
  return { ul: Math.max(ul, 0), extrapolated: !(ms >= lo && ms <= hi) };
}

function fmtMl(v) { return v == null ? "–" : v === 0 ? "0 mL" : v >= 100 ? `${Math.round(v)} mL` : `${v.toFixed(v < 10 ? 2 : 1)} mL`; }

// One reward of `count` pulses of `ms`, `gap` ms apart: {ml, status: calibrated | extrapolated | none, note,
// gapDiffers}. A count with no profile has no estimate. gap null or undefined: not known, so not compared.
function rewardVolumeFrom(cal, ms, count = 1, gap = null) {
  const p = ((cal && cal.profiles) || []).find((x) => x.burst === Number(count));
  if (!p) return { ml: null, status: "none", note: cal && cal.set ? `no calibration for ${count} pulse(s)` : "no reward calibration" };
  const [lo, hi] = p.valid_width_ms;
  const { ul, extrapolated } = profileVolume(p, ms);
  const status = extrapolated ? "extrapolated" : "calibrated";
  let note = extrapolated ? `calibrated ${lo}–${hi} ms` : "";
  // A burst's volume depends on its gap too (the valve and the line refill between pulses): a different gap
  // than the calibration's is flagged.
  const gapDiffers = Number(count) > 1 && !!p.gap_ms && gap != null && gap !== "" && Number(gap) !== p.gap_ms;
  if (gapDiffers) note = [note, `calibrated with a ${p.gap_ms} ms gap`].filter(Boolean).join("; ");
  return { ml: ul / 1000, status, note, gapDiffers };
}

// A trials.csv row's rewards as bursts {pulses, ms, gap}: one per reward with a pulse commanded. Rows with
// reward_bursts ("3/3 1/3": commanded/scheduled per reward) give each burst as it went; older rows only
// totals, so every reward is taken as the trial's mean burst, with its gap unknown.
function rewardBursts(r) {
  const num = (x) => (x === "" || x == null ? NaN : Number(x));
  const nr = num(r.n_rewards) || 0, pulses = num(r.reward_pulses) || nr, ms = num(r.reward_ms) || 0;
  if (!pulses) return [];
  const width = ms / pulses;
  if (r.reward_bursts !== undefined && r.reward_bursts !== null) {
    const gap = Number.isFinite(num(r.reward_gap_ms)) ? num(r.reward_gap_ms) : null;
    return String(r.reward_bursts).split(/\s+/).filter(Boolean)
      .map((tok) => Number(tok.split("/")[0])).filter((k) => k > 0)
      .map((k) => ({ pulses: k, ms: width, gap }));
  }
  if (!nr) return [];
  return Array.from({ length: nr }, () => ({ pulses: Math.round(pulses / nr), ms: width, gap: null }));
}

// The run's juice from its trials.csv rows: {state, ml, unsure, rewards, known, missing, rate}.
//   none      no trials yet: nothing to say
//   zero      no reward commanded: 0 mL, calibration or not
//   unknown   rewards, none of them calibrated: no estimate
//   total     every reward estimated (unsure: extrapolated widths or a gap unlike the calibration's)
//   subtotal  only some estimated: ml is the calibrated part alone
// rate [mL/h] for a total only. `now` [Unix s] ends a running run's hour.
function juiceTotal(d, cal, now) {
  const rows = (d && d.rows) || [];
  if (!rows.length) return { state: "none", ml: null };
  let ml = 0, unsure = false, rewards = 0, known = 0;
  const missing = new Set();
  for (const r of rows) {
    for (const b of rewardBursts(r)) {
      rewards++;
      const v = rewardVolumeFrom(cal, b.ms, b.pulses, b.gap);
      if (v.ml == null) { missing.add(b.pulses); continue; }
      known++;
      ml += v.ml;
      if (v.status !== "calibrated" || v.gapDiffers) unsure = true;
    }
  }
  const out = { ml, unsure, rewards, known, missing: [...missing].sort((a, b) => a - b), rate: null };
  if (!rewards) return { ...out, state: "zero", ml: 0, unsure: false };
  if (!known) return { ...out, state: "unknown", ml: null };
  if (known < rewards) return { ...out, state: "subtotal" };
  const t0 = Number(rows[0].t_start), t1 = d.running ? now : Number(rows[rows.length - 1].t_end);
  const hours = (t1 - t0) / 3600;
  return { ...out, state: "total", rate: hours > 0.05 ? ml / hours : null };
}

// The juice as one value (a tile, the run bar), or with `long` the session notes' wording. "" for none.
function juiceText(j, long = false) {
  if (!j || j.state === "none") return "";
  const why = j.missing && j.missing.length ? `no calibration for ${j.missing.join(", ")}-pulse rewards` : "";
  if (j.state === "zero") return "0 mL";
  if (j.state === "unknown") return long ? `unknown (${why})` : "unknown";
  if (j.state === "subtotal") {
    return `≥ ${fmtMl(j.ml)}` + (long ? ` (${j.unsure ? "approximate " : ""}calibrated subtotal: ${j.known} of ${j.rewards} rewards; ${why})` : "");
  }
  return `${j.unsure ? "≈ " : ""}${fmtMl(j.ml)}`;
}

if (typeof module !== "undefined" && module.exports) module.exports = { fmtMl, profileVolume, rewardVolumeFrom, rewardBursts, juiceTotal, juiceText };

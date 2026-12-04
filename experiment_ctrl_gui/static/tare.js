// The standalone tare calibration (experiment_ctrl_gui/tare.py): the selected task's saved calibration, its age,
// and Calibrate, which runs the task's own launch alone with the chair empty. Shown only between runs, for the
// tasks that have the calibration (the free-move tasks). Uses app.js's S, $, esc, api, act and statusLive.
const TARE = { key: null, data: null, busy: false };

function tareIdle() {
  const a = S.app;
  return !!a && a.runner.state === "idle" && !statusLive() && !a.external;
}

function renderTare() {
  const card = $("#tare-card"), d = TARE.data;
  const show = !!(d && d.applies && TARE.key === S.selected && tareIdle());
  card.classList.toggle("hidden", !show);
  if (!show) return;
  const rec = d.record;
  let text;
  if (!d.enabled) text = `<span class="muted">off: each trial's quiet window measures it</span>`;
  else if (d.valid) text = `<span class="ok">${esc(rec.age)} old</span>`;
  else if (d.source === "here") text = `<span class="muted">measured at Start</span>`;
  else text = `<span class="warn">${rec ? `${esc(rec.age)} old, too old` : "none for this start pose"}</span>`
    + (d.source === "saved" ? ": Calibrate with the chair empty before Start" : ": Start will calibrate in the run");
  $("#tare-text").innerHTML = text;
  $("#tare-card").title = (rec ? `Measured ${rec.measured_at} by ${rec.by}: tare ${rec.tare_n.join(", ")} N. ` : "")
    + `Valid ${d.max_age_h} h, under ${d.profile}.`
    + (d.shared_with.length ? ` Also serves ${d.shared_with.join(", ")}.` : "");
  $("#btn-calibrate").disabled = TARE.busy || !d.enabled;
}

async function refreshTare() {
  const key = S.selected;
  if (!key || !tareIdle()) { renderTare(); return; }
  try {
    TARE.data = await api(`/api/tare?exp=${encodeURIComponent(key)}`);
    TARE.key = key;
  } catch { TARE.data = null; }
  renderTare();
}

$("#btn-calibrate").onclick = async () => {
  const label = (S.experiments.find((e) => e.key === S.selected) || {}).label || S.selected;
  if (!confirm(`Calibrate the tare at ${label}'s start pose?\n\nThe chair must be empty. Start the SmartPad app with this task selected first. The arm moves to the start pose, holds still for about 4 s untouched, parks, and the launch ends by itself.`)) return;
  TARE.busy = true; renderTare();
  await act(() => api("/api/tare/calibrate", { experiment: S.selected }), "Calibrating");
  TARE.busy = false; refreshTare();
};

setInterval(refreshTare, 3000);
refreshTare();

"use strict";
// The session card: which view it shows (Run or Session history) and fetching what that view needs.

// Run monitor (mock-up D): this run's trials.csv as it grows, or the last run between runs.
// Today vs recent (mock-up E): the selected experiment's key settings across the subject's last sessions
// (sessions.csv), today's values beside them, and the last session at a glance.

const SV = { view: null, userView: false, data: null, hist: null, lastTrial: null, lastFetch: 0, busy: false };

function sessionKey() { return runningKey() || S.selected; }
function pct(n, d) { return d ? `${Math.round(100 * n / d)}%` : "–"; }
const num = (v) => (v === "" || v == null ? NaN : Number(v));

function chooseSessionView() {
  // Run while a run goes, and after it ends (SV.ranKey) until another task or tab is chosen; else history.
  if (!SV.userView) SV.view = runningKey() || SV.ranKey === sessionKey() || sessionKey() === "reach_map" ? "monitor" : "history";
  document.querySelectorAll(".session-card .tab").forEach((t) => {
    const on = t.dataset.view === SV.view;
    t.classList.toggle("active", on); t.setAttribute("aria-selected", String(on));
  });
}

async function refreshSession(force = false) {
  chooseSessionView();
  const key = sessionKey();
  if (!key || SV.busy) return;
  const now = Date.now();
  if (!force && now - SV.lastFetch < 1500) return;
  SV.busy = true; SV.lastFetch = now;
  try {
    const rk = runningKey();
    if (rk && !(SV.view === "monitor" && key !== "reach_map")) SV.data = await api(`/api/run/trials?exp=${encodeURIComponent(rk)}`);
    if (SV.view === "monitor" && key === "reach_map") SV.map = await api("/api/reach_map");
    else if (SV.view === "monitor") SV.data = await api(`/api/run/trials?exp=${encodeURIComponent(key)}`);
    else {
      const hist = await api(`/api/history?exp=${encodeURIComponent(key)}&subject=${encodeURIComponent(histSubject())}`);
      if (!force && JSON.stringify(hist) === JSON.stringify(SV.hist)) return;
      SV.hist = hist;
    }
  } catch (e) { /* shown as empty */ }
  finally { SV.busy = false; }
  SV.juice = runningKey() && SV.data ? juiceOf(SV.data) : null;
  renderRunStats();
  renderSession();
}

// Called on every status update: refetch the trials when a trial ends.
function sessionOnState() {
  const s = statusLive(), rk = runningKey();
  if (rk !== SV.runKey) {                  // a run started or ended: back to the default view, which is Run
    if (rk || SV.runKey) SV.userView = false;
    if (SV.runKey && !rk) SV.ranKey = SV.runKey;
    SV.runKey = rk;
  }
  const t = s ? `${s.experiment}:${s.trial}:${["trial_end", "recover_start"].includes(s.phase)}` : null;
  const viewWas = SV.view;
  chooseSessionView();
  if (t !== SV.lastTrial || SV.view !== viewWas) {
    SV.lastTrial = t; refreshSession(true);
    setTimeout(() => refreshSession(true), 2500);   // again once the finished trial's row is written
  }
  // While a run goes, keep its progress current (a trial's row is written as it ends).
  else if (rk && Date.now() - SV.lastFetch > 4000) refreshSession(true);
  else if (!rk && SV.view === "history" && Date.now() - SV.lastFetch > 5000 &&
           document.activeElement?.id !== "hist-subject") refreshSession();
}

function renderSession() {
  if (SV.view === "monitor" && sessionKey() === "reach_map") renderReachMap();
  else if (SV.view === "monitor") renderMonitor(); else renderHistory();
}

document.querySelectorAll(".session-card .tab").forEach((t) => t.onclick = () => {
  SV.view = t.dataset.view; SV.userView = true; refreshSession(true);
});

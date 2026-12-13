"use strict";
// The log drawer and the one-line log bar at the bottom.

// ---------------------------------------------------------------- log
function levelShown(l) {
  if (S.logLevel === "all") return true;
  if (S.logLevel === "warn") return l === "warn" || l === "error";
  if (S.logLevel === "error") return l === "error";
  if (S.logLevel === "gui") return l === "gui" || l === "cmd";
  return true;
}
function logEl(e) {
  const div = document.createElement("div");
  div.className = `l ${e.level}`;
  const d = new Date(e.t * 1000);
  let text = esc(e.text);
  if (S.logFilter) {
    const re = new RegExp(S.logFilter.replace(/[.*+?^${}()|[\]\\]/g, "\\$&"), "gi");
    text = text.replace(re, (m) => `<mark>${m}</mark>`);
  }
  div.innerHTML = `<span class="ts">${d.toLocaleTimeString([], { hour12: false })}</span>${text}`;
  return div;
}
function logMatches(e) { return levelShown(e.level) && (!S.logFilter || e.text.toLowerCase().includes(S.logFilter.toLowerCase())); }
function logStrip(e) {
  const last = $("#log-last"); if (!last) return;
  last.className = `log-last ${e.level}`;
  last.textContent = `${new Date(e.t * 1000).toLocaleTimeString([], { hour12: false })}  ${e.text}`;
  if ((e.level === "warn" || e.level === "error") && $("#log-drawer").classList.contains("hidden")) {
    S.warnCount++;
  }
  const w = $("#log-warns"); w.textContent = `Warnings ${S.warnCount}`; w.classList.toggle("has", S.warnCount > 0);
}
function openLog(open = true, level = null) {
  const d = $("#log-drawer");
  d.classList.toggle("hidden", !open);
  $("#log-toggle").textContent = open ? "Close log ▾" : "Open log ▴";
  if (level) document.querySelector(`#log-levels button[data-level="${level}"]`)?.click();
  if (open) { S.warnCount = 0; $("#log-warns").textContent = "Warnings 0"; $("#log-warns").classList.remove("has"); const b = $("#log"); b.scrollTop = b.scrollHeight; }
}
function appendLog(e) {
  if (e.seq <= S.lastSeq) return;
  S.lastSeq = e.seq;
  S.logs.push(e); if (S.logs.length > 5000) S.logs.shift();
  logStrip(e);
  if (!logMatches(e)) return;
  const box = $("#log");
  box.appendChild(logEl(e));
  while (box.children.length > 3000) box.firstChild.remove();
  if ($("#log-follow").checked) box.scrollTop = box.scrollHeight;
}
function rerenderLog() {
  const box = $("#log"); box.innerHTML = "";
  const frag = document.createDocumentFragment();
  S.logs.filter(logMatches).slice(-3000).forEach((e) => frag.appendChild(logEl(e)));
  box.appendChild(frag);
  if ($("#log-follow").checked) box.scrollTop = box.scrollHeight;
}

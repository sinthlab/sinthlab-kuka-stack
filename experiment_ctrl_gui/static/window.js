"use strict";
// Which dashboard this is, on every page: kuka test and kuka main look the same without an address bar, so a
// dashboard that is not main's says so in a banner and in the window title (the icon is server.py's, /icon.svg).
// Also what the app window needs (app_window.py): the event stream that tells the server it is open, and the live
// view in a window of its own.

// The browser calls an app window "standalone". The server notes these streams, so a restart finds the window that
// is already open instead of opening a second one (server.py open_when_needed).
const EVENTS_URL = matchMedia("(display-mode: standalone)").matches ? "/api/events?window=1" : "/api/events";
const PAGE_TITLE = document.title;
let serverId = null;

// Called at load, and with `reload` each time the event stream connects: a page left open over a restart (another
// branch, perhaps) reloads, so it never runs the old branch's scripts against the new server.
async function checkServer(reload = false) {
  let s;
  try {
    const r = await fetch("/api/server", { cache: "no-store" });
    if (!r.ok) return;
    s = await r.json();
  } catch { return; }       // the next connection asks again
  if (reload && serverId !== null && s.id !== serverId) { location.reload(); return; }
  serverId = s.id;
  const name = s.target && s.target !== "main" ? s.target.toUpperCase() : "";
  document.title = name ? `${name} ${s.branch} · ${PAGE_TITLE}` : PAGE_TITLE;
  let bar = document.getElementById("target-bar");
  if (!name) { if (bar) bar.remove(); return; }
  if (!bar) {
    bar = document.createElement("div");
    bar.id = "target-bar"; bar.className = "target-bar";
    bar.append(document.createElement("strong"), document.createElement("span"), document.createElement("span"));
    document.body.prepend(bar);
  }
  bar.children[0].textContent = name;
  bar.children[1].textContent = s.branch;
  bar.children[2].textContent = `Recordings go to ${s.data}`;
}

// A link with data-window opens in a small window, the same one each time. Where that is blocked it stays a link.
document.addEventListener("click", (ev) => {
  const a = ev.target.closest("a[data-window]");
  if (!a || ev.ctrlKey || ev.metaKey || ev.shiftKey) return;
  const w = window.open(a.href, a.dataset.window, "popup,width=1100,height=720");
  if (w) { ev.preventDefault(); w.focus(); }
});

checkServer();

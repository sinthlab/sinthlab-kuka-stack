"use strict";
// What every page shares: talking to server.py, escaping text for HTML, and the toasts. Loaded first by each page.

const $ = (s, el = document) => el.querySelector(s);
const esc = (s) => String(s ?? "").replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

// Every POST carries this header: server.py refuses a POST without it (another site's form cannot send it).
const POST_HEADERS = { "Content-Type": "application/json", "X-Experiment-Ctrl": "1" };

// GET `path`, or with a `body` POST it as JSON. The answer as JSON; a failed request (an HTTP error) throws the
// server's message. For the answers that report a failure themselves ({ok: false, text}: the board, the TTL
// outputs, the cabinet check), which the page shows as it is.
async function request(path, body) {
  const r = await fetch(path, body === undefined ? {} : { method: "POST", headers: POST_HEADERS, body: JSON.stringify(body) });
  const data = await r.json().catch(() => ({}));
  if (!r.ok) throw new Error(data.error || `${r.status} ${r.statusText}`);
  return data;
}

// As request, and an answer with ok: false throws too.
async function api(path, body) {
  const data = await request(path, body);
  if (data.ok === false) throw new Error(data.error || "request failed");
  return data;
}

function toast(msg, kind = "") {
  const t = document.createElement("div");
  t.className = `toast ${kind}`;
  t.textContent = msg;
  $("#toasts").appendChild(t);
  setTimeout(() => t.remove(), kind === "err" ? 9000 : 4000);
}

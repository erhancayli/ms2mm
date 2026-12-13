// SPDX-License-Identifier: MIT
// Copyright (c) 2026 Erhan Çaylı
//
// ms2mm web: the operator panel, one self-contained page (no external files,
// fonts or libraries, so it works on an offline target).
#include "web.hpp"

namespace ms2mm::app {

namespace {

const char kPage[] = R"ms2mm(<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>ms2mm · every millisecond is a millimeter</title>
<style>
:root{
  --bg:#0d1014; --card:#151a20; --line:#242b34; --text:#e7ebf0; --muted:#8a95a3;
  --green:#2fbf71; --yellow:#f2c94c; --red:#eb5757; --fail:#ff7a3d; --blue:#4ea1ff;
  --steel:#c9d1db; --mono:ui-monospace,SFMono-Regular,Menlo,Consolas,monospace;
}
*{box-sizing:border-box}
html,body{margin:0;height:100%;background:var(--bg);color:var(--text);
  font:14px/1.4 system-ui,-apple-system,"Segoe UI",Roboto,sans-serif}
body{display:grid;grid-template-rows:auto 1fr auto;min-height:100vh;user-select:none;-webkit-user-select:none}
header{display:flex;align-items:center;gap:16px;padding:10px 18px;border-bottom:1px solid var(--line)}
header h1{margin:0;font-size:20px;letter-spacing:.5px}
header .tag{color:var(--muted);font-size:14px}
.chips{margin-left:auto;display:flex;gap:8px;flex-wrap:wrap}
.chip{border:1px solid var(--line);border-radius:999px;padding:3px 10px;font-size:12px;color:var(--muted)}
.chip b{color:var(--text);font-weight:600}
main{display:grid;grid-template-columns:minmax(0,1fr) 400px;gap:14px;padding:14px 18px;min-height:0}
.card{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:12px 14px}
.card h2{margin:0 0 8px;font-size:12px;font-weight:600;letter-spacing:.8px;text-transform:uppercase;color:var(--muted)}
#view{position:relative;padding:0;overflow:hidden;min-height:420px}
#cv{width:100%;height:100%;display:block;cursor:crosshair;touch-action:none}
.legend{position:absolute;left:12px;bottom:10px;font-size:12px;color:var(--muted);line-height:1.6;
  background:rgba(13,16,20,.72);padding:6px 10px;border-radius:8px}
.sw{display:inline-block;width:10px;height:10px;border-radius:2px;margin-right:6px;vertical-align:-1px}
.hint{position:absolute;right:12px;bottom:10px;font-size:12px;color:var(--muted);
  background:rgba(13,16,20,.72);padding:6px 10px;border-radius:8px}
.tools{position:absolute;left:10px;right:10px;top:10px;display:flex;flex-wrap:wrap;gap:8px 14px;
  pointer-events:none}
.grp{display:flex;align-items:center;flex-wrap:wrap;gap:6px;background:rgba(13,16,20,.78);
  border:1px solid var(--line);border-radius:9px;padding:5px 8px;pointer-events:auto}
.grp .lbl{margin:0 2px 0 0}
#scen{display:contents}
#banner{position:absolute;left:50%;bottom:56px;transform:translateX(-50%);padding:6px 14px;border-radius:8px;
  font-weight:600;display:none;background:var(--fail);color:#1a0d05}
#nodata{position:absolute;inset:0;display:none;align-items:center;justify-content:center;
  background:rgba(13,16,20,.8);font-size:16px;color:var(--muted)}
aside{display:flex;flex-direction:column;gap:10px;min-height:0;overflow:auto}
#zone{font-size:26px;font-weight:700;letter-spacing:.5px}
#zonesub{color:var(--muted);margin-top:2px}
.bar{position:relative;height:12px;border-radius:6px;background:#0f1318;border:1px solid var(--line);margin-top:10px}
.bar i{position:absolute;left:0;top:0;bottom:0;border-radius:6px;background:var(--steel)}
.bar u{position:absolute;top:-4px;bottom:-4px;width:2px;background:var(--text)}
.row{display:flex;justify-content:space-between;gap:10px;margin-top:4px}
.row>span:first-child{color:var(--muted)}
.mono{font-family:var(--mono);font-size:13px}
.eq{font-family:var(--mono);font-size:13px;line-height:1.7;white-space:pre}
.big{font-size:18px;font-weight:700}
.ok{color:var(--green)} .bad{color:var(--red)} .warn{color:var(--yellow)} .fs{color:var(--fail)}
table{width:100%;border-collapse:collapse;font-size:13px}
td{padding:3px 0;border-bottom:1px solid var(--line)}
td.r{text-align:right}
.btns{display:flex;flex-wrap:wrap;gap:6px;margin-top:6px}
button{background:#1d232b;color:var(--text);border:1px solid #2c3440;border-radius:7px;padding:4px 9px;
  font:inherit;font-size:12.5px;cursor:pointer}
button:hover{border-color:#4a5566}
button.on{background:#27313d;border-color:var(--blue);color:#fff}
.lbl{color:var(--muted);font-size:12px}
#events{font-family:var(--mono);font-size:12px;color:var(--muted);white-space:pre;overflow:hidden}
footer{padding:8px 18px;border-top:1px solid var(--line);color:var(--muted);font-size:12px;display:flex;gap:16px}
footer b{color:var(--text)}
</style>
</head>
<body>
<header>
  <h1>ms2mm</h1>
  <span class="tag">every millisecond is a millimeter · cobot safety guardian (simulation)</span>
  <div class="chips">
    <span class="chip">priorities <b id="c-mode">–</b></span>
    <span class="chip">AI-like load <b id="c-load">–</b></span>
    <span class="chip">budget profile <b id="c-prof">–</b></span>
  </div>
</header>
<main>
  <section class="card" id="view">
    <canvas id="cv"></canvas>
    <div class="tools">
      <div class="grp"><span class="lbl">scenario</span><span id="scen"></span>
        <button data-ctl="home">walk out</button><button data-ctl="stop">stop here</button></div>
      <div class="grp"><span class="lbl">safety-chain priorities</span>
        <button id="m-correct" data-ctl="mode" data-a="correct">correct (above load)</button>
        <button id="m-naive" data-ctl="mode" data-a="naive">naive (below load)</button></div>
      <div class="grp"><span class="lbl">AI-like load</span>
        <button id="l-on" data-ctl="load" data-a="on">on</button>
        <button id="l-off" data-ctl="load" data-a="off">off</button>
        <button data-ctl="reset" title="operator reset">reset</button></div>
    </div>
    <div id="banner"></div>
    <div class="legend">
      <div><span class="sw" style="background:var(--red)"></span>protective distance S<sub>p</sub>: the robot must be stopped when the person is inside</div>
      <div><span class="sw" style="background:var(--yellow)"></span>S<sub>p</sub> + warning margin: the robot slows down</div>
    </div>
    <div class="hint">click or drag to move the person (walks at up to <span id="vmax">1.6</span> m/s)</div>
    <div id="nodata">waiting for data from the target…</div>
  </section>
  <aside>
    <div class="card">
      <h2>Safety decision</h2>
      <div id="zone">–</div>
      <div id="zonesub">–</div>
      <div class="bar"><i id="spd"></i><u id="alw"></u></div>
      <div class="row"><span>robot speed (allowed)</span><span id="spdtxt" class="mono">–</span></div>
    </div>
    <div class="card">
      <h2>Protective separation distance</h2>
      <div class="eq" id="eq">–</div>
      <div class="row"><span>separation now</span><span id="sep" class="mono">–</span></div>
      <div class="row"><span>each extra millisecond of reaction</span><span id="mmms" class="mono">–</span></div>
    </div>
    <div class="card">
      <h2>Reaction budget (design values)</h2>
      <div class="mono" id="budget">–</div>
      <div class="row"><span>last 10 s</span><span id="b10" class="big">–</span></div>
      <div class="row"><span>missed since the guardian started</span><span id="btot" class="mono">–</span></div>
    </div>
    <div class="card">
      <h2>Processes</h2>
      <table id="procs"></table>
    </div>
    <div class="card">
      <h2>Cell</h2>
      <div class="row"><span>boxes placed</span><span id="boxes" class="big">–</span></div>
      <div class="row"><span>protective stops</span><span id="pstops" class="mono">–</span></div>
      <div class="row"><span>fail-safe stops (guardian / robot)</span><span id="fstops" class="mono">–</span></div>
      <div class="row"><span>contact while moving</span><span id="contact" class="mono">–</span></div>
    </div>
    <div class="card">
      <h2>Events</h2>
      <div id="events">–</div>
    </div>
  </aside>
</main>
<footer>
  <span><b>Research prototype in simulation.</b> Not a safety product. Do not use to protect people.</span>
  <span style="margin-left:auto">design values and counts only · no measured timing is shown</span>
</footer>
<script>
"use strict";
const $ = id => document.getElementById(id);
const cv = $("cv"), ctx = cv.getContext("2d");
const off = document.createElement("canvas"), octx = off.getContext("2d");
const B = {x0: -2.9, x1: 2.9, y0: -0.85, y1: 3.95};   // floor area shown, metres
const css = n => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
const C = {green: css("--green"), yellow: css("--yellow"), red: css("--red"), fail: css("--fail"),
           blue: css("--blue"), steel: css("--steel"), line: "#1e252e", muted: css("--muted")};
let cell = null, st = null, lastData = 0, hist = [], target = null, dragging = false, lastSend = 0;
let view = {s: 1, ox: 0, oy: 0, dpr: 1, w: 0, h: 0};
const disp = {q1: 0, q2: 0, px: 0, py: 0, sp: 0, init: false};

// ---------------------------------------------------------------- data
async function getCell() {
  try { cell = await (await fetch("/api/cell", {cache: "no-store"})).json(); }
  catch (e) { setTimeout(getCell, 1000); return; }
  $("vmax").textContent = cell.person_max_speed.toFixed(1);
  const sc = $("scen"); sc.textContent = "";
  for (const s of cell.scenarios) {
    const b = document.createElement("button");
    b.textContent = s.id; b.title = s.title;
    b.onclick = () => ctl("scenario", s.id);
    sc.appendChild(b);
  }
}
async function poll() {
  try {
    const r = await fetch("/api/status", {cache: "no-store"});
    st = await r.json(); lastData = performance.now(); update();
  } catch (e) { /* the overlay shows the gap */ }
  setTimeout(poll, 100);
}
async function ctl(what, a, b) {
  const q = new URLSearchParams({what});
  if (a !== undefined) q.set("a", a);
  if (b !== undefined) q.set("b", b);
  try { await fetch("/api/ctl?" + q.toString(), {method: "POST", headers: {"X-ms2mm": "1"}}); }
  catch (e) {}
}
document.querySelectorAll("button[data-ctl]").forEach(b =>
  b.addEventListener("click", () => {
    if (b.dataset.ctl === "home" || b.dataset.ctl === "stop") target = null;
    ctl(b.dataset.ctl, b.dataset.a);
  }));

// ------------------------------------------------------------- panel text
const fx = (v, n = 2) => (v === null || v === undefined || !isFinite(v)) ? "–" : v.toFixed(n);
const pct = v => fx(v * 100, 0) + " %";
function zoneOf(s) {
  if (!s.guardian || !s.guardian.alive || (s.robot && s.robot.failsafe)) return "fail-safe";
  return s.guardian.zone;
}
function update() {
  const s = st;
  $("c-mode").textContent = s.mode;
  $("c-load").textContent = s.load ? "on" : "off";
  $("c-prof").textContent = s.budget.profile;
  $("m-correct").classList.toggle("on", s.mode === "correct");
  $("m-naive").classList.toggle("on", s.mode === "naive");
  $("l-on").classList.toggle("on", s.load);
  $("l-off").classList.toggle("on", !s.load);

  const z = zoneOf(s), g = s.guardian, r = s.robot;
  const zt = {green: ["GREEN", "full speed", C.green], yellow: ["YELLOW", "reduced speed", C.yellow],
              red: ["RED", "protective stop", C.red], "fail-safe": ["FAIL-SAFE", "safe stop (simulation)", C.fail]}[z]
           || ["–", "", C.muted];
  $("zone").textContent = zt[0]; $("zone").style.color = zt[2];
  const causeText = {separation: "the person is inside S_p",
                     "speed floor": "too close to keep moving usefully",
                     "reaction budget": "information older than the reaction budget",
                     "start-up": "start-up check"};
  let sub = zt[1];
  if (g && z !== "green" && g.cause !== "none") sub += " · " + (causeText[g.cause] || g.cause);
  if (!g || !g.alive) sub = "guardian not running: the robot stops on its own";
  $("zonesub").textContent = sub;

  const banner = $("banner");
  if (!g || !g.alive) { banner.textContent = "guardian not running · robot holds a fail-safe stop"; banner.style.display = "block"; }
  else banner.style.display = "none";

  const stopped = z === "red" || z === "fail-safe";
  if (r) {
    $("spd").style.width = Math.max(0, Math.min(1, r.speed)) * 100 + "%";
    $("spd").style.background = zt[2];
    $("spdtxt").textContent = stopped
        ? pct(r.speed) + " · held until clear (S_p + " + fx(cell ? cell.restart_hysteresis : 0.1) + " m)"
        : pct(r.speed) + (g ? " (" + pct(g.allowed) + ")" : "");
    $("boxes").textContent = r.boxes;
    $("contact").innerHTML = r.contact_while_moving === 0 ? '<span class="ok">never</span>'
                                                         : '<span class="bad">' + r.contact_while_moving + "</span>";
  }
  if (g) {
    $("alw").style.display = stopped ? "none" : "block";
    $("alw").style.left = "calc(" + Math.max(0, Math.min(1, g.allowed)) * 100 + "% - 1px)";
    $("eq").textContent =
      "S_p = v_h(T_r+T_s) + v_r·T_r + S_s + C+Z\n" +
      "    = " + fx(g.s_h) + " + " + fx(g.s_r) + " + " + fx(g.s_s) + " + " + fx(g.c_z) + "\n" +
      "    = " + fx(g.s_p) + " m   (" + g.approach + " rule, v_h " + fx(g.v_h, 1) + " m/s)";
    $("sep").textContent = g.clearance >= 0 ? fx(g.clearance) + " m" : "–";
    $("mmms").textContent = "+" + fx(g.mm_per_ms, 1) + " mm";
    $("pstops").textContent = g.protective_stops;
    $("fstops").textContent = g.failsafe_stops + " / " + (r ? r.failsafe_stops : "–");
    $("btot").textContent = g.budget_misses;
    const now = performance.now();
    if (hist.length && g.budget_misses < hist[hist.length - 1].m) hist = [];   // guardian restarted
    hist.push({t: now, m: g.budget_misses});
    while (hist.length > 1 && hist[1].t <= now - 10000) hist.shift();
    const d = g.budget_misses - hist[0].m;
    $("b10").innerHTML = d === 0 ? '<span class="ok">kept ✓</span>'
                                 : '<span class="bad">missed ✗ (' + d + ")</span>";
  }
  const b = s.budget;
  $("budget").textContent = "detect " + b.detect_ms + " + decide " + b.decide_ms + " + robot " +
                            b.robot_ms + " = T_r " + b.t_r_ms + " ms";

  const order = ["scanner", "guardian", "robot", "supervisor", "load", "web", "hub"];
  const load = s.roles.find(x => x.name === "load");
  let rows = "<tr><td>process</td><td class='r'>priority</td><td class='r'>state</td><td class='r'>restarts</td></tr>";
  for (const name of order) {
    const p = s.roles.find(x => x.name === name);
    if (!p) continue;
    let tag = "";
    if ((name === "scanner" || name === "guardian") && load)
      tag = p.priority > load.priority ? ' <span class="ok">▲ above load</span>' : ' <span class="bad">▼ below load</span>';
    const state = !p.running ? '<span class="bad">gone</span>' : p.alive ? '<span class="ok">ok</span>' : '<span class="warn">silent</span>';
    rows += "<tr><td>" + name + tag + "</td><td class='r mono'>" + p.priority + "</td><td class='r'>" + state +
            "</td><td class='r mono'>" + p.restarts + "</td></tr>";
  }
  $("procs").innerHTML = rows;
  $("events").textContent = s.events.slice(-8).join("\n") || "–";
}

// ---------------------------------------------------------------- drawing
function fit() {
  const dpr = window.devicePixelRatio || 1;
  const w = cv.clientWidth, h = cv.clientHeight;
  if (w === view.w && h === view.h && dpr === view.dpr) return;
  cv.width = off.width = Math.round(w * dpr);
  cv.height = off.height = Math.round(h * dpr);
  const s = Math.min(w / (B.x1 - B.x0), h / (B.y1 - B.y0));
  view = {s, dpr, w, h, ox: (w - s * (B.x1 - B.x0)) / 2, oy: (h - s * (B.y1 - B.y0)) / 2};
}
const X = x => view.ox + (x - B.x0) * view.s;
const Y = y => view.oy + (B.y1 - y) * view.s;
const toWorld = (px, py) => ({x: B.x0 + (px - view.ox) / view.s, y: B.y1 - (py - view.oy) / view.s});

function links(q1, q2) {
  const a = cell.arm, b = {x: a.base[0], y: a.base[1]};
  const e = {x: b.x + a.l1 * Math.cos(q1), y: b.y + a.l1 * Math.sin(q1)};
  const t = {x: e.x + a.l2 * Math.cos(q1 + q2), y: e.y + a.l2 * Math.sin(q1 + q2)};
  return [b, e, t];
}
function capsules(c, pts, rPx) {
  c.lineWidth = Math.max(1, 2 * rPx); c.lineCap = "round"; c.lineJoin = "round";
  c.beginPath(); c.moveTo(X(pts[0].x), Y(pts[0].y));
  c.lineTo(X(pts[1].x), Y(pts[1].y)); c.lineTo(X(pts[2].x), Y(pts[2].y)); c.stroke();
}
// A band around the arm: filled union of the two link capsules plus a crisp outline.
function band(pts, R, color, fillAlpha) {
  const rPx = R * view.s;
  octx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  octx.clearRect(0, 0, view.w, view.h);
  octx.globalCompositeOperation = "source-over";
  octx.strokeStyle = color; capsules(octx, pts, rPx);
  ctx.save(); ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.globalAlpha = fillAlpha; ctx.drawImage(off, 0, 0); ctx.restore();
  octx.clearRect(0, 0, view.w, view.h);
  capsules(octx, pts, rPx + 1);
  octx.globalCompositeOperation = "destination-out"; capsules(octx, pts, rPx - 1);
  octx.globalCompositeOperation = "source-over";
  ctx.save(); ctx.setTransform(1, 0, 0, 1, 0, 0); ctx.globalAlpha = 0.95; ctx.drawImage(off, 0, 0); ctx.restore();
}
function angleTo(cur, want) { let d = want - cur; while (d > Math.PI) d -= 2 * Math.PI; while (d < -Math.PI) d += 2 * Math.PI; return d; }

let lastFrame = performance.now();
function frame(now) {
  requestAnimationFrame(frame);
  fit();
  const dt = Math.min(0.1, (now - lastFrame) / 1000); lastFrame = now;
  ctx.setTransform(view.dpr, 0, 0, view.dpr, 0, 0);
  ctx.clearRect(0, 0, view.w, view.h);
  $("nodata").style.display = (!st || now - lastData > 1500) ? "flex" : "none";
  if (!cell) return;

  // grid, 0.5 m
  ctx.strokeStyle = C.line; ctx.lineWidth = 1;
  for (let x = Math.ceil(B.x0 * 2) / 2; x <= B.x1; x += 0.5) { ctx.beginPath(); ctx.moveTo(X(x), Y(B.y0)); ctx.lineTo(X(x), Y(B.y1)); ctx.stroke(); }
  for (let y = Math.ceil(B.y0 * 2) / 2; y <= B.y1; y += 0.5) { ctx.beginPath(); ctx.moveTo(X(B.x0), Y(y)); ctx.lineTo(X(B.x1), Y(y)); ctx.stroke(); }
  ctx.fillStyle = C.muted; ctx.font = "11px system-ui,sans-serif";
  ctx.fillText("1 m", X(B.x0) + 6, Y(B.y0 + 1) - 4);
  ctx.strokeStyle = C.muted; ctx.beginPath(); ctx.moveTo(X(B.x0) + 6, Y(B.y0 + 1) + 2); ctx.lineTo(X(B.x0 + 1) + 6, Y(B.y0 + 1) + 2); ctx.stroke();

  if (!st || !st.robot) return;
  const r = st.robot, g = st.guardian;
  // smooth the 10 Hz updates for a calm picture
  const k = 1 - Math.exp(-dt / 0.06);
  if (!disp.init) { disp.q1 = r.q1; disp.q2 = r.q2; disp.px = r.person.x; disp.py = r.person.y; disp.sp = g ? g.s_p : 0; disp.init = true; }
  disp.q1 += angleTo(disp.q1, r.q1) * k; disp.q2 += angleTo(disp.q2, r.q2) * k;
  disp.px += (r.person.x - disp.px) * k; disp.py += (r.person.y - disp.py) * k;
  if (g) disp.sp += (g.s_p - disp.sp) * k;
  const pts = links(disp.q1, disp.q2), a = cell.arm;

  // safety envelope around the arm
  if (g && g.alive) {
    band(pts, a.link_radius + disp.sp + cell.warning_margin, C.yellow, 0.10);
    band(pts, a.link_radius + disp.sp, C.red, 0.14);
  }

  // conveyor and pallet
  const pk = cell.pick;
  ctx.fillStyle = "#1f262f"; ctx.strokeStyle = "#323c48";
  ctx.fillRect(X(pk[0] - 0.12), Y(pk[1] + 0.5), 0.24 * view.s, 0.8 * view.s);
  ctx.strokeRect(X(pk[0] - 0.12), Y(pk[1] + 0.5), 0.24 * view.s, 0.8 * view.s);
  ctx.fillStyle = C.muted; ctx.fillText("conveyor", X(pk[0] + 0.16), Y(pk[1] - 0.25));
  const xs = cell.pallet.map(p => p[0]), ys = cell.pallet.map(p => p[1]);
  const px0 = Math.min(...xs) - 0.12, px1 = Math.max(...xs) + 0.12, py0 = Math.min(...ys) - 0.12, py1 = Math.max(...ys) + 0.12;
  ctx.fillStyle = "#2a2117"; ctx.fillRect(X(px0), Y(py1), (px1 - px0) * view.s, (py1 - py0) * view.s);
  ctx.strokeStyle = "#5a4630"; ctx.strokeRect(X(px0), Y(py1), (px1 - px0) * view.s, (py1 - py0) * view.s);
  const filled = r.boxes % cell.pallet.length;
  cell.pallet.forEach((p, i) => {
    ctx.fillStyle = i < filled ? "#b08a5a" : "rgba(176,138,90,.15)";
    ctx.fillRect(X(p[0] - 0.08), Y(p[1] + 0.08), 0.16 * view.s, 0.16 * view.s);
  });
  ctx.fillStyle = C.muted; ctx.fillText("pallet", X(px1) + 6, Y(py0) - 2);

  // robot
  const zc = {green: C.green, yellow: C.yellow, red: C.red, "fail-safe": C.fail}[zoneOf(st)] || C.muted;
  ctx.fillStyle = "#11161c"; ctx.strokeStyle = zc; ctx.lineWidth = 3;
  ctx.beginPath(); ctx.arc(X(pts[0].x), Y(pts[0].y), 0.14 * view.s, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
  ctx.strokeStyle = C.steel; capsules(ctx, pts, a.link_radius * view.s);
  ctx.fillStyle = "#11161c";
  for (const p of pts.slice(0, 2)) { ctx.beginPath(); ctx.arc(X(p.x), Y(p.y), 0.035 * view.s, 0, 2 * Math.PI); ctx.fill(); }
  ctx.fillStyle = zc; ctx.beginPath(); ctx.arc(X(pts[2].x), Y(pts[2].y), 0.03 * view.s, 0, 2 * Math.PI); ctx.fill();

  // person
  const pr = r.person.r;
  if (target) {
    ctx.strokeStyle = C.blue; ctx.lineWidth = 1.5; ctx.setLineDash([4, 4]);
    ctx.beginPath(); ctx.moveTo(X(disp.px), Y(disp.py)); ctx.lineTo(X(target.x), Y(target.y)); ctx.stroke(); ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(X(target.x), Y(target.y), 6, 0, 2 * Math.PI); ctx.stroke();
    if (Math.hypot(r.person.x - target.x, r.person.y - target.y) < 0.03 && !dragging) target = null;
  }
  ctx.fillStyle = "rgba(78,161,255,.25)"; ctx.strokeStyle = C.blue; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.arc(X(disp.px), Y(disp.py), pr * view.s, 0, 2 * Math.PI); ctx.fill(); ctx.stroke();
  const sp = Math.hypot(r.person.vx, r.person.vy);
  if (sp > 0.05) {
    const ux = r.person.vx / sp, uy = r.person.vy / sp, L = pr + 0.12 + 0.25 * sp;
    ctx.beginPath(); ctx.moveTo(X(disp.px + ux * pr), Y(disp.py + uy * pr)); ctx.lineTo(X(disp.px + ux * L), Y(disp.py + uy * L)); ctx.stroke();
  }
  ctx.fillStyle = C.blue; ctx.font = "12px system-ui,sans-serif";
  ctx.fillText("person" + (r.person.scripted ? " · " + r.person.scenario : ""), X(disp.px + pr) + 6, Y(disp.py + pr) + 4);

  // clearance from the critical robot point to the person
  if (g && g.alive && g.link >= 0 && g.clearance >= 0) {
    const p0 = pts[g.link], p1 = pts[g.link + 1];
    const c = {x: p0.x + (p1.x - p0.x) * g.link_t, y: p0.y + (p1.y - p0.y) * g.link_t};
    const dx = disp.px - c.x, dy = disp.py - c.y, d = Math.hypot(dx, dy) || 1;
    const sx = c.x + dx / d * a.link_radius, sy = c.y + dy / d * a.link_radius;
    const ex = disp.px - dx / d * pr, ey = disp.py - dy / d * pr;
    ctx.strokeStyle = zc; ctx.lineWidth = 1.5; ctx.setLineDash([2, 3]);
    ctx.beginPath(); ctx.moveTo(X(sx), Y(sy)); ctx.lineTo(X(ex), Y(ey)); ctx.stroke(); ctx.setLineDash([]);
    const label = "separation " + fx(g.clearance) + " m  ·  S_p " + fx(g.s_p) + " m";
    ctx.font = "600 12px system-ui,sans-serif";
    const tw = ctx.measureText(label).width, lx = X((sx + ex) / 2) + 12, ly = Y((sy + ey) / 2);
    ctx.fillStyle = "rgba(13,16,20,.85)"; ctx.fillRect(lx - 6, ly - 13, tw + 12, 20);
    ctx.fillStyle = zc; ctx.fillText(label, lx, ly + 1);
  }
}

// --------------------------------------------------------- person control
function pointerWorld(ev) { const b = cv.getBoundingClientRect(); return toWorld(ev.clientX - b.left, ev.clientY - b.top); }
function clampTarget(p) { return {x: Math.max(B.x0 + 0.3, Math.min(B.x1 - 0.3, p.x)), y: Math.max(B.y0 + 0.3, Math.min(B.y1 - 0.3, p.y))}; }
function sendTarget(force) {
  const now = performance.now();
  if (!target || (!force && now - lastSend < 100)) return;
  lastSend = now; ctl("person", target.x.toFixed(3), target.y.toFixed(3));
}
cv.addEventListener("pointerdown", ev => { ev.preventDefault(); dragging = true; cv.setPointerCapture(ev.pointerId); target = clampTarget(pointerWorld(ev)); sendTarget(true); });
cv.addEventListener("pointermove", ev => { if (!dragging) return; target = clampTarget(pointerWorld(ev)); sendTarget(false); });
cv.addEventListener("pointerup", () => { dragging = false; sendTarget(true); });
cv.addEventListener("pointercancel", () => { dragging = false; });

getCell(); poll(); requestAnimationFrame(frame);
</script>
</body>
</html>
)ms2mm";

}  // namespace

const char* web_page() { return kPage; }

}  // namespace ms2mm::app

"use strict";
// CrossFire Control: browser side. All motion logic lives in the Python server; this only sends commands
// and draws status. Jogging is dead-man: the server stops a jog unless we keep sending keepalives.

const $ = (id) => document.getElementById(id);
const fmt = (v) => (v == null ? "-" : (v >= 0 ? "+" : "") + v.toFixed(4));

// ------------------------------------------------------------------ connection
let ws = null, nextId = 1;
const pending = new Map();
let status = {}, settings = null, program = null, charts = [], cutRec = null;

function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`);
  ws.onmessage = (ev) => handle(JSON.parse(ev.data));
  ws.onclose = () => {
    status = {};
    renderStatus(true);
    for (const [, p] of pending) p.reject(new Error("connection lost"));
    pending.clear();
    setTimeout(connect, 1000);
  };
}

function send(cmd, args = {}) {
  return new Promise((resolve, reject) => {
    if (!ws || ws.readyState !== WebSocket.OPEN) return reject(new Error("not connected to the server"));
    const id = nextId++;
    pending.set(id, { resolve, reject });
    ws.send(JSON.stringify({ id, cmd, args }));
  });
}

// fire a command and show errors in the log
function act(cmd, args) {
  return send(cmd, args).catch((e) => addLog({ level: "error", msg: e.message, t: Date.now() / 1000 }));
}

function handle(m) {
  if (m.type === "reply") {
    const p = pending.get(m.id);
    if (!p) return;
    pending.delete(m.id);
    m.ok ? p.resolve(m.result) : p.reject(new Error(m.error));
  } else if (m.type === "status") {
    const wasRunning = status.running;
    status = m;
    if (m.running && !wasRunning) trail = [];
    if (m.running && m.work) trail.push(m.work);
    renderStatus(false);
  } else if (m.type === "program") {
    program = m;
    renderProgram();
  } else if (m.type === "settings") {
    settings = m.settings;
    cutRec = m.cut;
    renderSetup();
    draw();
  } else if (m.type === "charts") {
    charts = m.charts;
    renderSetup();
  } else if (m.type === "log") {
    addLog(m);
  }
}

// ------------------------------------------------------------------ status
let lastLine = 0;
function renderStatus(offline) {
  const s = status;
  const connected = !offline && s.connected;
  $("conn").textContent = offline ? "Server offline" : connected ? "Connected" : "No controller";
  $("conn").className = "badge " + (connected ? "ok" : "off");

  let label = "-", cls = "";
  if (connected) {
    if (!s.enabled) { label = "E-stop"; cls = "off"; }
    else if (s.running) { label = s.run; cls = "busy"; }
    else if (s.jogging) { label = "Jogging"; cls = "busy"; }
    else if (s.moving) { label = "Moving"; cls = "busy"; }
    else { label = "Ready"; cls = "ok"; }
  }
  $("mstate").textContent = label;
  $("mstate").className = "badge " + cls;
  $("torch").textContent = s.torch ? "Torch ON" : "Torch off";
  $("torch").className = "badge torch" + (s.torch ? " on" : "");

  $("wx").textContent = s.work ? fmt(s.work[0]) : "-";
  $("wy").textContent = s.work ? fmt(s.work[1]) : "-";
  $("mx").textContent = s.machine ? s.machine[0].toFixed(4) : "-";
  $("my").textContent = s.machine ? s.machine[1].toFixed(4) : "-";

  const fault = connected && s.fault;
  $("faultBar").textContent = fault ? `Fault: ${s.fault}. Press Enable to clear.` : "";
  $("faultBar").classList.toggle("hidden", !fault);

  const ready = connected && s.enabled && !s.running;
  const idle = ready && !s.moving && !s.jogging;
  $("btnEnable").disabled = !connected || s.running;
  $("btnEnable").textContent = s.enabled ? "Re-enable" : "Enable";
  document.querySelectorAll(".jogbtn").forEach((b) => (b.disabled = !ready));
  document.querySelectorAll(".zero").forEach((b) => (b.disabled = !connected || s.running || s.moving));
  $("btnGoZero").disabled = !idle;
  $("btnStart").disabled = !idle || !program;
  $("btnHold").disabled = !(s.running && s.run === "running");
  $("btnResume").disabled = !(s.running && (s.run === "held" || s.run === "paused"));
  $("btnStop").disabled = !connected || !s.enabled || !(s.running || s.moving || s.jogging);
  $("btnSetHome").disabled = !idle;
  $("fileInput").disabled = !!s.running;
  $("btnRegen").disabled = !!s.running;

  $("runState").textContent = s.run || "idle";
  $("lineNo").textContent = s.running && s.line ? `line ${s.line}` : "";
  if (s.line !== lastLine) {
    highlightLine(s.line);
    lastLine = s.line;
  }
  if (s.override != null && document.activeElement !== $("override")) {
    $("override").value = Math.round(s.override * 100);
    $("ovVal").textContent = Math.round(s.override * 100) + "%";
  }
  draw();
}

// ------------------------------------------------------------------ program panel
function renderProgram() {
  const p = program, i = p.info;
  $("progName").textContent = p.name;
  $("progName").classList.remove("muted");
  const mins = Math.floor(i.seconds / 60), secs = Math.round(i.seconds % 60);
  let html = "";
  if (i.bounds) {
    const [x0, y0, x1, y1] = i.bounds;
    html += `Size <b>${(x1 - x0).toFixed(3)} &times; ${(y1 - y0).toFixed(3)} in</b><br>`;
    html += `X ${x0.toFixed(3)} .. ${x1.toFixed(3)}, Y ${y0.toFixed(3)} .. ${y1.toFixed(3)} (from work zero)<br>`;
  }
  html += `Cut <b>${i.cut_in.toFixed(1)} in</b>, rapid ${i.rapid_in.toFixed(1)} in, <b>${i.pierces}</b> pierces<br>`;
  html += `Estimated time <b>${mins}:${String(secs).padStart(2, "0")}</b>`;
  if (i.too_big) html += `<br><span class="bad">Larger than the table: it won't fit in one setup</span>`;
  if (i.fits === false) html += `<br><span class="bad">Outside the soft limits from the current work zero</span>`;
  $("progInfo").innerHTML = html;
  $("progWarn").innerHTML = "";
  for (const w of i.warnings) {
    const d = document.createElement("div");
    d.textContent = w;
    $("progWarn").appendChild(d);
  }
  const lines = p.text.split(/\r?\n/);
  const frag = document.createDocumentFragment();
  const max = Math.min(lines.length, 50000);
  for (let n = 0; n < max; n++) {
    const d = document.createElement("div");
    const num = document.createElement("span");
    num.textContent = n + 1;
    d.appendChild(num);
    d.appendChild(document.createTextNode(lines[n]));
    frag.appendChild(d);
  }
  $("listing").replaceChildren(frag);
  $("startLine").value = "";
  trail = [];
  $("btnSaveGcode").classList.remove("hidden");
  renderCam();
  fit();
  renderStatus(false);
}

function highlightLine(n) {
  const list = $("listing");
  list.querySelector(".cur")?.classList.remove("cur");
  const el = list.children[n - 1];
  if (!el) return;
  el.classList.add("cur");
  const top = el.offsetTop - list.clientHeight / 3;
  if (el.offsetTop < list.scrollTop || el.offsetTop > list.scrollTop + list.clientHeight - 30) list.scrollTop = top;
}

$("fileInput").addEventListener("change", async (ev) => {
  const f = ev.target.files[0];
  ev.target.value = "";
  if (!f) return;
  if (/\.dxf$/i.test(f.name)) {
    // DXF goes through as base64 so binary DXF and odd encodings survive
    const url = await new Promise((res, rej) => { const r = new FileReader(); r.onload = () => res(r.result); r.onerror = rej; r.readAsDataURL(f); });
    act("load", { name: f.name, text: "base64:" + url.slice(url.indexOf(",") + 1) });
  } else {
    act("load", { name: f.name, text: await f.text() });
  }
});

// ------------------------------------------------------------------ CAM panel
const CAM_FIELDS = ["kerf_in", "feed_ipm", "lead_in_in", "overcut_in", "small_hole_in", "small_hole_feed_pct", "margin_in",
                    "bend_slot_in", "bend_tab_in", "bend_end_in"];
function renderCam() {
  const cam = program?.cam;
  $("camPanel").classList.toggle("hidden", !cam);
  if (!cam) return;
  const st = cam.settings;
  for (const k of CAM_FIELDS) $("cam_" + k).value = st[k];
  $("cam_units").value = st.units;
  $("cam_order").value = st.order || "nearest";
  $("cam_reverse").checked = !!st.reverse;
  $("cam_bend_mode").value = st.bend_mode || "perforate";
  $("cam_bend_layer_pattern").value = st.bend_layer_pattern ?? "bend|fold";
  const uf = cam.unfold;
  $("camKRow").classList.toggle("hidden", !uf);
  $("camRRow").classList.toggle("hidden", !uf?.converted);
  $("camUnfold").classList.toggle("hidden", !uf);
  if (uf) {
    $("cam_k_factor").value = uf.k_factor;
    $("cam_bend_radius_mm").value = st.bend_radius_mm ?? 0;
    const mm = (v) => `${v.toFixed(1)} mm (${(v / 25.4).toFixed(3)} in)`;
    $("camUnfold").textContent =
      `Unfolded from STEP: flat ${mm(uf.flat_mm[0])} x ${mm(uf.flat_mm[1])}, thickness ${mm(uf.thickness_mm)}, ` +
      `${uf.bends.length} bend(s)` + (uf.bends.length ? ": " + uf.bends.map((b) => `${b.angle_deg.toFixed(0)}\u00b0 R${b.radius_mm.toFixed(1)}`).join(", ") : "") +
      `. ${cam.bend_slots || 0} perforation slots.` +
      (uf.converted ? ` Modelled with sharp corners, so converted to sheet metal: inside bend radius ${uf.converted.radius_mm} mm, ` +
        `${uf.converted.rips} corner(s) ripped.` : "");
  }
  const box = $("camLayers");
  box.replaceChildren();
  for (const [name, count] of Object.entries(cam.layers)) {
    const l = document.createElement("label");
    const cb = document.createElement("input");
    cb.type = "checkbox";
    cb.value = name;
    cb.checked = cam.layers_used.includes(name);
    l.append(cb, ` ${name} (${count})`);
    box.appendChild(l);
  }
}
$("btnRegen").addEventListener("click", () => {
  const v = {};
  for (const k of CAM_FIELDS) v[k] = parseFloat($("cam_" + k).value);
  v.units = $("cam_units").value;
  v.order = $("cam_order").value;
  v.reverse = $("cam_reverse").checked;
  v.bend_mode = $("cam_bend_mode").value;
  v.bend_layer_pattern = $("cam_bend_layer_pattern").value || "bend|fold";
  if (program?.cam?.unfold) v.k_factor = parseFloat($("cam_k_factor").value);
  if (program?.cam?.unfold?.converted) v.bend_radius_mm = parseFloat($("cam_bend_radius_mm").value) || 0;
  v.layers = [...$("camLayers").querySelectorAll("input:checked")].map((c) => c.value);
  act("cam", { settings: v });
});
$("btnSaveGcode").addEventListener("click", () => {
  if (!program) return;
  const a = document.createElement("a");
  a.href = URL.createObjectURL(new Blob([program.text], { type: "text/plain" }));
  a.download = program.name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 1000);
});

// ------------------------------------------------------------------ log
function addLog(e) {
  const d = document.createElement("div");
  d.className = e.level;
  const t = document.createElement("span");
  t.className = "t";
  t.textContent = new Date(e.t * 1000).toLocaleTimeString();
  d.appendChild(t);
  d.appendChild(document.createTextNode(e.msg));
  const log = $("log");
  log.appendChild(d);
  while (log.children.length > 200) log.firstChild.remove();
  log.scrollTop = log.scrollHeight;
}

// ------------------------------------------------------------------ canvas
const canvas = $("canvas"), ctx = canvas.getContext("2d");
let view = { scale: 40, ox: 0, oy: 0 };   // screen = (x * scale + ox, -y * scale + oy), in CSS pixels
let trail = [];

function resize() {
  const r = canvas.getBoundingClientRect(), dpr = window.devicePixelRatio || 1;
  canvas.width = Math.round(r.width * dpr);
  canvas.height = Math.round(r.height * dpr);
  draw();
}
const sx = (x) => x * view.scale + view.ox;
const sy = (y) => -y * view.scale + view.oy;

function fit() {
  const r = canvas.getBoundingClientRect();
  let b = program?.info?.bounds ? [...program.info.bounds] : [-1, -1, 4, 4];
  const w = status.work;
  if (w) b = [Math.min(b[0], w[0]), Math.min(b[1], w[1]), Math.max(b[2], w[0]), Math.max(b[3], w[1])];
  b = [Math.min(b[0], 0), Math.min(b[1], 0), Math.max(b[2], 0), Math.max(b[3], 0)];
  const pw = Math.max(b[2] - b[0], 0.5), ph = Math.max(b[3] - b[1], 0.5);
  view.scale = Math.min((r.width - 80) / pw, (r.height - 80) / ph);
  view.ox = (r.width - pw * view.scale) / 2 - b[0] * view.scale;
  view.oy = (r.height + ph * view.scale) / 2 + b[1] * view.scale;
  draw();
}

function gridStep() {
  const target = 60 / view.scale;      // about 60 px between lines
  for (const s of [0.01, 0.05, 0.1, 0.25, 0.5, 1, 2, 6, 12]) if (s >= target) return s;
  return 24;
}

let drawQueued = false;
function draw() {
  if (drawQueued) return;
  drawQueued = true;
  requestAnimationFrame(() => { drawQueued = false; paint(); });
}

function polyline(pts) {
  ctx.beginPath();
  ctx.moveTo(sx(pts[0]), sy(pts[1]));
  for (let i = 2; i < pts.length; i += 2) ctx.lineTo(sx(pts[i]), sy(pts[i + 1]));
  ctx.stroke();
}

function paint() {
  const dpr = window.devicePixelRatio || 1;
  const W = canvas.width / dpr, H = canvas.height / dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, W, H);
  const css = getComputedStyle(document.documentElement);
  const col = (n) => css.getPropertyValue(n).trim();

  // grid
  const g = gridStep();
  ctx.lineWidth = 1;
  ctx.strokeStyle = "#1a2028";
  ctx.beginPath();
  for (let x = Math.floor(-view.ox / view.scale / g) * g; sx(x) < W; x += g) { ctx.moveTo(Math.round(sx(x)) + 0.5, 0); ctx.lineTo(Math.round(sx(x)) + 0.5, H); }
  for (let y = Math.floor((view.oy - H) / view.scale / g) * g; sy(y) > 0; y += g) { ctx.moveTo(0, Math.round(sy(y)) + 0.5); ctx.lineTo(W, Math.round(sy(y)) + 0.5); }
  ctx.stroke();

  // table outline (soft limits, drawn in work coordinates)
  if (settings?.soft_limits_enabled) {
    const o = settings.origin;
    ctx.strokeStyle = "#5b4a1f";
    ctx.setLineDash([8, 6]);
    const x0 = settings.soft_x[0] - o[0], x1 = settings.soft_x[1] - o[0];
    const y0 = settings.soft_y[0] - o[1], y1 = settings.soft_y[1] - o[1];
    ctx.strokeRect(sx(x0), sy(y1), (x1 - x0) * view.scale, (y1 - y0) * view.scale);
    ctx.setLineDash([]);
  }

  // work zero axes
  ctx.lineWidth = 2;
  ctx.strokeStyle = "#c0392b"; ctx.beginPath(); ctx.moveTo(sx(0), sy(0)); ctx.lineTo(sx(0) + 40, sy(0)); ctx.stroke();
  ctx.strokeStyle = "#27ae60"; ctx.beginPath(); ctx.moveTo(sx(0), sy(0)); ctx.lineTo(sx(0), sy(0) - 40); ctx.stroke();

  // toolpath
  if (program) {
    const cur = status.running ? status.line : 0;
    for (const [kind, line, pts] of program.preview) {
      const done = cur && line < cur;
      if (kind === "rapid") { ctx.setLineDash([4, 4]); ctx.strokeStyle = col("--rapid"); ctx.lineWidth = 1; }
      else { ctx.setLineDash([]); ctx.strokeStyle = done ? col("--done") : col(kind === "cut" ? "--cut" : "--feed"); ctx.lineWidth = kind === "cut" ? 2 : 1.5; }
      polyline(pts);
    }
    ctx.setLineDash([]);
  }

  // executed path
  if (trail.length > 1) {
    ctx.strokeStyle = col("--done");
    ctx.lineWidth = 2;
    polyline(trail.flat());
  }

  // clicked point (while the pick menu is open)
  if (pick) {
    const x = sx(pick.x), y = sy(pick.y);
    ctx.strokeStyle = "#ffd400"; ctx.lineWidth = 1.5; ctx.setLineDash([]);
    ctx.beginPath(); ctx.arc(x, y, 5, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x - 9, y - 9); ctx.lineTo(x + 9, y + 9); ctx.moveTo(x + 9, y - 9); ctx.lineTo(x - 9, y + 9); ctx.stroke();
    if (pick.line) {                                   // highlight the contour a start-from-here would begin
      ctx.strokeStyle = "#ffd400"; ctx.lineWidth = 3;
      for (const [kind, line, pts] of program.preview) if (kind === "cut" && line === pick.line) polyline(pts);
    }
  }

  // tool position
  const w = status.work;
  if (w) {
    const x = sx(w[0]), y = sy(w[1]);
    ctx.strokeStyle = status.torch ? col("--cut") : "#ffffff";
    ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(x, y, 7, 0, Math.PI * 2); ctx.stroke();
    ctx.beginPath(); ctx.moveTo(x - 12, y); ctx.lineTo(x + 12, y); ctx.moveTo(x, y - 12); ctx.lineTo(x, y + 12); ctx.stroke();
    if (status.torch) { ctx.fillStyle = "rgba(255,138,61,.35)"; ctx.beginPath(); ctx.arc(x, y, 7, 0, Math.PI * 2); ctx.fill(); }
  }

  ctx.fillStyle = "#4d5763";
  ctx.font = "11px system-ui";
  ctx.fillText(`grid ${g} in`, W - 80, H - 12);
}

// pan / zoom; a click (no drag) opens the pick menu
let drag = null, pick = null;
canvas.addEventListener("pointerdown", (e) => {
  drag = { x: e.clientX, y: e.clientY, x0: e.clientX, y0: e.clientY };
  canvas.setPointerCapture(e.pointerId);
});
canvas.addEventListener("pointermove", (e) => {
  const r = canvas.getBoundingClientRect();
  const wx = (e.clientX - r.left - view.ox) / view.scale, wy = -(e.clientY - r.top - view.oy) / view.scale;
  $("cursorPos").textContent = `X ${wx.toFixed(3)}  Y ${wy.toFixed(3)}`;
  if (!drag) return;
  view.ox += e.clientX - drag.x; view.oy += e.clientY - drag.y;
  drag = { x: e.clientX, y: e.clientY };
  draw();
});
canvas.addEventListener("pointerup", (e) => {
  const d = drag;
  drag = null;
  if (d && Math.hypot(e.clientX - d.x0, e.clientY - d.y0) < 5 && e.button === 0) openPick(e);
});

const SNAP_PX = 10, LINE_PX = 18;
function nearestOnPaths(wx, wy) {
  // nearest point on the toolpath; returns {x, y, line, kind, px} (px = screen distance)
  let best = null;
  if (!program) return null;
  for (const [kind, line, pts] of program.preview) {
    for (let i = 0; i + 3 < pts.length; i += 2) {
      const ax = pts[i], ay = pts[i + 1], bx = pts[i + 2], by = pts[i + 3];
      const dx = bx - ax, dy = by - ay, L2 = dx * dx + dy * dy;
      const t = L2 ? Math.max(0, Math.min(1, ((wx - ax) * dx + (wy - ay) * dy) / L2)) : 0;
      const px = ax + t * dx, py = ay + t * dy;
      const d = Math.hypot(px - wx, py - wy) * view.scale;
      if (!best || d < best.px - 1e-9 || (Math.abs(d - best.px) < 1e-9 && kind === "cut" && best.kind !== "cut"))
        best = { x: px, y: py, line, kind, px: d };
    }
  }
  return best;
}
function openPick(e) {
  const r = canvas.getBoundingClientRect();
  const wx = (e.clientX - r.left - view.ox) / view.scale, wy = -(e.clientY - r.top - view.oy) / view.scale;
  const near = nearestOnPaths(wx, wy);
  pick = { x: wx, y: wy, line: null, snapped: false };
  if (near && near.px <= SNAP_PX) Object.assign(pick, { x: near.x, y: near.y, snapped: true });
  if (near && near.px <= LINE_PX && near.kind !== "rapid") pick.line = near.line;
  const ready = status.connected && status.enabled && !status.running && !status.moving && !status.jogging;
  $("pickTitle").innerHTML = `X <b>${pick.x.toFixed(3)}</b> Y <b>${pick.y.toFixed(3)}</b> in` +
    (pick.snapped ? " (on the path)" : "") + (pick.line ? `<br>G-code line ${pick.line}` : "");
  $("pickGo").disabled = !ready;
  $("pickGo").title = ready ? "Rapid there with the torch off (straight line)" : "Enable the machine first (and stop any motion)";
  $("pickStart").classList.toggle("hidden", !pick.line);
  const m = $("pickMenu");
  m.classList.remove("hidden");
  const vr = m.parentElement.getBoundingClientRect();
  m.style.left = Math.min(e.clientX - vr.left + 12, vr.width - m.offsetWidth - 8) + "px";
  m.style.top = Math.min(e.clientY - vr.top + 12, vr.height - m.offsetHeight - 8) + "px";
  draw();
}
function closePick() {
  pick = null;
  $("pickMenu").classList.add("hidden");
  draw();
}
$("pickCancel").addEventListener("click", closePick);
$("pickGo").addEventListener("click", () => {
  if (!pick) return;
  const { x, y } = pick;
  closePick();
  act("goto", { x, y });
});
$("pickStart").addEventListener("click", () => {
  if (!pick?.line) return;
  $("startLine").value = pick.line;
  markStartLine();
  highlightLine(pick.line);
  closePick();
  addLog({ level: "info", msg: `Start line set to ${$("startLine").value}: press Cycle start.`, t: Date.now() / 1000 });
});
document.addEventListener("keydown", (e) => { if (e.key === "Escape" && pick) closePick(); }, true);
canvas.addEventListener("wheel", (e) => {
  e.preventDefault();
  const r = canvas.getBoundingClientRect(), mx = e.clientX - r.left, my = e.clientY - r.top;
  const k = Math.exp(-e.deltaY * 0.0015);
  view.ox = mx - (mx - view.ox) * k; view.oy = my - (my - view.oy) * k; view.scale *= k;
  draw();
}, { passive: false });
canvas.addEventListener("dblclick", fit);
$("btnFit").addEventListener("click", fit);
window.addEventListener("resize", resize);

// ------------------------------------------------------------------ jogging
let step = 0, fast = false, jogTimer = null, jogKey = null;

function segSelect(id, attr, onPick) {
  $(id).querySelectorAll("button").forEach((b) => b.addEventListener("click", () => {
    $(id).querySelectorAll("button").forEach((x) => x.classList.toggle("on", x === b));
    onPick(b.dataset[attr]);
  }));
}
segSelect("stepSel", "step", (v) => (step = parseFloat(v)));
segSelect("speedSel", "fast", (v) => (fast = v === "1"));

function jogBegin(dx, dy, isFast) {
  if (step > 0) return act("jog_step", { dx, dy, dist: step, fast: isFast });
  jogEnd();
  act("jog_start", { dx, dy, fast: isFast });
  jogTimer = setInterval(() => { if (ws?.readyState === WebSocket.OPEN) ws.send(JSON.stringify({ cmd: "jog_keepalive" })); }, 100);
}
function jogEnd() {
  if (jogTimer) {
    clearInterval(jogTimer);
    jogTimer = null;
    act("jog_stop");
  }
  document.querySelectorAll(".jogbtn.active").forEach((b) => b.classList.remove("active"));
}

document.querySelectorAll(".jogbtn").forEach((b) => {
  b.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    b.setPointerCapture(e.pointerId);
    b.classList.add("active");
    jogBegin(+b.dataset.dx, +b.dataset.dy, fast);
  });
  for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) b.addEventListener(ev, () => { if (step === 0) jogEnd(); else b.classList.remove("active"); });
});
$("btnStopJog").addEventListener("click", () => { jogEnd(); act("stop"); });

const KEYS = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] };
window.addEventListener("keydown", (e) => {
  if (e.key === "Escape") { e.preventDefault(); jogEnd(); act("estop"); return; }
  if (e.target.closest("input, textarea, dialog")) return;
  if (e.key === " ") { e.preventDefault(); if (status.running && status.run === "running") act("hold"); return; }
  const d = KEYS[e.key];
  if (!d) return;
  e.preventDefault();
  if (e.repeat || jogKey) return;
  if (!status.enabled || status.running) return;
  jogKey = e.key;
  jogBegin(d[0], d[1], e.shiftKey || fast);
});
window.addEventListener("keyup", (e) => { if (e.key === jogKey) { jogKey = null; if (step === 0) jogEnd(); } });
window.addEventListener("blur", () => { jogKey = null; jogEnd(); });
document.addEventListener("visibilitychange", () => { if (document.hidden) { jogKey = null; jogEnd(); } });

// ------------------------------------------------------------------ buttons
$("btnEstop").addEventListener("click", () => { jogEnd(); act("estop"); });
$("btnEnable").addEventListener("click", () => act("enable"));
document.querySelectorAll(".zero").forEach((b) => b.addEventListener("click", () => act("zero", { axes: b.dataset.axes })));
$("btnGoZero").addEventListener("click", () => act("goto_zero"));
$("btnStart").addEventListener("click", () => {
  if (cutRec) {
    const r = cutRec;
    const msg = `Before cutting, check:\n\n` +
      `- Material: ${r.material} ${r.label} (${r.thickness_in.toFixed(3)} in)\n` +
      `- Plasma cutter set to ${r.amps} A\n` +
      `- Torch height ${r.torch_height_in} in above the sheet\n` +
      `- Program speed ${r.speed_ipm} ipm, pierce delay ${r.pierce_delay_s ?? 0} s\n` +
      (r.kerf_in == null ? `- Kerf NOT measured for this setup: parts may be off-size\n` : "") +
      `\nStart the program?`;
    if (!confirm(msg)) return;
  }
  trail = [];
  const sl = parseInt($("startLine").value, 10);
  if (sl > 0) {
    const snap = $("snapPierce").checked;
    if (!confirm(`Start from line ${sl}?\n\nThe torch moves there with the torch OFF (straight-line rapid, check the path is clear), ` +
                 (snap ? "backs up to the pierce at or before that line, " : "lights the torch right there if it is on at that line, ") +
                 "then carries on to the end.")) return;
    act("start", { start_line: sl, snap_to_pierce: snap });
  } else {
    act("start");
  }
});
function markStartLine() {
  const list = $("listing");
  list.querySelector(".start")?.classList.remove("start");
  const n = parseInt($("startLine").value, 10);
  const el = n > 0 ? list.children[n - 1] : null;
  if (el) el.classList.add("start");
}
$("listing").addEventListener("click", (ev) => {
  const row = ev.target.closest(".listing > div");
  if (!row || status.running) return;
  const n = [...$("listing").children].indexOf(row) + 1;
  $("startLine").value = $("startLine").value == n ? "" : n;      // click again to clear
  markStartLine();
});
$("startLine").addEventListener("input", markStartLine);
$("btnClearStart").addEventListener("click", () => { $("startLine").value = ""; markStartLine(); });

// ------------------------------------------------------------------ material & cutter setup
let setupTouched = false;
function fillSelect(sel, items, value) {
  sel.replaceChildren(...items.map(([v, label]) => { const o = document.createElement("option"); o.value = v; o.textContent = label; return o; }));
  if (value != null && items.some(([v]) => v === value)) sel.value = value;
}
function renderSetup() {
  if (!charts.length || !settings) return;
  const cut = settings.cut;
  if (!setupTouched) {
    fillSelect($("cutChart"), charts.map((c) => [c.id, c.name]), cut.chart || "razorweld45");
    $("cutNozzle").value = cut.nozzle || "";
    $("cutHeight").value = cut.torch_height_in;
    $("cutCustom").value = String(cut.row || "").startsWith("custom:") ? cut.row.slice(7).split("@")[0] : "";
  }
  fillMaterials(!setupTouched ? cut.material : null, !setupTouched ? cut.row : null);
  const card = $("setupCard");
  card.classList.toggle("hidden", !cutRec);
  $("kerfBox").classList.toggle("hidden", !cutRec);
  if (!cutRec) return;
  const r = cutRec;
  const esc = (t) => String(t).replace(/[&<>]/g, (ch) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" })[ch]);
  card.innerHTML =
    `<div class="big">` +
    `<div>Cutter current<b>${r.amps} A</b></div>` +
    `<div>Torch height<b>${r.torch_height_in} in</b></div>` +
    `<div>Cut speed<b>${r.speed_ipm} ipm</b></div>` +
    `<div>Pierce delay<b>${r.pierce_delay_s == null ? "not given" : r.pierce_delay_s + " s"}</b></div>` +
    `<div class="${r.kerf_in == null ? "kerf-missing" : ""}">Kerf<b>${r.kerf_in == null ? "not measured" : r.kerf_in + " in"}</b></div>` +
    `<div>Material<b>${esc(r.label)}</b></div>` +
    `</div>` +
    (r.notes.length ? `<ul>${r.notes.map((n) => `<li>${esc(n)}</li>`).join("")}</ul>` : "") +
    `<div class="src">Torch height: ${esc(r.torch_height_source)}. Kerf: ${esc(r.kerf_source || "not measured")}.` +
    `<details><summary>Chart source</summary>${esc(r.source)}</details></div>`;
}
function fillMaterials(material, row) {
  const c = charts.find((x) => x.id === $("cutChart").value) || charts[0];
  const mats = Object.keys(c.materials);
  const curMat = material || $("cutMaterial").value;
  fillSelect($("cutMaterial"), mats.map((m) => [m, m]), mats.includes(curMat) ? curMat : mats[0]);
  const rows = c.materials[$("cutMaterial").value] || [];
  const curRow = row || $("cutRow").value;
  fillSelect($("cutRow"), rows.map((r) => [r.id,
    `${r.interpolated ? "\u2248 " : ""}${r.label} (${r.thickness_in.toFixed(3)} in) @ ${r.amps} A${r.interpolated ? ", interpolated" : ""}`]), curRow);
}
$("cutChart").addEventListener("change", () => { setupTouched = true; fillMaterials(null, null); });
$("cutMaterial").addEventListener("change", () => { setupTouched = true; fillMaterials($("cutMaterial").value, null); });
$("cutRow").addEventListener("change", () => ($("cutCustom").value = ""));
for (const id of ["cutRow", "cutNozzle", "cutHeight", "cutCustom"]) $(id).addEventListener("input", () => (setupTouched = true));
$("btnCutApply").addEventListener("click", () => {
  act("cut_setup", { chart: $("cutChart").value, material: $("cutMaterial").value, row: (parseFloat($("cutCustom").value) > 0 ? `custom:${parseFloat($("cutCustom").value)}` : $("cutRow").value),
                     nozzle: $("cutNozzle").value, torch_height_in: parseFloat($("cutHeight").value) })
    .then(() => (setupTouched = false));
});
$("btnTestSquare").addEventListener("click", () => act("test_square"));
$("btnKerfSave").addEventListener("click", () => {
  const v = parseFloat($("kerfMeasured").value);
  if (!(v > 0)) return addLog({ level: "error", msg: "Enter the measured outside size of the 1 in test square.", t: Date.now() / 1000 });
  act("kerf_measured", { measured: v }).then(() => ($("kerfMeasured").value = ""));
});
$("btnHold").addEventListener("click", () => act("hold"));
$("btnResume").addEventListener("click", () => act("resume"));
$("btnStop").addEventListener("click", () => { jogEnd(); act("stop"); });
$("override").addEventListener("input", (e) => {
  $("ovVal").textContent = e.target.value + "%";
  act("override", { value: e.target.value / 100 });
});

// settings dialog
const form = $("settingsForm");
$("btnSettings").addEventListener("click", () => {
  if (!settings) return;
  for (const el of form.elements) {
    if (!el.name) continue;
    const m = el.name.match(/^(soft_[xy])([01])$/);
    if (m) el.value = settings[m[1]][+m[2]];
    else if (el.type === "checkbox") el.checked = !!settings[el.name];
    else if (el.name in settings) el.value = settings[el.name];
  }
  $("settingsDlg").showModal();
});
form.addEventListener("submit", (e) => {
  if (e.submitter?.value !== "save") return;
  const v = {};
  for (const el of form.elements) {
    if (!el.name || /^soft_[xy][01]$/.test(el.name)) continue;
    v[el.name] = el.type === "checkbox" ? el.checked : parseFloat(el.value);
  }
  v.soft_x = [parseFloat(form.soft_x0.value), parseFloat(form.soft_x1.value)];
  v.soft_y = [parseFloat(form.soft_y0.value), parseFloat(form.soft_y1.value)];
  act("settings", { values: v });
});
$("btnSetHome").addEventListener("click", () => {
  if (confirm("Declare the current torch position machine 0,0 (the table's front-left corner)?")) act("set_home");
});

resize();
connect();

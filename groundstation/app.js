// SwarmSearch ground station.
// Talks only MQTT (over WebSocket) to the broker. It never touches MAVLink:
// it sends a mission to the mission node, shows what the drones report, and
// can inject faults into the simulated drones.
//
// The mission node keeps the running mission's request, log, state, heat map
// and report as retained MQTT messages, so reloading this page rebuilds the
// view of a mission in progress.

const BROKER = `ws://${location.hostname || "localhost"}:9001`;
const COLORS = ["#4cc2ff", "#ff7ad9", "#ffd166", "#7cf29c", "#c3a6ff"];
const START = [18.5204, 73.8567]; // map starts here; pan anywhere you like
const BUSY = ["starting", "booting", "takeoff", "searching", "returning"];
const PHASE_LABEL = { idle: "idle", starting: "starting", booting: "booting", takeoff: "taking off",
  searching: "searching", returning: "returning", done: "done", stopped: "stopped", failed: "failed" };
const MIN_AREA_M2 = 400;          // same rule as the mission node (mission_rules.py)
const LARGE_AREA_M2 = 1.5e6;

// ------------------------------------------------------------------ map
const map = L.map("map", { zoomControl: true, doubleClickZoom: false, zoomSnap: 0.25 }).setView(START, 16);
// Esri has no imagery past zoom 17 in many places (it serves a grey
// "Map data not yet available" tile instead), so zoom 18-20 upscale the
// zoom-17 tiles rather than asking for tiles that don't exist.
L.tileLayer(
  "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
  { maxZoom: 20, maxNativeZoom: 17, attribution: "Imagery © Esri, Maxar, Earthstar Geographics" }
).addTo(map);

// ------------------------------------------------------------- UI state
const ui = {
  mode: null,            // "draw" | "target" | "seen" | null
  polygon: [],           // [[lat, lon], ...]
  targets: [],
  lastSeen: null,
  nDrones: 3,
  planner: "probability",
};
const layers = {
  polygon: null, drawLine: null, seen: null, seenRing: null,
  targets: [], heat: null, found: [],
};
const drones = {}; // id -> {marker, trail, goalLine, color, last, t, status, card}
let mission = { phase: "idle" };
let restoredSetup = null;   // started_at of the mission whose setup is on the map
let rejection = null;       // last "Go refused" text from the mission node

const $ = (id) => document.getElementById(id);
const busy = () => BUSY.includes(mission.phase);

// Local metres around the first corner: good enough for areas of a few km.
function toLocal(ll, origin) {
  const k = 111320;
  return [(ll[1] - origin[1]) * k * Math.cos((origin[0] * Math.PI) / 180), (ll[0] - origin[0]) * k];
}
function polygonAreaM2(poly) {
  const pts = poly.map((p) => toLocal(p, poly[0]));
  let a = 0;
  pts.forEach(([x1, y1], i) => { const [x2, y2] = pts[(i + 1) % pts.length]; a += x1 * y2 - x2 * y1; });
  return Math.abs(a) / 2;
}
function insidePolygon(ll, poly) {
  const [x, y] = toLocal(ll, poly[0]);
  const pts = poly.map((p) => toLocal(p, poly[0]));
  let inside = false;
  for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
    const [xi, yi] = pts[i], [xj, yj] = pts[j];
    if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi) + xi) inside = !inside;
  }
  return inside;
}
const plural = (n, w) => `${n} ${w}${n === 1 ? "" : "s"}`;

// ------------------------------------------------------- setup drawing
function setMode(mode) {
  if (busy()) mode = null;
  const wasDrawing = ui.mode === "draw";
  ui.mode = ui.mode === mode ? null : mode;
  if (wasDrawing && ui.mode !== "draw") finishPolygon();
  $("drawBtn").classList.toggle("active", ui.mode === "draw");
  $("drawBtn").textContent = ui.mode === "draw" ? "Finish shape" : "Draw area";
  $("targetBtn").classList.toggle("active", ui.mode === "target");
  $("seenBtn").classList.toggle("active", ui.mode === "seen");
  $("drawHint").textContent =
    ui.mode === "draw" ? "Click the map to add corners, then Finish shape (or double-click). Esc cancels."
    : ui.mode === "target" ? "Click inside the area to hide one target. Esc cancels."
    : ui.mode === "seen" ? "Click where the person was last seen. Esc cancels."
    : "Draw an area, or load the demo scenario.";
  if (ui.mode === "draw") clearPolygon();
}

function clearPolygon() {
  ui.polygon = [];
  if (layers.polygon) map.removeLayer(layers.polygon);
  if (layers.drawLine) map.removeLayer(layers.drawLine);
  layers.polygon = layers.drawLine = null;
  refreshGo();
}

function finishPolygon() {
  if (layers.drawLine) map.removeLayer(layers.drawLine);
  layers.drawLine = null;
  if (ui.polygon.length < 3 || layers.polygon) { if (!layers.polygon) ui.polygon = []; refreshGo(); return; }
  layers.polygon = L.polygon(ui.polygon, { color: "#4cc2ff", weight: 2, fillOpacity: 0.05 }).addTo(map);
  refreshGo();
}

function targetIcon(i, outside) {
  return L.divIcon({
    className: "", iconSize: [22, 22], iconAnchor: [11, 11],
    html: `<div class="target-pin${outside ? " outside" : ""}">${i}</div>`,
  });
}

function addTarget(latlng) {
  ui.targets.push([latlng.lat, latlng.lng]);
  const i = ui.targets.length;
  layers.targets.push(
    L.marker(latlng, { icon: targetIcon(i, false) })
      .bindTooltip(`Hidden target ${i} (the drones don't know where it is)`)
      .addTo(map)
  );
  refreshGo();
}

function setLastSeen(latlng) {
  ui.lastSeen = [latlng.lat, latlng.lng];
  if (layers.seen) map.removeLayer(layers.seen);
  if (layers.seenRing) map.removeLayer(layers.seenRing);
  layers.seen = L.circleMarker(latlng, { radius: 6, color: "#ffb547", fillOpacity: 1 })
    .bindTooltip("Last seen").addTo(map);
  layers.seenRing = L.circle(latlng, { radius: +$("sigma").value, color: "#ffb547", weight: 1, dashArray: "4 4", fill: false }).addTo(map);
  refreshGo();
}

map.on("click", (e) => {
  if (busy()) return;
  if (ui.mode === "draw") {
    ui.polygon.push([e.latlng.lat, e.latlng.lng]);
    if (layers.drawLine) map.removeLayer(layers.drawLine);
    layers.drawLine = L.polyline(ui.polygon, { color: "#4cc2ff", dashArray: "5 5" }).addTo(map);
    $("drawBtn").textContent = `Finish shape (${ui.polygon.length})`;
  } else if (ui.mode === "target") {
    addTarget(e.latlng);
    setMode(null);            // one click, one target: a stray click can't add another
  } else if (ui.mode === "seen") {
    setLastSeen(e.latlng);
    setMode(null);
  }
});
map.on("dblclick", () => ui.mode === "draw" && setMode(null));
document.addEventListener("keydown", (e) => {
  if (e.key !== "Escape" || !ui.mode) return;
  if (ui.mode === "draw") clearPolygon();   // Esc while drawing throws the shape away
  setMode(ui.mode);                         // same mode again = off
});

function clearSetup() {
  setMode(null);
  clearPolygon();
  layers.targets.forEach((m) => map.removeLayer(m));
  layers.targets = []; ui.targets = [];
  if (layers.seen) map.removeLayer(layers.seen);
  if (layers.seenRing) map.removeLayer(layers.seenRing);
  layers.seen = layers.seenRing = null;
  ui.lastSeen = null;
}

// Clear: a clean map and panel, and the mission node forgets the last mission
// so a reload stays clean too.
function clearAll() {
  if (busy()) return;
  clearSetup();
  resetLive();
  restoredSetup = null; rejection = null;
  onMissionState({});
  if (client.connected) publish("swarm/mission/clear", {});
  refreshGo();
}

// A ready-made scenario around the map centre: 500 m x 350 m area,
// 3 targets scattered around a last-seen point.
function demoScenario() {
  if (busy()) return;
  clearSetup();
  const c = map.getCenter();
  const dLat = (m) => m / 111320;
  const dLon = (m) => m / (111320 * Math.cos((c.lat * Math.PI) / 180));
  const at = (e, n) => L.latLng(c.lat + dLat(n), c.lng + dLon(e));
  [[-250, -175], [250, -175], [250, 175], [-250, 175]].forEach(([e, n]) => ui.polygon.push([at(e, n).lat, at(e, n).lng]));
  layers.polygon = L.polygon(ui.polygon, { color: "#4cc2ff", weight: 2, fillOpacity: 0.05 }).addTo(map);
  setLastSeen(at(110, 80));
  [[150, 120], [40, 60], [190, 10]].forEach(([e, n]) => addTarget(at(e, n)));
  map.fitBounds(layers.polygon.getBounds(), { padding: [30, 30] });
  refreshGo();
}

// What's wrong with the setup (blocks Go) and what's odd about it (a warning).
function checkSetup() {
  const problems = [], warnings = [];
  if (ui.polygon.length < 3 || !layers.polygon) problems.push("Draw a search area.");
  else {
    const area = polygonAreaM2(ui.polygon);
    if (area < MIN_AREA_M2) problems.push(`The area is only ${area.toFixed(0)} m²; draw at least 20 m × 20 m.`);
    if (area > LARGE_AREA_M2) warnings.push(`Large area (${(area / 1e6).toFixed(1)} km²): drones may come home for battery before it's all searched.`);
    const outside = ui.targets.map((t, i) => (insidePolygon(t, ui.polygon) ? null : i + 1)).filter(Boolean);
    layers.targets.forEach((m, i) => m.setIcon(targetIcon(i + 1, outside.includes(i + 1))));
    if (outside.length) problems.push(`Target ${outside.join(", ")} ${outside.length === 1 ? "is" : "are"} outside the area, so it could never be found. Clear and place ${outside.length === 1 ? "it" : "them"} inside.`);
    if (ui.lastSeen && !insidePolygon(ui.lastSeen, ui.polygon)) warnings.push("The last-seen point is outside the area.");
  }
  if (!ui.targets.length) problems.push("Hide at least one target.");
  return { problems, warnings };
}

function refreshGo() {
  const { problems, warnings } = checkSetup();
  const isBusy = busy();
  $("goBtn").disabled = problems.length > 0 || isBusy || !client.connected;
  $("stopBtn").disabled = !isBusy || mission.phase === "returning" || !client.connected;
  ["drawBtn", "demoBtn", "clearBtn", "targetBtn", "seenBtn"].forEach((id) => ($(id).disabled = isBusy));
  document.querySelectorAll("#countSeg button, #plannerSeg button").forEach((b) => (b.disabled = isBusy));
  const hint = $("goHint");
  hint.className = "hint";
  if (!client.connected) hint.textContent = "Waiting for the broker...";
  else if (isBusy) hint.textContent = mission.phase === "returning"
    ? "Drones returning. Go unlocks once they have landed." : "Mission running.";
  else if (problems.length) { hint.textContent = problems.join(" "); hint.className = "hint warn"; }
  else if (rejection) { hint.textContent = rejection; hint.className = "hint bad"; }
  else if (warnings.length) { hint.textContent = "Ready. " + warnings.join(" "); hint.className = "hint warn"; }
  else hint.textContent = "Ready.";
}

// --------------------------------------------------------------- buttons
// Buttons drop focus after a click so none stays outlined (QA: Cut link stayed highlighted).
document.addEventListener("click", (e) => { if (e.target.tagName === "BUTTON") e.target.blur(); });
$("drawBtn").onclick = () => setMode("draw");
$("clearBtn").onclick = clearAll;
$("demoBtn").onclick = demoScenario;
$("targetBtn").onclick = () => setMode("target");
$("seenBtn").onclick = () => setMode("seen");
$("sigma").oninput = (e) => {
  $("sigmaVal").textContent = `${e.target.value} m`;
  if (layers.seenRing) layers.seenRing.setRadius(+e.target.value);
};
function selectSeg(seg, attr, value) {
  document.querySelectorAll(`#${seg} button`).forEach((x) => x.classList.toggle("on", x.dataset[attr] === String(value)));
}
document.querySelectorAll("#countSeg button").forEach((b) => (b.onclick = () => {
  ui.nDrones = +b.dataset.n; selectSeg("countSeg", "n", ui.nDrones);
}));
document.querySelectorAll("#plannerSeg button").forEach((b) => (b.onclick = () => {
  ui.planner = b.dataset.p; selectSeg("plannerSeg", "p", ui.planner);
}));
$("goBtn").onclick = () => {
  setMode(null);
  rejection = null;
  resetLive();
  publish("swarm/mission/start", {
    polygon: ui.polygon, targets: ui.targets, last_seen: ui.lastSeen,
    sigma_m: +$("sigma").value, n_drones: ui.nDrones, planner: ui.planner,
  });
  refreshGo();
};
$("stopBtn").onclick = () => publish("swarm/mission/stop", {});

function fault(id, payload) { publish(`swarm/sim/${id}/fault`, payload); }

// ------------------------------------------------------------------ MQTT
const client = mqtt.connect(BROKER, { reconnectPeriod: 2000 });
client.on("connect", () => {
  $("link").textContent = "broker online"; $("link").className = "pill ok";
  client.subscribe(["swarm/drone/+/telemetry", "swarm/drone/+/status", "swarm/mission/#"]);
  refreshGo();
});
client.on("close", () => { $("link").textContent = "broker offline"; $("link").className = "pill bad"; refreshGo(); });
client.on("message", (topic, buf) => {
  let msg; try { msg = JSON.parse(buf.toString() || "{}"); } catch { return; }
  const parts = topic.split("/");
  if (parts[1] === "drone" && parts[3] === "telemetry") onTelemetry(msg);
  else if (parts[1] === "drone" && parts[3] === "status") onStatus(parts[2], msg);
  else if (topic === "swarm/mission/state") onMissionState(msg);
  else if (topic === "swarm/mission/grid") onGrid(msg);
  else if (topic === "swarm/mission/setup") onSetup(msg);
  else if (topic === "swarm/mission/log") onLog(msg);
  else if (topic === "swarm/mission/event") onEvent(msg);
  else if (topic === "swarm/mission/report") onReport(msg);
});
function publish(topic, payload) { client.publish(topic, JSON.stringify(payload)); }

// ------------------------------------------------------------ live view
function droneEntry(id) {
  if (drones[id]) return drones[id];
  const n = parseInt(id.replace(/\D/g, "")) || 1;
  const color = COLORS[(n - 1) % COLORS.length];
  const card = document.createElement("div");
  card.className = "drone"; card.style.setProperty("--c", color); card.dataset.id = id;
  card.innerHTML = `
    <div class="top"><span class="name">${id}</span><span class="pill" data-k="state">–</span></div>
    <div class="tele" data-k="tele">–</div>
    <div class="faults">
      <button class="tiny danger" data-f="kill" title="Total loss: flight controller and companion go silent">Kill</button>
      <button class="tiny" data-f="cut" title="Radio link down for 15 s. The drone's own failsafe sends it home after 5 s.">Cut link 15 s</button>
      <button class="tiny" data-f="lag" title="Add 1.5 s latency to everything the drone sends and receives">Lag 1.5 s</button>
      <button class="tiny ghost" data-f="clear" title="Remove link cut and lag">Clear</button>
    </div>`;
  const d = drones[id] = {
    id, n, color, card, last: 0, cutUntil: 0,
    marker: L.marker(START, { icon: droneIcon(n, color, "ok") }).bindTooltip(id, { direction: "top", offset: [0, -8] }),
    trail: L.polyline([], { color, weight: 2, opacity: 0.8 }).addTo(map),
    goalLine: L.polyline([], { color, weight: 1, dashArray: "3 6", opacity: 0.9 }).addTo(map),
  };
  const btn = (f) => card.querySelector(`[data-f="${f}"]`);
  btn("kill").onclick = (e) => { e.target.blur(); fault(id, { type: "kill" }); };
  btn("cut").onclick = (e) => { e.target.blur(); d.cutUntil = Date.now() + 15000; fault(id, { type: "link_cut", seconds: 15 }); };
  btn("lag").onclick = (e) => { e.target.blur(); fault(id, { type: "lag", ms: 1500 }); };
  btn("clear").onclick = (e) => { e.target.blur(); d.cutUntil = 0; fault(id, { type: "clear" }); };
  $("drones").appendChild(card);
  [...$("drones").children].sort((a, b) => a.dataset.id.localeCompare(b.dataset.id)).forEach((c) => $("drones").appendChild(c));
  return d;
}

function droneIcon(n, color, health) {
  const ring = health === "lost" ? "#ff5d5d" : health === "rtl" ? "#ffb547" : "#fff";
  const glyph = health === "lost" ? "✕" : String(n);
  return L.divIcon({
    className: "drone-icon", iconSize: [20, 20], iconAnchor: [10, 10],
    html: `<svg width="20" height="20" viewBox="0 0 20 20">
             <circle cx="10" cy="10" r="8" fill="${color}" stroke="${ring}" stroke-width="2"/>
             <text x="10" y="13.5" font-size="10" font-weight="700" text-anchor="middle" fill="#000">${glyph}</text></svg>`,
  });
}

function onStatus(id, s) {
  if (!s || s.online === false) {
    const d = drones[id];
    if (d) { d.card.remove(); map.removeLayer(d.marker); map.removeLayer(d.trail); map.removeLayer(d.goalLine); delete drones[id]; }
    return;
  }
  droneEntry(id).status = s;
}

function onTelemetry(t) {
  const d = droneEntry(t.id);
  d.last = Date.now(); d.t = t;
  const ll = [t.lat, t.lon];
  d.marker.setLatLng(ll);
  if (t.armed) d.trail.addLatLng(ll);
  const pts = d.trail.getLatLngs(); if (pts.length > 400) d.trail.setLatLngs(pts.slice(-400));
}

// One place decides what each card and map icon shows.
setInterval(renderDrones, 500);
function renderDrones() {
  const now = Date.now();
  for (const [id, d] of Object.entries(drones)) {
    const m = mission.drones?.[id];
    const comp = d.status?.state;                      // companion: standby/booting/ready/flying/landed/dead
    const fresh = d.last && now - d.last < 3000;
    const dead = comp === "dead" || m?.state === "lost";
    const silent = !dead && d.last && !fresh && !["standby", "dead"].includes(comp);
    let label, health;
    if (dead) { label = "lost"; health = "lost"; }
    else if (silent) { label = "no telemetry"; health = "lost"; }
    else if (fresh && d.t.failsafe && d.t.armed) { label = "failsafe RTL"; health = "rtl"; }
    else if (m && m.state && !["landed", "standby"].includes(m.state)) {
      label = m.state; health = m.state === "returning" ? "rtl" : "ok";
    } else if (fresh && d.t.armed) { label = "flying"; health = "ok"; }
    else { label = comp === "flying" ? "landed" : (comp || "standby"); health = "idle"; }

    const pill = d.card.querySelector('[data-k="state"]');
    pill.textContent = label;
    pill.className = "pill " + ({ lost: "bad", rtl: "warn", ok: "ok", idle: "idle" })[health];
    d.card.classList.toggle("dead", !!dead);
    d.card.classList.toggle("out", health === "rtl" || !!silent);

    const tele = d.card.querySelector('[data-k="tele"]');
    if (dead && !busy()) {
      tele.textContent = "killed in the last mission. Go powers it on again.";
    } else if (dead || silent) {
      const ago = d.last ? Math.round((now - d.last) / 1000) : null;
      tele.textContent = ago == null ? "no telemetry" : `no telemetry for ${ago} s`;
    } else if (fresh) {
      const t = d.t;
      tele.textContent = `${t.mode.padEnd(7)} alt ${t.alt.toFixed(0).padStart(3)} m  ${t.speed.toFixed(1)} m/s  batt ${t.battery}%`
        + (t.lag_ms ? `  lag ${t.lag_ms} ms` : "");
    } else tele.textContent = comp === "booting" ? "booting flight controller..." : "powered off, on standby";

    // Fault buttons only make sense on a drone that is flying.
    const flying = fresh && d.t.armed && !dead;
    d.card.querySelectorAll(".faults button").forEach((b) => (b.disabled = !flying && b.dataset.f !== "clear"));
    d.card.querySelector('[data-f="cut"]').classList.toggle("on", now < d.cutUntil);
    d.card.querySelector('[data-f="lag"]').classList.toggle("on", !!(fresh && d.t.lag_ms));

    // On the map: drones in the current mission, and anything in the air.
    const show = (m && d.last) || (fresh && d.t.armed);
    if (show && !map.hasLayer(d.marker)) d.marker.addTo(map);
    if (!show && map.hasLayer(d.marker)) map.removeLayer(d.marker);
    d.marker.setIcon(droneIcon(d.n, d.color, health === "idle" ? "ok" : health));
    const goal = m?.goal;
    d.goalLine.setLatLngs(goal && fresh && health === "ok" ? [[d.t.lat, d.t.lon], goal] : []);
  }
}

function fmtClock(t) {
  return t == null ? "–" : `${Math.floor(t / 60)}:${String(Math.floor(t % 60)).padStart(2, "0")}`;
}

function onMissionState(s) {
  mission = s && s.phase ? s : { phase: "idle" };
  $("phase").textContent = PHASE_LABEL[mission.phase] || mission.phase;
  $("clock").textContent = fmtClock(mission.t);
  const found = (mission.found || []).filter(Boolean);
  $("foundCount").textContent = mission.n_targets ? `${found.length} / ${mission.n_targets}` : "–";
  $("coverage").textContent = mission.coverage != null && mission.t != null ? `${Math.round(mission.coverage * 100)} %` : "–";
  (mission.found || []).forEach((f, i) => {
    if (f && !layers.found[i]) {
      layers.found[i] = L.marker([f.lat, f.lon], { icon: L.divIcon({ className: "", iconSize: [22, 22], iconAnchor: [11, 11], html: `<div class="target-pin found">✓</div>` }) })
        .bindTooltip(`Target ${i + 1}: found by ${f.by} at ${f.t.toFixed(0)} s`, { permanent: true, direction: "right" })
        .addTo(map);
    }
  });
  if (busy() && ui.mode) setMode(null);
  refreshGo();
  renderDrones();
}

// The running mission's request, retained by the mission node: after a
// reload, redraw the area, targets and last-seen point and select the swarm.
function onSetup(s) {
  if (!s || !s.polygon) return;
  if (restoredSetup === s.started_at) return;
  restoredSetup = s.started_at;
  if (JSON.stringify(s.polygon) === JSON.stringify(ui.polygon)
      && JSON.stringify(s.targets) === JSON.stringify(ui.targets)) return;   // our own Go
  clearSetup();
  ui.polygon = s.polygon.map((p) => [p[0], p[1]]);
  layers.polygon = L.polygon(ui.polygon, { color: "#4cc2ff", weight: 2, fillOpacity: 0.05 }).addTo(map);
  if (s.sigma_m) { $("sigma").value = s.sigma_m; $("sigmaVal").textContent = `${s.sigma_m} m`; }
  if (s.last_seen) setLastSeen(L.latLng(s.last_seen[0], s.last_seen[1]));
  (s.targets || []).forEach((t) => addTarget(L.latLng(t[0], t[1])));
  ui.nDrones = s.n_drones || 3; selectSeg("countSeg", "n", ui.nDrones);
  ui.planner = s.planner || "probability"; selectSeg("plannerSeg", "p", ui.planner);
  map.fitBounds(layers.polygon.getBounds(), { padding: [30, 30] });
  refreshGo();
}

// Belief map: bright = likely to hold an unfound target. Fades as drones search.
function onGrid(g) {
  if (!g || !g.cells) {
    if (layers.heat) { map.removeLayer(layers.heat); layers.heat = null; }
    return;
  }
  const canvas = document.createElement("canvas");
  canvas.width = g.nx; canvas.height = g.ny;
  const ctx = canvas.getContext("2d");
  const img = ctx.createImageData(g.nx, g.ny);
  for (let row = 0; row < g.ny; row++) {
    for (let col = 0; col < g.nx; col++) {
      const v = g.cells[row * g.nx + col];
      const p = ((g.ny - 1 - row) * g.nx + col) * 4;   // canvas row 0 is north
      if (v < 0) { img.data[p + 3] = 0; continue; }
      const x = v / 255;
      img.data[p] = 255;
      img.data[p + 1] = Math.round(220 * (1 - x));
      img.data[p + 2] = Math.round(40 * (1 - x));
      img.data[p + 3] = Math.round(25 + 175 * Math.sqrt(x));
    }
  }
  ctx.putImageData(img, 0, 0);
  const bounds = [g.sw, g.ne];
  if (!layers.heat) layers.heat = L.imageOverlay(canvas.toDataURL(), bounds, { opacity: 0.75, className: "heat" }).addTo(map);
  else { layers.heat.setUrl(canvas.toDataURL()); layers.heat.setBounds(L.latLngBounds(bounds)); }
  const el = layers.heat.getElement(); if (el) el.style.imageRendering = "pixelated";
}

const END_REASON = {
  "all targets found": "All targets found.",
  "area fully searched": "Ended: whole area searched to a 95 % detection chance without finding every target.",
  "stopped by operator": "Stopped by the operator.",
  "no drones left": "Ended: no drones left searching.",
  "time limit": "Ended: time limit reached.",
};

function onReport(r) {
  const box = $("report");
  if (!r || !r.planner) { box.classList.add("hidden"); box.innerHTML = ""; return; }
  const fmt = (s) => (s == null ? "not found" : `${s.toFixed(0)} s`);
  const rows = r.targets.map((t, i) => `<tr><td>Target ${i + 1}</td><td>${fmt(t.t)}</td><td>${t.by || "–"}</td></tr>`).join("");
  const c = r.comparison || {};
  const p = c.probability || {}, s = c.sweep || {};
  const better = p.median_time_all_found_s != null && s.median_time_all_found_s != null
    ? (p.median_time_all_found_s <= s.median_time_all_found_s ? "probability" : "sweep") : null;
  const short = (reason) => reason.split(/[,(]/)[0].trim();
  const lost = r.drones_lost.length
    ? `Out of the search: ${r.drones_lost.map((d) => `${d.id} (${short(d.reason)})`).join(", ")}`
      + (r.planner === "sweep" ? `; ${plural(r.handovers, "handover")} of unfinished lanes.` : ".")
    : "";
  let compare = "";
  if (c.pending) {
    const pct = Math.round((100 * c.done) / c.total);
    compare = `<p class="hint">Comparing with the other planner on the same scenario: ${c.done} / ${c.total} headless runs...</p>
      <div class="bar"><div style="width:${pct}%"></div></div>`;
  } else if (c.method) {
    compare = `
    <table>
      <tr><th>Same scenario, ${c.method.match(/\d+/)?.[0] || ""} headless runs</th><th>Median time, all found</th><th>All found</th></tr>
      <tr><td class="${better === "probability" ? "win" : ""}">Probability map</td><td>${fmt(p.median_time_all_found_s)}</td><td>${Math.round(p.all_found_rate * 100)} %</td></tr>
      <tr><td class="${better === "sweep" ? "win" : ""}">Plain sweep</td><td>${fmt(s.median_time_all_found_s)}</td><td>${Math.round(s.all_found_rate * 100)} %</td></tr>
    </table>
    <p class="hint">${c.method}.</p>`;
  } else if (c.error) compare = `<p class="hint bad">Comparison failed: ${c.error}</p>`;
  box.innerHTML = `
    <h2>Mission report</h2>
    <p>${END_REASON[r.end_reason] || ""} ${r.planner === "sweep" ? "Plain sweep" : "Probability map"}, ${plural(r.drones, "drone")},
       searched for ${r.search_time_s.toFixed(0)} s, ${Math.round(r.coverage * 100)} % of the area covered. ${lost}</p>
    <table><tr><th>This run</th><th>Time to find</th><th>By</th></tr>${rows}</table>
    ${compare}`;
  box.classList.remove("hidden");
}

function logItem(line) {
  const li = document.createElement("li");
  const stamp = line.t == null ? "⚠" : line.pre ? `go+${Math.round(line.t)} s` : `${Math.round(line.t)} s`;
  li.innerHTML = `<span class="stamp"></span> <b></b>`;
  li.querySelector(".stamp").textContent = stamp.padStart(8);
  li.querySelector("b").textContent = line.text;
  if (line.pre) li.className = "pre";
  if (line.kind === "rejected") li.className = "rejected";
  return li;
}
// The whole log comes retained from the mission node, so a reload keeps it.
function onLog(l) {
  const ol = $("log");
  const rejected = [...ol.querySelectorAll("li.rejected")];
  ol.innerHTML = "";
  (l?.lines || []).forEach((line) => ol.prepend(logItem(line)));
  rejected.forEach((li) => ol.prepend(li));
}
function onEvent(e) {
  if (e.kind !== "rejected") return;          // normal lines arrive through the retained log
  rejection = e.text;
  $("log").prepend(logItem(e));
  refreshGo();
}

function resetLive() {
  for (const d of Object.values(drones)) { d.trail.setLatLngs([]); d.goalLine.setLatLngs([]); }
  layers.found.forEach((m) => m && map.removeLayer(m)); layers.found = [];
  if (layers.heat) { map.removeLayer(layers.heat); layers.heat = null; }
  $("report").classList.add("hidden"); $("report").innerHTML = "";
  $("log").innerHTML = "";
}

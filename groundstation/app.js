// SwarmSearch ground station.
// Talks only MQTT (over WebSocket) to the broker. It never touches MAVLink:
// it sends a mission to the mission node, shows what the drones report, and
// can inject faults into the simulated drones.

const BROKER = `ws://${location.hostname || "localhost"}:9001`;
const COLORS = ["#4cc2ff", "#ff7ad9", "#ffd166", "#7cf29c", "#c3a6ff"];
const START = [18.5204, 73.8567]; // map starts here; pan anywhere you like

// ------------------------------------------------------------------ map
const map = L.map("map", { zoomControl: true }).setView(START, 16);
L.tileLayer(
  "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
  { maxZoom: 19, attribution: "Imagery © Esri, Maxar, Earthstar Geographics" }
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
const drones = {}; // id -> {marker, trail, goalLine, color, last, card}
let mission = { phase: "idle" };

const $ = (id) => document.getElementById(id);

function setMode(mode) {
  ui.mode = ui.mode === mode ? null : mode;
  $("drawBtn").classList.toggle("active", ui.mode === "draw");
  $("targetBtn").classList.toggle("active", ui.mode === "target");
  $("seenBtn").classList.toggle("active", ui.mode === "seen");
  $("finishBtn").classList.toggle("hidden", ui.mode !== "draw");
  if (ui.mode === "draw") { clearPolygon(); }
}

function clearPolygon() {
  ui.polygon = [];
  if (layers.polygon) map.removeLayer(layers.polygon);
  if (layers.drawLine) map.removeLayer(layers.drawLine);
  layers.polygon = layers.drawLine = null;
  refreshGo();
}

function finishPolygon() {
  if (ui.polygon.length < 3) return;
  if (layers.drawLine) map.removeLayer(layers.drawLine);
  layers.drawLine = null;
  layers.polygon = L.polygon(ui.polygon, { color: "#4cc2ff", weight: 2, fillOpacity: 0.05 }).addTo(map);
  setMode(null);
  refreshGo();
}

function addTarget(latlng) {
  ui.targets.push([latlng.lat, latlng.lng]);
  const i = ui.targets.length;
  layers.targets.push(
    L.marker(latlng, { icon: L.divIcon({ className: "target-icon", html: "❔", iconSize: [16, 16] }) })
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
}

map.on("click", (e) => {
  if (ui.mode === "draw") {
    ui.polygon.push([e.latlng.lat, e.latlng.lng]);
    if (layers.drawLine) map.removeLayer(layers.drawLine);
    layers.drawLine = L.polyline(ui.polygon, { color: "#4cc2ff", dashArray: "5 5" }).addTo(map);
  } else if (ui.mode === "target") {
    addTarget(e.latlng);
  } else if (ui.mode === "seen") {
    setLastSeen(e.latlng);
    setMode(null);
  }
});
map.on("dblclick", () => ui.mode === "draw" && finishPolygon());

function clearAll() {
  setMode(null);
  clearPolygon();
  layers.targets.forEach((m) => map.removeLayer(m));
  layers.found.forEach((m) => map.removeLayer(m));
  layers.targets = []; layers.found = []; ui.targets = [];
  if (layers.seen) map.removeLayer(layers.seen);
  if (layers.seenRing) map.removeLayer(layers.seenRing);
  if (layers.heat) map.removeLayer(layers.heat);
  layers.seen = layers.seenRing = layers.heat = null;
  ui.lastSeen = null;
  refreshGo();
}

// A ready-made scenario around the map centre: 500 m x 350 m area,
// 3 targets scattered around a last-seen point.
function demoScenario() {
  clearAll();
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

function refreshGo() {
  const ready = ui.polygon.length >= 3 && layers.polygon && ui.targets.length > 0;
  const busy = ["booting", "takeoff", "searching", "starting"].includes(mission.phase);
  $("goBtn").disabled = !ready || busy || !client.connected;
  $("goHint").textContent = !client.connected ? "Waiting for the broker..."
    : !ready ? "Draw an area and hide at least one target."
    : busy ? "Mission running." : "Ready.";
}

// --------------------------------------------------------------- buttons
$("drawBtn").onclick = () => setMode("draw");
$("finishBtn").onclick = finishPolygon;
$("clearBtn").onclick = clearAll;
$("demoBtn").onclick = demoScenario;
$("targetBtn").onclick = () => setMode("target");
$("seenBtn").onclick = () => setMode("seen");
$("sigma").oninput = (e) => {
  $("sigmaVal").textContent = `${e.target.value} m`;
  if (layers.seenRing) layers.seenRing.setRadius(+e.target.value);
};
document.querySelectorAll("#countSeg button").forEach((b) => (b.onclick = () => {
  document.querySelectorAll("#countSeg button").forEach((x) => x.classList.remove("on"));
  b.classList.add("on"); ui.nDrones = +b.dataset.n;
}));
document.querySelectorAll("#plannerSeg button").forEach((b) => (b.onclick = () => {
  document.querySelectorAll("#plannerSeg button").forEach((x) => x.classList.remove("on"));
  b.classList.add("on"); ui.planner = b.dataset.p;
}));
$("goBtn").onclick = () => {
  resetLive();
  publish("swarm/mission/start", {
    polygon: ui.polygon, targets: ui.targets, last_seen: ui.lastSeen,
    sigma_m: +$("sigma").value, n_drones: ui.nDrones, planner: ui.planner,
  });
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
  else if (topic === "swarm/mission/state") onMissionState(msg);
  else if (topic === "swarm/mission/grid") onGrid(msg);
  else if (topic === "swarm/mission/event") logLine(msg.t, msg.text);
  else if (topic === "swarm/mission/report") onReport(msg);
});
function publish(topic, payload) { client.publish(topic, JSON.stringify(payload)); }

// ------------------------------------------------------------ live view
function droneEntry(id) {
  if (drones[id]) return drones[id];
  const color = COLORS[(parseInt(id.replace(/\D/g, "")) - 1) % COLORS.length];
  const card = document.createElement("div");
  card.className = "drone"; card.style.setProperty("--c", color);
  card.innerHTML = `
    <div class="top"><span class="name">${id}</span><span class="pill" data-k="state">–</span></div>
    <div class="tele" data-k="tele">–</div>
    <div class="faults">
      <button class="tiny danger" data-f="kill" title="Total loss: flight controller and companion go silent">Kill</button>
      <button class="tiny" data-f="cut" title="Radio link down for 15 s. The drone's own failsafe sends it home after 5 s.">Cut link 15 s</button>
      <button class="tiny" data-f="lag" title="Add 1.5 s latency to everything the drone sends and receives">Lag 1.5 s</button>
      <button class="tiny ghost" data-f="clear">Clear</button>
    </div>`;
  card.querySelector('[data-f="kill"]').onclick = () => fault(id, { type: "kill" });
  card.querySelector('[data-f="cut"]').onclick = () => fault(id, { type: "link_cut", seconds: 15 });
  card.querySelector('[data-f="lag"]').onclick = () => fault(id, { type: "lag", ms: 1500 });
  card.querySelector('[data-f="clear"]').onclick = () => fault(id, { type: "clear" });
  $("drones").appendChild(card);
  const d = drones[id] = {
    color, card, last: 0,
    marker: L.marker(START, { icon: droneIcon(id, color, "ok") }).addTo(map),
    trail: L.polyline([], { color, weight: 2, opacity: 0.8 }).addTo(map),
    goalLine: L.polyline([], { color, weight: 1, dashArray: "3 6", opacity: 0.9 }).addTo(map),
  };
  [...$("drones").children].sort((a, b) => a.textContent.localeCompare(b.textContent)).forEach((c) => $("drones").appendChild(c));
  return d;
}

function droneIcon(id, color, health) {
  const ring = health === "lost" ? "#ff5d5d" : health === "rtl" ? "#ffb547" : "#fff";
  const glyph = health === "lost" ? "✕" : "";
  return L.divIcon({
    className: "drone-icon", iconSize: [80, 20], iconAnchor: [9, 9],
    html: `<svg width="18" height="18" viewBox="0 0 18 18" style="vertical-align:middle">
             <circle cx="9" cy="9" r="7" fill="${color}" stroke="${ring}" stroke-width="2"/>
             <text x="9" y="12.5" font-size="10" text-anchor="middle" fill="#000">${glyph}</text></svg> ${id}`,
  });
}

function onTelemetry(t) {
  const d = droneEntry(t.id);
  d.last = Date.now(); d.t = t;
  const ll = [t.lat, t.lon];
  d.marker.setLatLng(ll);
  if (t.armed) d.trail.addLatLng(ll);
  const pts = d.trail.getLatLngs(); if (pts.length > 400) d.trail.setLatLngs(pts.slice(-400));
  d.card.querySelector('[data-k="tele"]').textContent =
    `${t.mode.padEnd(7)} alt ${t.alt.toFixed(0).padStart(3)} m  ${t.speed.toFixed(1)} m/s  batt ${t.battery}%` + (t.lag_ms ? `  lag ${t.lag_ms} ms` : "");
}

// Stale telemetry = lost link, shown even before the mission node decides.
setInterval(() => {
  for (const [id, d] of Object.entries(drones)) {
    const silent = d.last && Date.now() - d.last > 3000;
    const m = mission.drones?.[id];
    const state = m?.state || (silent ? "silent" : d.t?.state || "–");
    const health = state === "lost" || silent ? "lost" : state === "returning" || d.t?.failsafe ? "rtl" : "ok";
    d.marker.setIcon(droneIcon(id, d.color, health));
    const pill = d.card.querySelector('[data-k="state"]');
    pill.textContent = silent && state !== "lost" ? "no telemetry" : (d.t?.failsafe ? "failsafe RTL" : state);
    pill.className = "pill " + (health === "lost" ? "bad" : health === "rtl" ? "warn" : "ok");
    d.card.classList.toggle("out", health !== "ok");
    const goal = m?.goal;
    d.goalLine.setLatLngs(goal && d.t && health === "ok" ? [[d.t.lat, d.t.lon], goal] : []);
  }
}, 500);

function onMissionState(s) {
  mission = s;
  $("phase").textContent = s.phase;
  $("clock").textContent = s.t == null ? "–" : `${Math.floor(s.t / 60)}:${String(Math.floor(s.t % 60)).padStart(2, "0")}`;
  const found = (s.found || []).filter(Boolean);
  $("foundCount").textContent = `${found.length} / ${s.n_targets}`;
  $("coverage").textContent = `${Math.round((s.coverage || 0) * 100)} %`;
  (s.found || []).forEach((f, i) => {
    if (f && !layers.found[i]) {
      layers.found[i] = L.marker([f.lat, f.lon], { icon: L.divIcon({ className: "target-icon", html: "✅", iconSize: [18, 18] }) })
        .bindTooltip(`Target ${i + 1}: found by ${f.by} at ${f.t} s`, { permanent: true, direction: "right" })
        .addTo(map);
    }
  });
  refreshGo();
}

// Belief map: bright = likely to hold an unfound target. Fades as drones search.
function onGrid(g) {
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

function onReport(r) {
  const box = $("report");
  if (!r || !r.planner) { box.classList.add("hidden"); return; }
  const fmt = (s) => (s == null ? "not found" : `${s.toFixed(0)} s`);
  const rows = r.targets.map((t, i) => `<tr><td>Target ${i + 1}</td><td>${fmt(t.t)}</td><td>${t.by || "–"}</td></tr>`).join("");
  const c = r.comparison || {};
  const p = c.probability || {}, s = c.sweep || {};
  const better = p.median_time_all_found_s != null && s.median_time_all_found_s != null
    ? (p.median_time_all_found_s <= s.median_time_all_found_s ? "probability" : "sweep") : null;
  box.innerHTML = `
    <h2>Mission report</h2>
    <p>${r.planner} planner, ${r.drones} drones, searched for ${r.search_time_s.toFixed(0)} s,
       ${Math.round(r.coverage * 100)} % of the area covered.
       ${r.drones_lost.length ? `Lost: ${r.drones_lost.map((d) => d.id).join(", ")} (${r.handovers} handovers).` : ""}</p>
    <table><tr><th>This run</th><th>Time to find</th><th>By</th></tr>${rows}</table>
    ${c.method ? `
    <table>
      <tr><th>Same scenario, ${c.method.match(/\d+/)?.[0] || ""} headless runs</th><th>Median time, all found</th><th>All found</th></tr>
      <tr><td class="${better === "probability" ? "win" : ""}">Probability map</td><td>${fmt(p.median_time_all_found_s)}</td><td>${Math.round(p.all_found_rate * 100)} %</td></tr>
      <tr><td class="${better === "sweep" ? "win" : ""}">Plain sweep</td><td>${fmt(s.median_time_all_found_s)}</td><td>${Math.round(s.all_found_rate * 100)} %</td></tr>
    </table>
    <p class="hint">${c.method}.</p>` : ""}`;
  box.classList.remove("hidden");
}

function logLine(t, text) {
  const li = document.createElement("li");
  li.innerHTML = `${String(Math.round(t)).padStart(4)} s  <b></b>`;
  li.querySelector("b").textContent = text;
  $("log").prepend(li);
}

function resetLive() {
  for (const d of Object.values(drones)) { d.trail.setLatLngs([]); d.goalLine.setLatLngs([]); }
  layers.found.forEach((m) => m && map.removeLayer(m)); layers.found = [];
  if (layers.heat) { map.removeLayer(layers.heat); layers.heat = null; }
  $("report").classList.add("hidden"); $("log").innerHTML = "";
}

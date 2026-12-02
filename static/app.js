"use strict";
const $ = (s) => document.querySelector(s);
const $$ = (s) => document.querySelectorAll(s);
let TOKEN = null;
let META = null;

/* ---- tabs ---- */
$$(".tab").forEach((t) => t.addEventListener("click", () => {
  $$(".tab").forEach((x) => x.classList.remove("active"));
  $$(".panel").forEach((x) => x.classList.remove("active"));
  t.classList.add("active");
  $("#tab-" + t.dataset.tab).classList.add("active");
}));

/* ---- helpers ---- */
const esc = (s) => String(s).replace(/[&<>"]/g, (c) =>
  ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));

async function postJSON(url, body) {
  const r = await fetch(url, {
    method: "POST", headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  return r.json();
}

async function uploadFile(file) {
  const fd = new FormData();
  fd.append("file", file);
  const r = await fetch("/api/upload", { method: "POST", body: fd });
  return r.json();
}

function needLog(errEl) {
  if (!TOKEN) { errEl.textContent = "Load a log first (Log tab)."; return true; }
  return false;
}

function busy(btn, on, label) {
  btn.disabled = on;
  if (on) { btn.dataset.lbl = btn.textContent; btn.textContent = "Working…"; }
  else { btn.textContent = label || btn.dataset.lbl || btn.textContent; }
}

/* ---- Log ---- */
function renderIdTable(ids) {
  let h = "<table><tr><th>CAN ID</th><th>Frames</th><th>DLC</th><th>Cycle (ms)</th></tr>";
  ids.forEach((x) => {
    h += "<tr class='idrow' data-id='" + esc(x.id) + "' style='cursor:pointer' title='Watch this ID'>" +
      "<td class='mono'>" + x.id + "</td><td>" + x.frames +
      "</td><td>" + x.dlc + "</td><td>" + x.cycle_ms + "</td></tr>";
  });
  $("#idTableWrap").innerHTML = h + "</table>";
  $$("#idTableWrap tr.idrow").forEach((tr) => {
    tr.onclick = () => {
      $("#inspId").value = tr.dataset.id;
      inspectId(tr.dataset.id);
    };
  });
}

function renderInspect(j) {
  const out = $("#inspOut");
  if (!j || !j.bytes) { out.innerHTML = ""; return; }
  let h = "<div class='mk' style='margin-bottom:8px'>Watching <b class='mono'>" + esc(j.id) +
    "</b> — " + j.frames.toLocaleString() + " frames · DLC " + j.dlc +
    " · ~" + j.cycle_ms + " ms. <span class='hint'>held = few stable values (gear/lock); counter = ticks every frame</span></div>";
  h += "<table><tr><th>byte</th><th>kind</th><th>changes</th><th>values seen</th><th>change timeline (t+sec → value)</th></tr>";
  j.bytes.forEach((b) => {
    const kindCls = b.kind === "held" ? "ok" : (b.kind === "counter" ? "mut" : (b.kind === "constant" ? "mut" : "warn"));
    const vals = (b.values || []).join(" ");
    let tl = (b.timeline || []).map((e) =>
      "<span class='tl'>" + e.t.toFixed(3) + "s→<b class='mono'>" + e.value + "</b></span>"
    ).join(" ");
    if (b.truncated) tl += " <span class='hint'>+" + b.truncated + " more</span>";
    if (b.kind === "constant") tl = "<span class='hint'>never changed</span>";
    if (b.kind === "counter" && b.changes > 20)
      tl = "<span class='hint'>ticks every frame — ignore for gear/button</span>";
    h += "<tr class='kind-" + b.kind + "'><td class='mono'>[" + b.byte + "]</td>" +
      "<td class='" + kindCls + "'>" + b.kind + "</td>" +
      "<td>" + b.changes + "</td>" +
      "<td class='mono'>" + esc(vals) + "</td>" +
      "<td class='tlcell'>" + tl + "</td></tr>";
  });
  out.innerHTML = h + "</table>";
}

async function inspectId(id) {
  const err = $("#inspErr"); err.textContent = "";
  if (needLog(err)) return;
  const want = (id || $("#inspId").value || "").trim();
  if (!want) { err.textContent = "Pick a CAN ID."; return; }
  $("#inspId").value = want;
  busy($("#inspBtn"), true);
  try {
    const j = await postJSON("/api/inspect", { token: TOKEN, id: want });
    if (j.error) err.textContent = j.error;
    else renderInspect(j);
  } catch (ex) { err.textContent = ex; }
  busy($("#inspBtn"), false, "Watch");
}

$("#inspBtn").onclick = () => inspectId();
$("#inspId").addEventListener("keydown", (e) => {
  if (e.key === "Enter") inspectId();
});

$("#logBtn").onclick = async () => {
  const err = $("#logErr"); err.textContent = "";
  const f = $("#logFile").files[0];
  if (!f) { err.textContent = "Choose a file."; return; }
  busy($("#logBtn"), true);
  try {
    const j = await uploadFile(f);
    if (j.error) { err.textContent = j.error; }
    else {
      TOKEN = j.token;
      META = j.meta || {};
      renderMeta();
      const st = $("#logStatus");
      st.textContent = j.filename + " · " + j.frames.toLocaleString() + " frames · " + j.n_ids + " IDs";
      st.className = "badge loaded";
      const info = $("#logInfo");
      info.hidden = false;
      info.innerHTML = "Loaded <b>" + esc(j.filename) + "</b> — " +
        j.frames.toLocaleString() + " frames across " + j.n_ids + " CAN IDs. " +
        "Click any ID below to watch which bytes changed.";
      renderIdTable(j.ids);
      $("#inspOut").innerHTML = "";
      $("#inspErr").textContent = "";
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#logBtn"), false, "Load log");
};

/* ---- Live capture ---- */
let LIVE = { connected: false, timer: null, seq: 0, ids: {}, watchId: null, watchBytes: [] };

function lvRender() {
  const keys = Object.keys(LIVE.ids).sort();
  if (!keys.length) { $("#lvMon").innerHTML = "<p class='hint'>Waiting for frames…</p>"; return; }
  let h = "<table><tr><th>ID</th><th>last data</th><th>count</th><th>dir</th></tr>";
  keys.forEach((k) => { const r = LIVE.ids[k]; h += "<tr data-wid='" + k + "' style='cursor:pointer'><td class='mono'>" + k + "</td><td class='mono'>" + esc(r.data) + "</td><td>" + r.count + "</td><td>" + r.dir + "</td></tr>"; });
  $("#lvMon").innerHTML = h + "</table>";
}
async function lvPoll() {
  if (!LIVE.connected) return;
  try {
    const r = await fetch("/api/live/frames?since=" + LIVE.seq);
    const j = await r.json();
    if (j.seq) LIVE.seq = j.seq;
    (j.frames || []).forEach((f) => {
      const e = LIVE.ids[f.id_hex] || (LIVE.ids[f.id_hex] = { count: 0, data: "", dir: f.dir });
      e.count++; e.data = f.data_hex; e.dir = f.dir;
      if (LIVE.watchId !== null && f.id === LIVE.watchId && Array.isArray(f.data)) {
        f.data.forEach((val, i) => {
          const b = LIVE.watchBytes[i] || (LIVE.watchBytes[i] = { cur: val, distinct: new Set(), changes: 0, flash: false });
          b.flash = (val !== b.cur);
          if (b.flash) b.changes++;
          b.cur = val; b.distinct.add(val);
        });
      }
    });
    lvRender();
    if (LIVE.watchId !== null) renderWatch();
    $("#lvStatus").textContent = "connected · " + Object.keys(LIVE.ids).length + " IDs";
  } catch (ex) { /* transient */ }
}

function renderWatch() {
  if (LIVE.watchId === null) return;
  const idh = "0x" + LIVE.watchId.toString(16).toUpperCase();
  let h = "<div class='mk' style='margin-bottom:6px'>Watching " + idh + " — shift / press and watch a byte change</div>";
  if (!LIVE.watchBytes.length) { $("#lvWatchOut").innerHTML = h + "<p class='hint'>Waiting for this ID on the bus…</p>"; return; }
  h += "<table><tr><th>byte</th><th>value</th><th>binary</th><th>changes</th><th>distinct values seen</th></tr>";
  LIVE.watchBytes.forEach((b, i) => {
    const hex = "0x" + b.cur.toString(16).toUpperCase().padStart(2, "0");
    const bin = b.cur.toString(2).padStart(8, "0");
    const dv = Array.from(b.distinct).sort((x, y) => x - y)
      .map((v) => v.toString(16).toUpperCase().padStart(2, "0")).slice(0, 14).join(" ");
    h += "<tr><td>" + i + "</td><td class='mono " + (b.flash ? "warn" : "") + "'>" + hex +
      "</td><td class='mono'>" + bin + "</td><td>" + b.changes +
      "</td><td class='mono'>" + dv + " <span class='pill'>" + b.distinct.size + "</span></td></tr>";
  });
  $("#lvWatchOut").innerHTML = h + "</table>";
}
function lvSetWatch(idStr) {
  const s = (idStr || "").trim().toLowerCase().replace(/^0x/, "");
  if (!s) { LIVE.watchId = null; LIVE.watchBytes = []; $("#lvWatchOut").hidden = true; return; }
  const id = parseInt(s, 16);
  if (isNaN(id)) { $("#lvErr").textContent = "Enter a hex ID like 0x318."; return; }
  LIVE.watchId = id; LIVE.watchBytes = [];
  $("#lvWatch").value = "0x" + id.toString(16).toUpperCase();
  $("#lvWatchOut").hidden = false;
  renderWatch();
}
$("#lvWatchBtn").onclick = () => lvSetWatch($("#lvWatch").value);
$("#lvWatchClear").onclick = () => lvSetWatch("");
$("#lvMon").onclick = (e) => { const tr = e.target.closest("tr[data-wid]"); if (tr) lvSetWatch(tr.getAttribute("data-wid")); };
$("#lvConnect").onclick = async () => {
  const err = $("#lvErr"); err.textContent = "";
  busy($("#lvConnect"), true);
  try {
    const j = await postJSON("/api/live/connect", {
      driver: $("#lvDriver").value, bitrate: $("#lvBitrate").value,
      channel: $("#lvChannel").value, listen_only: $("#lvListen").checked,
      serial_port: $("#lvPort").value,
    });
    if (j.error) { err.textContent = j.error; }
    else {
      LIVE.connected = true; LIVE.seq = 0; LIVE.ids = {};
      $("#lvStatus").textContent = "connected · " + ((j.driver && j.driver.name) || "");
      $("#lvStatus").className = "badge loaded";
      $("#lvSim").hidden = ($("#lvDriver").value !== "simulator");
      if (LIVE.timer) clearInterval(LIVE.timer);
      LIVE.timer = setInterval(lvPoll, 600);
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#lvConnect"), false, "Connect");
};
$("#lvDisconnect").onclick = async () => {
  try { await postJSON("/api/live/disconnect", {}); } catch (ex) { /* ignore */ }
  LIVE.connected = false; if (LIVE.timer) clearInterval(LIVE.timer);
  $("#lvStatus").textContent = "not connected"; $("#lvStatus").className = "badge muted";
  $("#lvSim").hidden = true;
};
async function lvLoadPorts() {
  try {
    const r = await fetch("/api/live/ports"); const j = await r.json();
    const sel = $("#lvPort"); const cur = sel.value;
    sel.innerHTML = "<option value=''>(none)</option>" +
      (j.ports || []).map((p) => "<option value='" + esc(p.device) + "'>" + esc(p.device) +
        (p.description ? " — " + esc(p.description) : "") + "</option>").join("");
    sel.value = cur;
    if (!(j.ports || []).length) {
      sel.innerHTML = "<option value=''>(no serial ports — install pyserial / check the reader)</option>";
    }
  } catch (ex) { /* ignore */ }
}
$("#lvPorts").onclick = lvLoadPorts;
lvLoadPorts();
$$(".lvsim").forEach((b) => b.onclick = () => postJSON("/api/live/sim/trigger", { event: b.dataset.ev }));
$("#rvStart").onclick = async () => {
  const err = $("#lvErr"); err.textContent = "";
  if (!LIVE.connected) { err.textContent = "Connect first."; return; }
  const j = await postJSON("/api/live/record/start", {
    make: $("#rvMake").value, model: $("#rvModel").value, year: $("#rvYear").value,
    action: $("#rvAction").value, count: $("#rvCount").value,
  });
  if (j.error) { err.textContent = j.error; return; }
  $("#rvStart").hidden = true; $("#rvStop").hidden = false; $("#rvState").textContent = "recording…";
};
$("#rvStop").onclick = async () => {
  const j = await postJSON("/api/live/record/stop", {});
  $("#rvStop").hidden = true; $("#rvStart").hidden = false; $("#rvState").textContent = "";
  if (j.error) { $("#lvErr").textContent = j.error; return; }
  TOKEN = j.token; META = j.meta || {}; renderMeta();
  const st = $("#logStatus");
  st.textContent = j.filename + " · " + j.frames.toLocaleString() + " frames · " + j.n_ids + " IDs";
  st.className = "badge loaded";
  const done = $("#rvDone"); done.hidden = false;
  done.innerHTML = "Recorded <b>" + esc(j.filename) + "</b> — " + j.frames.toLocaleString() +
    " frames, " + j.n_ids + " IDs. <b>Loaded into the analysis</b> — click an ID on the Log tab to watch bytes. " +
    "<a href='/api/live/download?token=" + encodeURIComponent(j.token) + "'>Download file</a>";
  renderIdTable(j.ids || []);
  $("#inspOut").innerHTML = "";
};

/* ---- Find ---- */
$("#findBtn").onclick = async () => {
  const err = $("#findErr"); err.textContent = ""; $("#findOut").innerHTML = "";
  if (needLog(err)) return;
  busy($("#findBtn"), true);
  try {
    let baseTok = null;
    const bf = $("#fBaseline").files[0];
    if (bf) {
      const bj = await uploadFile(bf);
      if (bj.error) { err.textContent = "baseline: " + bj.error; busy($("#findBtn"), false, "Find"); return; }
      baseTok = bj.token;
    }
    const j = await postJSON("/api/find", {
      token: TOKEN, events: $("#fEvents").value.trim(), mode: $("#fMode").value,
      only_ids: $("#fOnly").value.trim(), baseline_token: baseTok,
      min_gap: $("#fMinGap").value, settle_gap: $("#fSettle").value,
      drop_implausible: $("#fDrop").checked,
    });
    if (j.error) { err.textContent = j.error; }
    else if (!j.candidates.length) { $("#findOut").innerHTML = "<p class='lede'>No candidates. Try mode=value, add a baseline, or check the event count.</p>"; }
    else {
      let h = "<table><tr><th class='rank'>#</th><th>ID</th><th>field</th><th>kind</th><th>codes</th><th>count</th><th>score</th><th>detail</th></tr>";
      j.candidates.forEach((c, i) => {
        const w = Math.max(6, Math.min(120, c.score * 110));
        h += "<tr class='" + (i === 0 ? "top1" : "") + "'><td class='rank'>" + (i + 1) +
          "</td><td class='mono'>" + c.id + "</td><td>" + esc(c.loc) +
          "</td><td><span class='pill'>" + c.kind + "</span></td><td class='mono'>" + esc(c.codes || "—") +
          "</td><td>" + c.count + "</td><td><span class='scorebar' style='width:" + w + "px'></span> " +
          c.score.toFixed(3) + "</td><td>" + esc(c.detail) + "</td></tr>";
      });
      $("#findOut").innerHTML = h + "</table>";
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#findBtn"), false, "Find");
};

/* ---- Speed / continuous ---- */
$("#contBtn").onclick = async () => {
  const err = $("#contErr"); err.textContent = ""; $("#contOut").innerHTML = "";
  if (needLog(err)) return;
  busy($("#contBtn"), true);
  try {
    const j = await postJSON("/api/continuous", { token: TOKEN, only_ids: $("#cOnly").value.trim() });
    if (j.error) { err.textContent = j.error; }
    else if (!j.candidates.length) {
      $("#contOut").innerHTML = "<p class='lede'>No continuous candidates. Make sure you drove a clear 0→speed→0 maneuver during the capture.</p>";
    } else {
      let h = "<table><tr><th class='rank'>#</th><th>ID</th><th>field</th><th>type</th><th>raw range</th><th>score</th><th>detail</th></tr>";
      j.candidates.forEach((c, i) => {
        const w = Math.max(6, Math.min(120, c.score * 110));
        const typ = c.width + "-bit" + (c.width === 16 ? " " + c.endian : "") + (c.signed ? " signed" : "");
        h += "<tr class='" + (i === 0 ? "top1" : "") + "'><td class='rank'>" + (i + 1) +
          "</td><td class='mono'>" + c.id + "</td><td>byte " + c.byte +
          "</td><td><span class='pill'>" + typ + "</span></td><td class='mono'>" + c.vmin + "–" + c.vmax +
          "</td><td><span class='scorebar' style='width:" + w + "px'></span> " + c.score.toFixed(3) +
          "</td><td>" + esc(c.detail) + "</td></tr>";
      });
      $("#contOut").innerHTML = h + "</table>";
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#contBtn"), false, "Find continuous");
};

/* ---- Gear ---- */
$("#gearBtn").onclick = async () => {
  const err = $("#gearErr"); err.textContent = ""; $("#gearOut").innerHTML = "";
  if (needLog(err)) return;
  busy($("#gearBtn"), true);
  try {
    const j = await postJSON("/api/gear", { token: TOKEN, positions: $("#gPos").value.trim(), only_ids: $("#gOnly").value.trim() });
    if (j.error) { err.textContent = j.error; }
    else if (!j.candidates.length) {
      $("#gearOut").innerHTML = "<p class='lede'>No gear-like fields. Shift through the gears during the capture and set how many positions you used.</p>";
    } else {
      let h = "<table><tr><th class='rank'>#</th><th>ID</th><th>field</th><th>held codes</th><th>dwells</th><th>score</th></tr>";
      j.candidates.forEach((c, i) => {
        const w = Math.max(6, Math.min(120, c.score * 110));
        h += "<tr class='" + (i === 0 ? "top1" : "") + "'><td class='rank'>" + (i + 1) +
          "</td><td class='mono'>" + c.id + "</td><td>byte " + c.byte + ", bit " + c.bit + ", w" + c.width +
          "</td><td class='mono'>" + c.values.join(", ") + "</td><td>" + c.dwells +
          "</td><td><span class='scorebar' style='width:" + w + "px'></span> " + c.score.toFixed(3) + "</td></tr>";
      });
      $("#gearOut").innerHTML = h + "</table>";
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#gearBtn"), false, "Find gear");
};

/* ---- Checksum ---- */
$("#chkBtn").onclick = async () => {
  const err = $("#chkErr"); err.textContent = ""; $("#chkOut").innerHTML = "";
  if (needLog(err)) return;
  busy($("#chkBtn"), true);
  try {
    const j = await postJSON("/api/checksum", { token: TOKEN, id: $("#chkId").value.trim() });
    if (j.error) { err.textContent = j.error; }
    else {
      let h = "<table><tr><th>CAN ID</th><th>Counter</th><th>Checksum</th><th>Match</th></tr>";
      j.results.forEach((x) => {
        const cs = x.checksum ? "<span class='mono'>" + esc(x.checksum) + "</span>" : "<span class='hint'>none</span>";
        const m = x.checksum_match != null
          ? (x.confirmed ? "<span class='ok'>" + x.checksum_match + "% ✓</span>"
                         : "<span class='bad'>" + x.checksum_match + "%</span>") : "—";
        h += "<tr><td class='mono'>" + x.id + "</td><td>" + (x.counters.join("<br>") || "—") +
          "</td><td>" + cs + "</td><td>" + m + "</td></tr>";
      });
      h += "</table><p class='hint'>✓ = formula reproduces the real checksum on 100% of frames.</p>";
      $("#chkOut").innerHTML = h;
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#chkBtn"), false, "Analyze");
};

/* ---- Profile ---- */
$("#profExBtn").onclick = async () => {
  const r = await fetch("/api/profile/example"); const j = await r.json();
  $("#profJson").value = JSON.stringify(j.profile, null, 2);
};
$("#profValBtn").onclick = async () => {
  const err = $("#profErr"); err.textContent = "";
  $("#profOut").innerHTML = ""; $("#profVerdict").hidden = true;
  if (needLog(err)) return;
  let profile;
  try { profile = JSON.parse($("#profJson").value); }
  catch (e) { err.textContent = "Profile JSON is invalid: " + e.message; return; }
  busy($("#profValBtn"), true);
  try {
    const j = await postJSON("/api/profile/validate", { token: TOKEN, profile });
    if (j.error) { err.textContent = j.error; }
    else {
      const v = $("#profVerdict"); v.hidden = false;
      const kind = j.verdict.startsWith("PASS") ? "pass" : j.verdict.startsWith("PARTIAL") ? "partial" : "fail";
      v.className = "verdict " + kind;
      v.textContent = j.verdict + "   ·   score " + (j.score * 100).toFixed(0) + "%";
      let h = "<table><tr><th>signal</th><th>role</th><th>status</th><th>detail</th></tr>";
      j.signals.forEach((s) => {
        h += "<tr><td>" + esc(s.name) + "</td><td><span class='pill'>" + esc(s.role) +
          "</span></td><td>" + (s.ok ? "<span class='ok'>OK</span>" : "<span class='bad'>FAIL</span>") +
          "</td><td>" + esc(s.detail) + "</td></tr>";
      });
      $("#profOut").innerHTML = h + "</table>";
    }
  } catch (ex) { err.textContent = ex; }
  busy($("#profValBtn"), false, "Validate against log");
};

/* ---- Replay ---- */
$("#repExBtn").onclick = async () => {
  const r = await fetch("/api/replay/example"); const j = await r.json();
  $("#repJson").value = JSON.stringify(j.profile, null, 2);
};
$("#repBtn").onclick = async () => {
  const err = $("#repErr"); err.textContent = ""; $("#repOut").innerHTML = "";
  if (needLog(err)) return;
  let profile;
  try { profile = JSON.parse($("#repJson").value); }
  catch (e) { err.textContent = "Decode profile JSON is invalid: " + e.message; return; }
  busy($("#repBtn"), true);
  try {
    const j = await postJSON("/api/replay", {
      token: TOKEN, profile, code: $("#repCode").value.trim(), immobilizer: $("#repImmo").checked,
    });
    if (j.error) { err.textContent = j.error; busy($("#repBtn"), false, "Run replay"); return; }
    const s = j.summary;
    let h = "<h2 class='sub'>Decoded state</h2><div class='cards'>" +
      card("ticks", s.ticks) + card("span", s.span_s + " s") +
      card("speed", (s.speed_min == null ? "—" : s.speed_min + "–" + s.speed_max + " km/h")) +
      card("gears", (s.gears.length ? s.gears.join(" ") : "—")) +
      card("ignition-on ticks", s.ignition_on_ticks) + "</div>";
    if (s.buttons.length) {
      h += "<table><tr><th>t (s)</th><th>button decoded</th></tr>";
      s.buttons.forEach((b) => { h += "<tr><td class='mono'>" + b.t + "</td><td>" + esc(b.button) + "</td></tr>"; });
      h += "</table>";
    } else {
      h += "<p class='hint'>No button symbols decoded (profile signals may be absent from this log).</p>";
    }
    if (j.immobilizer) {
      const im = j.immobilizer;
      h += "<h2 class='sub'>Immobilizer simulation <span class='sim'>READ-ONLY</span></h2><div class='cards'>" +
        card("final state", im.final_state || "—") +
        card("inhibit", im.inhibit_asserted ? "<span class='warn'>ASSERTED</span>" : "<span class='ok'>released</span>") +
        card("code", (im.code.length ? im.code.join(",") : "—")) + "</div>";
      h += stateTable("State transitions", ["t", "state", "info"], im.transitions, (x) =>
        ["<span class='mono'>" + x.t + "</span>", "<b>" + esc(x.state) + "</b>", esc(x.info)]);
      h += stateTable("Actuator actions (simulated)", ["t", "action", "method"], im.actions, (x) =>
        ["<span class='mono'>" + x.t + "</span>", (x.action === "ASSERT" ? "<span class='warn'>ASSERT</span>" : "<span class='ok'>RELEASE</span>"), esc(x.method)]);
    }
    $("#repOut").innerHTML = h;
  } catch (ex) { err.textContent = ex; }
  busy($("#repBtn"), false, "Run replay");
};

function renderMeta() {
  const m = META || {};
  const title = [m.year, m.make, m.model].filter(Boolean).join(" ");
  const action = m.action ? esc(m.action) : "";
  const labels = (m.press_labels && m.press_labels.length)
    ? m.press_labels.map(esc).join(", ") : "";
  const lm = $("#logMeta"), fm = $("#findMeta");
  if (!(title || action || labels || m.presses)) { lm.hidden = true; fm.hidden = true; return; }
  let chips = "";
  if (title) chips += "<span class='mchip'>" + esc(title) + "</span>";
  if (action) chips += "<span class='mchip hot'>" + action + "</span>";
  if (m.presses) chips += "<span class='mchip'>" + m.presses + " press entr" + (m.presses === 1 ? "y" : "ies") + "</span>";
  if (labels) chips += "<span class='mchip'>“" + labels + "”</span>";
  lm.hidden = false;
  lm.innerHTML = "<div class='mk'>Capture</div><div class='mchips'>" + chips + "</div>";
  fm.hidden = false;
  fm.innerHTML = "Hunting: <b>" + (action || "(unlabelled)") + "</b>" +
    (title ? " on " + esc(title) : "") +
    (labels ? " · you did “" + labels + "”" : "");
}

/* ---- TX Test ---- */
async function txRefresh() {
  try {
    const j = await (await fetch("/api/tx/status")).json();
    $("#txEnable").checked = !!j.enabled;
    $("#txState").textContent = j.estop ? "E-STOP latched" : (j.enabled ? "TX ON" : "TX off");
    $("#txState").className = "badge " + (j.estop ? "bad" : (j.enabled ? "loaded" : "muted"));
    $("#txSend").disabled = !j.enabled;
    if ($("#txSeqSend")) $("#txSeqSend").disabled = !j.enabled;
  } catch (ex) { /* ignore */ }
}
if ($("#txEnable")) {
  $("#txEnable").onchange = async () => { await postJSON("/api/tx/enable", { enabled: $("#txEnable").checked }); txRefresh(); };
  $("#txEstop").onclick = async () => { await postJSON("/api/tx/estop", {}); txRefresh(); };
  $("#txSend").onclick = async () => {
    const err = $("#txErr"); err.textContent = ""; $("#txOut").innerHTML = "";
    busy($("#txSend"), true);
    try {
      const body = { id: $("#txId").value, data: $("#txData").value, count: $("#txCount").value, interval_ms: $("#txInterval").value };
      if ($("#txChk").checked && TOKEN) body.checksum_token = TOKEN;
      const j = await postJSON("/api/tx/send", body);
      if (j.error) { err.textContent = j.error; }
      else {
        let h = "<div class='info'>Sent <b>" + j.count + "</b> frame(s) to <b>" + esc(j.id) + "</b> @ " + j.interval_ms + " ms · checksum: " + esc(j.checksum) + "</div>";
        h += "<table><tr><th class='rank'>#</th><th>data sent</th></tr>";
        (j.sent || []).forEach((s, i) => { h += "<tr><td class='rank'>" + i + "</td><td class='mono'>" + esc(s) + "</td></tr>"; });
        $("#txOut").innerHTML = h + "</table>";
      }
    } catch (ex) { err.textContent = ex; }
    busy($("#txSend"), false, "Send burst");
    txRefresh();
  };
  $("#txSeqSend").onclick = async () => {
    const err = $("#txErr"); err.textContent = ""; $("#txSeqOut").innerHTML = "";
    busy($("#txSeqSend"), true);
    try {
      const frames = Array.from(document.querySelectorAll("#txSeqRows .txseqrow")).map((r) => ({
        id: r.querySelector(".seqid").value.trim(),
        data: r.querySelector(".seqdata").value.trim(),
      })).filter((f) => f.id);
      if (!frames.length) { err.textContent = "Add at least one frame."; busy($("#txSeqSend"), false, "Send sequence"); return; }
      const body = { frames: frames, delay_ms: $("#txSeqDelay").value, repeat: $("#txSeqRepeat").value };
      if ($("#txChk").checked && TOKEN) body.checksum_token = TOKEN;
      const j = await postJSON("/api/tx/sequence", body);
      if (j.error) { err.textContent = j.error; }
      else {
        let h = "<div class='info'>Sent <b>" + j.frames + "</b> frame(s) · " + j.delay_ms + " ms apart · repeat " + j.repeat + "</div>";
        h += "<table><tr><th class='rank'>#</th><th>frame sent</th></tr>";
        (j.sent || []).forEach((s, i) => { h += "<tr><td class='rank'>" + i + "</td><td class='mono'>" + esc(s) + "</td></tr>"; });
        $("#txSeqOut").innerHTML = h + "</table>";
      }
    } catch (ex) { err.textContent = ex; }
    busy($("#txSeqSend"), false, "Send sequence");
    txRefresh();
  };
  function addSeqRow(id, data) {
    const row = document.createElement("div");
    row.className = "row txseqrow";
    row.style.marginBottom = "8px";
    row.innerHTML =
      "<input class='seqid mono' type='text' placeholder='0x158' style='width:92px'>" +
      "<input class='seqdata mono' type='text' placeholder='11 11 01 01 00 00 00 00' style='flex:1;min-width:180px'>" +
      "<button class='seqdel' title='remove frame' style='width:38px'>✕</button>";
    if (id) row.querySelector(".seqid").value = id;
    if (data) row.querySelector(".seqdata").value = data;
    row.querySelector(".seqdel").onclick = () => row.remove();
    $("#txSeqRows").appendChild(row);
  }
  $("#txSeqAdd").onclick = () => addSeqRow();
  addSeqRow();
  addSeqRow();
  txRefresh();
}

function card(k, v) { return "<div class='card'><div class='k'>" + esc(k) + "</div><div class='v'>" + v + "</div></div>"; }
function stateTable(title, cols, rows, fmt) {
  if (!rows || !rows.length) return "<h2 class='sub'>" + esc(title) + "</h2><p class='hint'>none</p>";
  let h = "<h2 class='sub'>" + esc(title) + "</h2><table><tr>" + cols.map((c) => "<th>" + c + "</th>").join("") + "</tr>";
  rows.forEach((r) => { h += "<tr>" + fmt(r).map((c) => "<td>" + c + "</td>").join("") + "</tr>"; });
  return h + "</table>";
}

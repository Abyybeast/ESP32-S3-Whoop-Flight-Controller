/* Field test page for the ESP32-S3 whoop (skill project-field-test). Physics + firmware: DroneSim.LiveSim
 * (sim/web/drone_model.js). Scene: SimScene (sim/live/static/js/scene.js). Gate: FieldGate (gate.js).
 * This file only routes input, tracks the course, and shows the HUD and debrief. */
(function () {
  "use strict";
  const D = window.DroneSim, G = window.FieldGate, data = window.DRONE_DATA, COURSES = window.COURSES;
  const $ = (id) => document.getElementById(id);
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const esc = (s) => String(s).replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" }[c]));

  // ---------------- state
  let variant = "A", course = COURSES[0], mode = "menu", aid = "hold", landing = false;
  let L = null, scene = null, gate = null, cam = "ikut", fpvOn = false;
  let thr = 0, stopLatched = false, ev = [], prog = null, tWall = null, sinkT = 0, crashAt = null, chargeAs = 0;

  // ---------------- menu
  for (const v of G.VARIANTS) $("selVar").insertAdjacentHTML("beforeend", `<option value="${v.id}">${v.id}: ${esc(v.name)}</option>`);
  for (const c of COURSES) $("selCourse").insertAdjacentHTML("beforeend", `<option value="${c.id}">${c.id}. ${esc(c.name)}</option>`);
  $("selVar").onchange = (e) => { variant = e.target.value; gateSummary(); };
  $("selAid").onchange = (e) => { aid = e.target.value; };
  $("selCourse").onchange = (e) => { course = COURSES.find((c) => c.id === +e.target.value); };
  const cls = (v) => (v === "not checked" ? "nc" : v);

  function gateSummary() {
    gate = G.preflight(D, data, variant);
    const c = gate.counts;
    let h = `<div>Mass ${gate.mass_g.toFixed(1)} g. <span class="ok">ok ${c.ok}</span>, <span class="marginal">marginal ${c.marginal}</span>, <span class="fail">fail ${c.fail}</span>, <span class="nc">not checked ${c["not checked"]}</span></div><ul style="margin:4px 0 0 18px; padding:0">`;
    for (const f of gate.findings) if (f.verdict === "fail" || f.verdict === "marginal")
      h += `<li class="${cls(f.verdict)}">${f.id} ${esc(f.check)}: ${esc(f.value)}<br><span class="small" style="font-weight:normal;color:#333">${esc(f.consequence)}</span></li>`;
    h += "</ul><div class='src' style='margin-top:4px'>Motor, propeller and battery numbers are still placeholders in drone_data.json, so the flight is only as true as those numbers.</div>";
    $("gateSum").innerHTML = h;
  }
  function preTable() {
    const g = gate;
    let h = `<div class="small">Variant ${esc(g.variant.id)}: ${esc(g.variant.name)}. Mass ${g.mass_g.toFixed(1)} g.</div><table class="t" style="margin-top:6px"><tr><th>ID</th><th>Check</th><th>Value</th><th>Limit (source)</th><th>Evidence</th><th>Verdict</th><th>In the field</th></tr>`;
    for (const f of g.findings) h += `<tr><td>${f.id}</td><td>${esc(f.check)}</td><td>${esc(f.value)}</td><td>${esc(f.limit)}<br><span class="src">${esc(f.limit_source)}</span></td><td class="src">${esc(f.evidence)}</td><td class="${cls(f.verdict)}">${f.verdict}</td><td>${esc(f.consequence)}</td></tr>`;
    h += `</table><h2>Not checked</h2><ul>${g.notChecked.map((s) => `<li>${esc(s)}</li>`).join("")}</ul>`;
    h += `<h2>Course (scene.json)</h2><div class="small">${esc(course.name)}: room ${course.room.ukuran.join(" x ")} m, ${course.room.gerbang.length} gates${course.room.gerbang.length ? ` of ${course.room.gerbang[0].lebar} x ${course.room.gerbang[0].tinggi} m opening` : ""}; drone radius for collisions ${course.room.r_drone} m (prop tips 96 mm span).</div>`;
    $("preBody").innerHTML = h;
  }
  $("bPre").onclick = $("bPre2").onclick = () => { if (!gate) gateSummary(); preTable(); $("pre").style.display = "flex"; };
  $("bPreClose").onclick = () => ($("pre").style.display = "none");
  $("bStart").onclick = () => start();
  $("bRestart").onclick = () => start();
  $("bMenu").onclick = $("bDebMenu").onclick = () => setMode("menu");
  $("bCam").onclick = () => cycleCam();
  $("bFpv").onclick = () => toggleFpv();
  $("bStop").onclick = () => stopMotors("STOP button");
  $("bTake").onclick = () => takeOff();
  $("bLand").onclick = () => land();
  const Z_MAX = 2.5;                                       // height hold: throttle 1.0 = 2.5 m (drone_model.js Z_REF_MAX)
  function takeOff() {
    if (mode !== "run") return;
    stopLatched = false; landing = false;
    thr = aid === "hold" ? 0.8 / Z_MAX : Math.max(thr, hoverThrNow() || 0.85);
    flash(aid === "hold" ? "Taking off to 0.8 m" : "Throttle set near hover: adjust with Up / Down");
  }
  function land() { if (mode === "run") { landing = true; flash("Landing"); } }

  function setMode(m) {
    mode = m;
    $("menu").style.display = m === "menu" ? "flex" : "none";
    $("deb").style.display = m === "debrief" ? "flex" : "none";
    $("pre").style.display = "none";
    $("hud").style.display = m === "run" ? "block" : "none";
    $("bottom").style.display = m === "run" ? "flex" : "none";
    if (m === "menu") gateSummary();
  }
  function cycleCam() {
    cam = cam === "ikut" ? "fpv" : cam === "fpv" ? "view3" : cam === "view3" ? "orbit" : "ikut";
    if (scene) scene.setKamera(cam === "fpv" ? "ikut" : cam);
    document.body.classList.toggle("fpvFull", cam === "fpv");
    if (cam === "fpv") $("fpv").style.display = "block"; else $("fpv").style.display = fpvOn ? "block" : "none";
    $("bCam").textContent = "Camera: " + { ikut: "chase", fpv: "FPV", view3: "MATLAB view(3)", orbit: "orbit" }[cam];
  }
  function toggleFpv() { fpvOn = !fpvOn; $("fpv").style.display = fpvOn || cam === "fpv" ? "block" : "none"; }

  // ---------------- run
  function newScene() {
    const old = $("scene"), c = old.cloneNode(false);       // fresh canvas: one WebGL context per course
    old.replaceWith(c);
    $("label3d").innerHTML = "";
    const f = $("fpv"), f2 = f.cloneNode(false);
    f.replaceWith(f2);
    f2.style.display = fpvOn || cam === "fpv" ? "block" : "none";
    scene = SimScene.buat(c, data.mesh, course.room, { label: $("label3d"), fpvKanvas: f2 });
    scene.setKamera(cam === "fpv" ? "ikut" : cam);
    attachTouch(c); attachTouch(f2);
  }
  function start() {
    gate = G.preflight(D, data, variant);
    L = new D.LiveSim({ ...data, room: course.room }, { ...gate.settings, altAssist: aid === "hold" });
    newScene();
    scene.resetWaktu();
    thr = 0; landing = false; stopLatched = false; ev = []; sinkT = 0; crashAt = null; chargeAs = 0; tWall = null;
    prog = { next: 0, boxT: 0, boxDone: false, landed: false, lifted: false, done: false, lastPos: L.st.pos.slice() };
    log(`Start: variant ${gate.variant.id}, ${course.name}, battery full (4.2 V open-circuit)`);
    if (aid === "hold") log("Control help: height hold (training aid, simulator only; motors, battery and firmware unchanged)");
    for (const f of gate.findings) if (f.verdict === "fail") log(`Preflight ${f.id} fail: ${f.check}. ${f.consequence}`);
    setMode("run");
  }
  function log(text) { ev.push({ t: L ? L.sesi.t : 0, text }); }
  function stopMotors(why) {
    if (mode !== "run" || !L) return;
    stopLatched = true; thr = 0;
    log(`${why}: throttle 0, motors off`);
  }

  // ---------------- input: keyboard
  const keys = new Set();
  const KEYMAP = { u: "KeyU", j: "KeyJ", q: "KeyQ", e: "KeyE", w: "KeyW", s: "KeyS", a: "KeyA", d: "KeyD", r: "KeyR", c: "KeyC", v: "KeyV", " ": "Space",
    escape: "Escape", arrowup: "ArrowUp", arrowdown: "ArrowDown", arrowleft: "ArrowLeft", arrowright: "ArrowRight", pageup: "PageUp", pagedown: "PageDown", insert: "Insert", delete: "Delete" };
  const keyId = (e) => (e.code && /^(Key|Arrow|Space|Shift|Page|Insert|Delete|Escape)/.test(e.code) ? e.code : KEYMAP[(e.key || "").toLowerCase()] || e.code);
  addEventListener("keydown", (e) => {
    if (e.ctrlKey || e.metaKey || e.altKey || e.target.tagName === "INPUT") return;
    const id = keyId(e);
    if (/^(Arrow|Space|Page)/.test(id)) e.preventDefault();
    keys.add(id);
    if (e.repeat) return;
    if (id === "Space" || id === "Escape") stopMotors("Stop key");
    if (id === "KeyR" && mode !== "menu") start();
    if (id === "KeyC") cycleCam();
    if (id === "KeyV") toggleFpv();
    if (id === "KeyT") takeOff();
    if (id === "KeyL") land();
  }, true);
  addEventListener("keyup", (e) => { keys.delete(keyId(e)); if (!e.shiftKey) { keys.delete("ShiftLeft"); keys.delete("ShiftRight"); } }, true);
  addEventListener("blur", () => keys.clear());
  document.addEventListener("click", (e) => { const b = e.target.closest("button"); if (b) b.blur(); });
  let wheelThr = 0, lastPhoneThr = 0;
  addEventListener("wheel", (e) => { if (mode !== "run") return; e.preventDefault(); wheelThr += -e.deltaY / 2000; }, { passive: false });

  // ---------------- input: on-screen hold buttons and gestures on the view
  const hold = { up: 0, down: 0, tl: 0, tr: 0 };
  document.querySelectorAll("#hold button").forEach((b) => {
    const h = b.dataset.h, off = () => (hold[h] = 0);
    b.addEventListener("pointerdown", (e) => { e.preventDefault(); hold[h] = 1; b.setPointerCapture(e.pointerId); });
    b.addEventListener("pointerup", off); b.addEventListener("pointercancel", off); b.addEventListener("lostpointercapture", off);
  });
  const gest = { x: 0, y: 0, thrRate: 0, yaw: 0 };
  function attachTouch(cv) {
    const ptr = new Map(); let g1 = null, g2 = null;
    const cen = () => { let x = 0, y = 0; for (const p of ptr.values()) { x += p[0]; y += p[1]; } return [x / ptr.size, y / ptr.size]; };
    const reset = () => { gest.x = gest.y = gest.thrRate = gest.yaw = 0; g1 = ptr.size === 1 ? cen() : null; g2 = ptr.size === 2 ? cen() : null; };
    cv.addEventListener("pointerdown", (e) => { if (e.pointerType === "mouse" && cam === "orbit") return; cv.setPointerCapture(e.pointerId); ptr.set(e.pointerId, [e.clientX, e.clientY]); reset(); });
    cv.addEventListener("pointermove", (e) => {
      if (!ptr.has(e.pointerId)) return;
      ptr.set(e.pointerId, [e.clientX, e.clientY]);
      const R = 90, p = cen();
      if (ptr.size === 1 && g1) { gest.x = clamp((p[0] - g1[0]) / R, -1, 1) * 0.5; gest.y = clamp(-(p[1] - g1[1]) / R, -1, 1) * 0.5; }
      if (ptr.size === 2 && g2) { gest.yaw = clamp((p[0] - g2[0]) / R, -1, 1) * 0.5; gest.thrRate = clamp(-(p[1] - g2[1]) / R, -1, 1) * 0.35; }
    });
    const end = (e) => { ptr.delete(e.pointerId); reset(); };
    cv.addEventListener("pointerup", end); cv.addEventListener("pointercancel", end);
  }

  // ---------------- phone link: Claude artifact room, or the local HTTPS server's WebSocket relay
  let roomApi = null;
  (async () => { try { if (window.claude && claude.use && window.FIELD_RELAY !== "ws") roomApi = await claude.use("room"); } catch (e) {} })();
  async function joinLink(code) {
    const name = "whoop-" + code;
    if (window.FIELD_RELAY === "ws") {
      const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws?code=${code}`), h = {};
      ws.onmessage = (m) => { try { const o = JSON.parse(m.data); (h[o.topic] || []).forEach((f) => f(o.data)); } catch (e) {} };
      return { emit: (t, d) => { if (ws.readyState === 1) ws.send(JSON.stringify({ topic: t, data: d })); }, on: (t, f) => (h[t] = h[t] || []).push(f), leave: () => ws.close() };
    }
    if (!roomApi) return null;
    return roomApi.join(name);
  }
  const unwrap = (m) => (m && typeof m === "object" && "data" in m && m.data && typeof m.data === "object" ? m.data : m);
  $("phoneHow").innerHTML = window.FIELD_RELAY === "ws"
    ? "Served by <b>sim/field/serve_field.py</b> on your laptop: the phone tilt sensor works here. Open the same address on the phone (same WiFi), pick \"Use this device as the controller\", enter the code."
    : "Inside Claude the phone page runs in an embedded frame, so iOS gives it no tilt sensor: you steer by dragging a finger in the box instead. For real tilt run <b>sim\\field\\serve_field.py</b> on your laptop (see README in sim/field).";

  let link = null, phone = null, phoneSeq = -1, pairCode = "", ackTimer = null;
  $("bPair").onclick = async () => {
    try { link && link.leave && link.leave(); } catch (e) {}
    pairCode = String(Math.floor(1000 + Math.random() * 9000));
    link = await joinLink(pairCode);
    if (!link) { $("pairInfo").textContent = "Phone link is not available in this view (open the published page in Claude, or run serve_field.py)."; pairCode = ""; return; }
    link.on("ctl", (raw) => {
      const d = unwrap(raw); if (!d || typeof d !== "object") return;
      phone = { roll: clamp(+d.roll || 0, -1, 1), pitch: clamp(+d.pitch || 0, -1, 1), yaw: clamp(+d.yaw || 0, -1, 1), throttle: clamp(+d.throttle || 0, 0, 1), t: performance.now() };
      if (d.n !== undefined && d.n !== phoneSeq) { phoneSeq = d.n; if (d.cmd === "stop") stopMotors("Phone STOP"); if (d.cmd === "takeoff") takeOff(); if (d.cmd === "land") land(); }
    });
    clearInterval(ackTimer);
    ackTimer = setInterval(() => { try { link.emit("ack", telemetry()); } catch (e) {} }, 100);
  };
  // telemetry for the phone's instruments (what the ESP-Drone app could show: attitude estimate, battery)
  let hoverCache = { t: -1, v: null };
  function hoverThrNow() {
    if (!L) return null;
    if (L.sesi.t - hoverCache.t < 1 && hoverCache.v !== null) return hoverCache.v;
    const pc = L.sesi.plant.cfg, x = L.sesi.x, ocv = pc.battery.ocv(x[x.length - 1]);
    const tr = D.hoverTrim(pc, ocv), m = (tr.duty[0] + tr.duty[1] + tr.duty[2] + tr.duty[3]) / 4;
    hoverCache = { t: L.sesi.t, v: m / D.DUTY_MAX_FW };
    return hoverCache.v;
  }
  function telemetry() {
    if (mode !== "run" || !L) return { run: false };
    const o = L.outputs();
    return { run: true, roll: o.roll_est, pitch: o.pitch_est, yaw: o.yaw_est, z: o.z, vz: o.vz, v: o.v_bus, thr, hover: hoverThrNow(),
      locked: L.sesi.fw.commander.thrustLocked, wd: L.watchdog(), crashed: L.crashed, stopped: stopLatched, aid, target: thr * Z_MAX };
  }
  const phoneLive = () => phone && performance.now() - phone.t < 700;
  let phoneWasLive = false;
  setInterval(() => {
    if (pairCode) $("pairInfo").innerHTML = `Pairing code: <b style="font-size:20px">${pairCode}</b> ${phoneLive() ? "(phone linked)" : "(waiting for the phone)"}`;
  }, 400);

  // phone side. Sign convention on the phone and in the UI: yaw > 0 turns right, roll > 0 slides right, pitch > 0 forward.
  let padLink = null, padSeq = 0, padCmd = { cmd: "", until: 0 }, ori = null, oriSrc = "", ref = null, moving = false, drag0 = null, dragV = [0, 0];
  let padThr = 0, lastAck = 0, tel = { run: false }, padMode = "cockpit", tiltTurns = true, sensHigh = true, filt = [0, 0];
  const ph = { sl: 0, sr: 0 }, stk = { roll: 0, pitch: 0, yaw: 0 };
  $("bPadMode").onclick = () => { $("pad").style.display = "flex"; drawThr(); };
  $("pExit").onclick = () => { $("pad").style.display = "none"; try { padLink && padLink.leave && padLink.leave(); } catch (e) {} padLink = null; };
  $("pTurnMode").onclick = () => { tiltTurns = !tiltTurns; $("pTurnMode").textContent = "Tilt: " + (tiltTurns ? "turns" : "slides");
    $("tiltHelp").textContent = tiltTurns ? "tilt forward to go, tilt sideways to turn" : "tilt forward to go, tilt sideways to slide"; };
  $("pSensBtn").onclick = () => { sensHigh = !sensHigh; $("pSensBtn").textContent = "Sensitivity: " + (sensHigh ? "high" : "normal"); };
  function setPadMode(m) {
    padMode = m;
    $("cockpit").style.display = m === "cockpit" ? "grid" : "none";
    $("sticks").style.display = m === "sticks" ? "grid" : "none";
    $("mCock").classList.toggle("on", m === "cockpit"); $("mStick").classList.toggle("on", m === "sticks");
    drawThr();
  }
  $("mCock").onclick = () => setPadMode("cockpit");
  $("mStick").onclick = () => setPadMode("sticks");
  // device tilt in the SCREEN's frame, so landscape and portrait both work: [forward/back, left/right] in degrees
  function screenAngle() { const a = screen.orientation && typeof screen.orientation.angle === "number" ? screen.orientation.angle : (window.orientation || 0); return ((a % 360) + 360) % 360; }
  function toScreen(beta, gamma) {
    switch (screenAngle()) {
      case 90: return [-gamma, beta];          // landscape, top of the phone to the left
      case 270: return [gamma, -beta];         // landscape, top of the phone to the right
      case 180: return [-beta, -gamma];
      default: return [beta, gamma];
    }
  }
  $("pGo").onclick = async () => {
    const diag = [window.top === window ? "top page" : "embedded frame", window.isSecureContext ? "secure" : "not secure (needs https)"];
    try { if (window.DeviceOrientationEvent && DeviceOrientationEvent.requestPermission) diag.push("orientation " + (await DeviceOrientationEvent.requestPermission())); } catch (e) { diag.push("orientation " + e.name); }
    try { if (window.DeviceMotionEvent && DeviceMotionEvent.requestPermission) diag.push("motion " + (await DeviceMotionEvent.requestPermission())); } catch (e) { diag.push("motion " + e.name); }
    addEventListener("deviceorientation", (e) => { if (e.beta !== null && e.gamma !== null) { ori = toScreen(e.beta, e.gamma); oriSrc = "orientation"; } });
    addEventListener("devicemotion", (e) => {
      const g = e.accelerationIncludingGravity; if (!g || g.x === null || oriSrc === "orientation") return;
      ori = toScreen(Math.atan2(g.y, Math.hypot(g.x, g.z)) * 57.2958, Math.atan2(-g.x, Math.hypot(g.y, g.z)) * 57.2958); oriSrc = "motion";
    });
    const code = $("pCode").value.trim();
    if (!/^\d{4}$/.test(code)) { $("pStat").textContent = "enter the 4-digit code"; return; }
    padLink = await joinLink(code);
    if (!padLink) { $("pStat").textContent = "phone link unavailable here"; return; }
    padLink.on("ack", (raw) => {
      lastAck = performance.now(); const d = unwrap(raw); if (!d || typeof d !== "object") return;
      tel = d;
      if (d.run && typeof d.thr === "number" && !thrGrab && !stickHeld && performance.now() > padCmd.until) padThr = clamp(d.thr, 0, 1);
    });
    $("padLink").style.display = "none";
    setTimeout(() => { $("pSens").textContent = ori ? "" : "no tilt sensor (" + diag.join(", ") + "): drag your finger here instead"; }, 1500);
  };
  const padCmdSend = (c) => { padSeq++; padCmd = { cmd: c, until: performance.now() + 1200 }; };
  $("pStop").onclick = () => { padThr = 0; drawThr(); padCmdSend("stop"); };
  $("pTake").onclick = () => { padCmdSend("takeoff"); };
  $("pLand").onclick = () => { padCmdSend("land"); };
  document.querySelectorAll("#cockpit button[data-p]").forEach((b) => {
    const h = b.dataset.p, off = () => (ph[h] = 0);
    b.addEventListener("pointerdown", (e) => { e.preventDefault(); ph[h] = 1; b.setPointerCapture(e.pointerId); });
    b.addEventListener("pointerup", off); b.addEventListener("pointercancel", off); b.addEventListener("lostpointercapture", off);
  });
  // lever: stays where you leave it; dashed line = hover throttle at the present charge (no height hold)
  const tb = $("thrBox");
  function drawThr() {
    const pct = (padThr * 100).toFixed(1) + "%", hold = tel.run && tel.aid === "hold";
    $("lvName").textContent = hold ? "HEIGHT" : "THR"; $("stLName").textContent = (hold ? "HEIGHT" : "THROTTLE") + " / TURN";
    $("thrFill").style.height = pct; $("thrHandle").style.bottom = pct;
    $("thrTxt").textContent = hold ? (padThr * 2.5).toFixed(1) + " m" : (padThr * 100).toFixed(0) + " %";
    const kL = document.querySelector("#stL .knob"); if (kL) kL.style.top = (100 - padThr * 100).toFixed(1) + "%";
    const h = !hold && tel.run && tel.hover !== null && tel.hover !== undefined && tel.hover <= 1 ? tel.hover : null;
    for (const [el, prop] of [[$("hoverTick"), "bottom"], [$("hoverLine"), "top"]]) {
      el.style.display = h === null ? "none" : "block";
      if (h !== null) el.style[prop] = (prop === "bottom" ? h * 100 : 100 - h * 100).toFixed(1) + "%";
    }
  }
  let thrGrab = null, stickHeld = false;
  tb.addEventListener("pointerdown", (e) => { e.preventDefault(); tb.setPointerCapture(e.pointerId); thrGrab = { y: e.clientY, v: padThr }; });
  tb.addEventListener("pointermove", (e) => {           // relative drag: touching the lever does not jump the throttle
    if (!thrGrab) return;
    const r = tb.getBoundingClientRect();
    padThr = clamp(thrGrab.v - (e.clientY - thrGrab.y) / r.height, 0, 1); if (padThr < 0.02) padThr = 0; drawThr();
  });
  const thrEnd = () => (thrGrab = null); tb.addEventListener("pointerup", thrEnd); tb.addEventListener("pointercancel", thrEnd);
  // hold-to-fly area: zero = the phone's attitude when touched; without a sensor, finger drag
  const mb = $("moveBox");
  mb.addEventListener("pointerdown", (e) => { e.preventDefault(); mb.setPointerCapture(e.pointerId); moving = true; mb.classList.add("on"); ref = ori ? ori.slice() : null; filt = [0, 0]; drag0 = [e.clientX, e.clientY]; dragV = [0, 0]; });
  mb.addEventListener("pointermove", (e) => { if (moving && drag0) dragV = [(e.clientX - drag0[0]) / 70, -(e.clientY - drag0[1]) / 70]; });
  const mend = () => { moving = false; mb.classList.remove("on"); dragV = [0, 0]; filt = [0, 0]; };
  mb.addEventListener("pointerup", mend); mb.addEventListener("pointercancel", mend);
  // tilt shaping: 2 deg deadzone, full command at 10 deg (high) or 18 deg (normal), light expo, low-pass filter
  function shape(deg) {
    const full = sensHigh ? 10 : 18, m = Math.abs(deg);
    if (m < 2) return 0;
    const u = Math.min(1, (m - 2) / (full - 2));
    return Math.sign(deg) * (0.75 * u + 0.25 * u * u * u);
  }
  // sticks (Mode 2): left = throttle or height (up/down, stays) + turn (sideways, springs), right = forward + sideways (springs)
  function stickPad(el, left) {
    const knob = el.querySelector(".knob"); let id = null, grab = null;
    const dz = (v) => (Math.abs(v) < 0.06 ? 0 : Math.sign(v) * (Math.abs(v) - 0.06) / 0.94);
    el.addEventListener("pointerdown", (e) => { e.preventDefault(); el.setPointerCapture(e.pointerId); id = e.pointerId; grab = { y: e.clientY, v: padThr }; if (left) stickHeld = true; move(e); });
    function move(e) {
      if (e.pointerId !== id) return;
      const r = el.getBoundingClientRect(), nx = clamp(((e.clientX - r.left) / r.width) * 2 - 1, -1, 1), ny = clamp(1 - ((e.clientY - r.top) / r.height) * 2, -1, 1);
      if (left) { stk.yaw = dz(nx); padThr = clamp(grab.v - (e.clientY - grab.y) / r.height, 0, 1); if (padThr < 0.02) padThr = 0; drawThr(); }
      else { stk.roll = dz(nx); stk.pitch = dz(ny); }
      showStick(el, nx, ny, left);
    }
    el.addEventListener("pointermove", move);
    const up = (e) => { if (e.pointerId !== id) return; id = null; if (left) { stickHeld = false; stk.yaw = 0; } else { stk.roll = 0; stk.pitch = 0; } showStick(el, 0, 0, left); };
    el.addEventListener("pointerup", up); el.addEventListener("pointercancel", up);
  }
  function showStick(el, nx, ny, left) { const k = el.querySelector(".knob"); k.style.left = ((nx + 1) * 50).toFixed(1) + "%"; if (!left) k.style.top = ((1 - ny) * 50).toFixed(1) + "%"; }
  stickPad($("stL"), true); stickPad($("stR"), false);

  // instruments drawn from the telemetry; HDG is a compass heading (clockwise), the attitude yaw angle is counter-clockwise
  function drawInst(cv) {
    if (!cv || !cv.clientWidth) return;
    const dpr = Math.min(devicePixelRatio || 1, 2), w = cv.clientWidth, h = cv.clientHeight;
    if (cv.width !== Math.round(w * dpr) || cv.height !== Math.round(h * dpr)) { cv.width = Math.round(w * dpr); cv.height = Math.round(h * dpr); }
    const c = cv.getContext("2d"); c.setTransform(dpr, 0, 0, dpr, 0, 0); c.clearRect(0, 0, w, h);
    const T = tel.run ? tel : { roll: 0, pitch: 0, yaw: 0, z: 0, vz: 0, v: 0, thr: padThr };
    const foot = Math.max(34, h * 0.16), top = 26, R = Math.max(20, Math.min(w * 0.42, (h - foot - top) / 2 - 4)), cx = w / 2, cy = top + (h - foot - top) / 2, ppd = R / 30;
    c.save(); c.beginPath(); c.arc(cx, cy, R, 0, 2 * Math.PI); c.clip();
    c.translate(cx, cy); c.rotate(-T.roll * Math.PI / 180); c.translate(0, -T.pitch * ppd);
    c.fillStyle = "#3f7fb8"; c.fillRect(-3 * R, -3 * R, 6 * R, 3 * R);
    c.fillStyle = "#8a6239"; c.fillRect(-3 * R, 0, 6 * R, 3 * R);
    c.strokeStyle = "#fff"; c.lineWidth = 2; c.beginPath(); c.moveTo(-3 * R, 0); c.lineTo(3 * R, 0); c.stroke();
    c.lineWidth = 1; c.fillStyle = "#fff"; c.font = "10px Helvetica, Arial"; c.textAlign = "left";
    for (let d = -30; d <= 30; d += 10) { if (!d) continue; const y = -d * ppd, L2 = d % 20 ? R * 0.18 : R * 0.32;
      c.beginPath(); c.moveTo(-L2, y); c.lineTo(L2, y); c.stroke(); c.fillText(String(Math.abs(d)), L2 + 3, y + 3); }
    c.restore();
    c.strokeStyle = "#ffd200"; c.lineWidth = 3; c.beginPath();
    c.moveTo(cx - R * 0.55, cy); c.lineTo(cx - R * 0.18, cy); c.lineTo(cx, cy + R * 0.1); c.lineTo(cx + R * 0.18, cy); c.lineTo(cx + R * 0.55, cy); c.stroke();
    c.strokeStyle = "#ddd"; c.lineWidth = 2; c.beginPath(); c.arc(cx, cy, R, 0, 2 * Math.PI); c.stroke();
    const hdg = (((-T.yaw % 360) + 360) % 360).toFixed(0).padStart(3, "0");
    c.fillStyle = "#fff"; c.font = "bold 12px Helvetica, Arial"; c.textAlign = "right"; c.fillText(`HDG ${hdg}`, w - 8, 17);
    const fs = Math.max(11, Math.min(15, w / 22));
    const box = (x, label, val, col) => { c.textAlign = "center"; c.fillStyle = "#aaa"; c.font = "10px Helvetica, Arial"; c.fillText(label, x, h - fs - 8);
      c.fillStyle = col || "#fff"; c.font = `bold ${fs}px Helvetica, Arial`; c.fillText(val, x, h - 6); };
    box(w * 0.13, "ALT", `${T.z.toFixed(2)} m`); box(w * 0.38, "V/S", `${T.vz >= 0 ? "+" : ""}${T.vz.toFixed(1)}`, T.vz < -0.3 ? "#ff8080" : null);
    box(w * 0.63, "BATT", tel.run ? `${T.v.toFixed(2)} V` : "-", T.v && T.v < 3.5 ? "#ff8080" : null);
    box(w * 0.87, tel.aid === "hold" ? "TARGET" : "THR", tel.aid === "hold" ? `${(padThr * 2.5).toFixed(1)} m` : `${(padThr * 100).toFixed(0)} %`);
    let warn = "";
    if (!tel.run) warn = performance.now() - lastAck < 2500 ? "WAITING FOR START" : "NOT LINKED";
    else if (tel.crashed) warn = "CRASHED";
    else if (tel.stopped) warn = "STOPPED: THROTTLE TO 0";
    else if (tel.locked && padThr > 0) warn = "THRUST LOCKED: SLIDE TO 0 ONCE";
    else if (tel.wd !== "normal") warn = "LINK: " + tel.wd.toUpperCase();
    else if (tel.hover > 1) warn = "BATTERY TOO LOW TO HOVER";
    c.textAlign = "left"; c.font = "bold 11px Helvetica, Arial";
    if (warn) { c.fillStyle = "#ffb000"; c.fillText(warn, 8, 17); }
  }
  function padFrame() {
    requestAnimationFrame(padFrame);
    if ($("pad").style.display !== "flex") return;
    drawInst(padMode === "cockpit" ? $("inst") : $("inst2"));
  }
  requestAnimationFrame(padFrame);
  // one packet every 50 ms
  function padSticks() {
    if (padMode === "sticks") return { roll: stk.roll, pitch: stk.pitch, yaw: stk.yaw };
    let fb = 0, lr = 0;
    if (moving) {
      if (ori && ref) {
        filt[0] += 0.35 * ((ref[0] - ori[0]) - filt[0]);           // top edge down = forward
        filt[1] += 0.35 * ((ori[1] - ref[1]) - filt[1]);           // right side down = right
        fb = shape(filt[0]); lr = shape(filt[1]);
        $("tiltRead").textContent = `forward ${filt[0].toFixed(0)} deg, side ${filt[1].toFixed(0)} deg`;
      } else { fb = clamp(dragV[1], -1, 1); lr = clamp(dragV[0], -1, 1); }
    } else $("tiltRead").textContent = "";
    const slide = (ph.sr - ph.sl) * 0.5;
    return tiltTurns ? { pitch: fb * 0.85, yaw: lr * 0.8, roll: slide + lr * 0.15 } : { pitch: fb * 0.85, roll: lr * 0.85 + slide, yaw: 0 };
  }
  setInterval(() => {
    if ($("pad").style.display === "flex") drawThr();
    if (!padLink) return;
    const s = padSticks();
    try { padLink.emit("ctl", { ...s, throttle: padThr, n: padSeq, cmd: performance.now() < padCmd.until ? padCmd.cmd : "" }); } catch (e) {}
    $("pStat").textContent = performance.now() - lastAck < 2500 ? "linked to screen" : "waiting for the screen...";
  }, 50);
  window.__pad = { show(s, t) { tel = t; padThr = s.throttle; drawThr(); showStick($("stL"), s.yaw, 0, true); showStick($("stR"), s.roll, s.pitch, false); stk.yaw = s.yaw; }, setPadMode };

  // ---------------- one stick packet per frame (ESP-Drone app sends ~50 Hz; LiveSim rate-limits to 20 ms)
  function readSticks(dt) {
    const sh = keys.has("ShiftLeft") || keys.has("ShiftRight"), k = sh ? 0.7 : 0.33;   // 10 deg, Shift 21 deg
    const ax = (p, n) => (p.some((c) => keys.has(c)) ? 1 : 0) - (n.some((c) => keys.has(c)) ? 1 : 0);
    let roll = ax(["ArrowRight", "KeyD"], ["ArrowLeft", "KeyA"]) * k + gest.x;
    let pitch = ax(["ArrowUp", "KeyW"], ["ArrowDown", "KeyS"]) * k + gest.y;
    let yaw = ax(["KeyE", "Delete"], ["KeyQ", "Insert"]) * 0.6 + (hold.tr - hold.tl) * 0.6 + gest.yaw;
    const base = aid === "hold" ? 0.2 : 0.3;
    const rate = (ax(["KeyU", "PageUp"], ["KeyJ", "PageDown"]) + hold.up - hold.down) * base + gest.thrRate * (base / 0.35);
    if (rate > 0) landing = false;
    if (landing) { thr = Math.max(0, thr - (aid === "hold" ? 0.16 : 0.12) * dt); if (thr === 0) landing = false; }
    thr = clamp(thr + rate * dt + wheelThr, 0, 1); wheelThr = 0;
    const live = phoneLive();
    if (live) {                                              // the phone is the active transmitter
      roll += phone.roll; pitch += phone.pitch; yaw += phone.yaw;
      if (Math.abs(phone.throttle - lastPhoneThr) > 1e-4) { thr = phone.throttle; landing = false; }
      lastPhoneThr = phone.throttle;
      if (!phoneWasLive) log("Phone controller linked");
    } else if (phoneWasLive) {
      log("Phone link lost: no more packets, firmware watchdog levels the drone after 0.5 s and stops the motors after 2 s");
    }
    phoneWasLive = live;
    if (stopLatched) { if (thr === 0) stopLatched = false; else thr = 0; }
    if (live) everPhone = true;
    // yaw stick > 0 turns right (clockwise seen from above), as in live/kendali.py
    return { live: live || !everPhone, s: { roll: clamp(roll, -1, 1), pitch: clamp(pitch, -1, 1), yaw: clamp(yaw, -1, 1), throttle: thr } };
  }
  let everPhone = false;     // after the phone drops, local input takes over at the next key, button or touch
  const takeOver = () => { if (everPhone && !phoneLive()) { everPhone = false; if (L) log("Local controls take over from the phone"); } };
  addEventListener("keydown", takeOver); addEventListener("pointerdown", (e) => { if (!e.target.closest("#pad")) takeOver(); });

  // ---------------- course progress, events tied to findings
  const f = (id) => gate.findings.find((x) => x.id === id);
  function track(o, dt) {
    const p = [o.x, o.y, o.z], c = course;
    if (!prog.lifted && o.z > 0.05) { prog.lifted = true; log(`Lift-off at ${(o.v_bus).toFixed(2)} V bus`); }
    if (c.box && !prog.boxDone) {
      const inBox = o.z >= c.box.zmin && o.z <= c.box.zmax && Math.hypot(o.x, o.y) <= c.box.r;
      if (inBox) prog.boxT += dt;
      if (prog.boxT >= c.box.hold) { prog.boxDone = true; log(`Held the hover box for ${c.box.hold} s`); flash("Box done: land on the floor (throttle to 0)"); }
    }
    const gts = c.room.gerbang;
    if (prog.next < gts.length) {
      const g = D.gatePassed({ ...c.room, gerbang: [gts[prog.next]] }, prog.lastPos, p);
      if (g !== null) { prog.next++; log(`Gate ${prog.next} of ${gts.length}`); flash(prog.next === gts.length ? "All gates: land on the floor" : `Gate ${prog.next} / ${gts.length}`); }
    }
    prog.lastPos = p;
    const taskDone = (c.box ? prog.boxDone : true) && prog.next >= gts.length;
    if (taskDone && prog.lifted && !prog.done && o.z < 0.03 && thr === 0 && Math.abs(o.vz) < 0.05) {
      prog.done = true; log("Landed: course finished"); setTimeout(() => debrief("Course finished"), 800);
    }
    // P1: full throttle and still sinking
    if (thr > 0.97 && o.vz < -0.02 && o.z > 0.05) sinkT += dt; else sinkT = 0;
    if (sinkT > 1 && !prog.sinkLogged) {
      prog.sinkLogged = true;
      log(`Full throttle and still sinking at ${o.v_bus.toFixed(2)} V bus: hover needs duty above the firmware cap 0.914 (${f("P1").id}: ${f("P1").value})`);
    }
    if (!prog.lifted && thr > 0.97 && L.sesi.t > 3 && !prog.noLiftLogged) {
      prog.noLiftLogged = true; log(`Full throttle but still on the ground (${f("P1").id})`);
    }
  }
  let flashT = 0;
  function flash(t) { $("msg").textContent = t; flashT = performance.now() + 3000; }

  function debrief(title) {
    if (mode !== "run") return;
    const g = gate;
    let h = `<div class="small">Variant ${esc(g.variant.id)} (${esc(g.variant.name)}), ${esc(course.name)}. Flight time ${L.sesi.t.toFixed(1)} s, charge used ${(chargeAs / 3.6).toFixed(0)} mAh of 300.</div><h2>What happened</h2><table class="t">`;
    for (const e of ev) h += `<tr><td style="white-space:nowrap">t = ${e.t.toFixed(1)} s</td><td>${esc(e.text)}</td></tr>`;
    h += "</table><h2>Preflight: fail and marginal</h2><ul>";
    for (const x of g.findings) if (x.verdict === "fail" || x.verdict === "marginal") h += `<li class="${cls(x.verdict)}">${x.id} ${esc(x.check)}: ${esc(x.value)} <span class="src">(${esc(x.evidence)})</span></li>`;
    h += `</ul><h2>Not checked</h2><ul>${g.notChecked.map((s) => `<li>${esc(s)}</li>`).join("")}</ul><h2>Most likely fix</h2><div>${esc(fix())}</div>`;
    h += `<div class="src" style="margin-top:8px">Methods: ESP-Drone 9d5a4f8 control loop translated line by line (drone_model.js), 6-DOF RK4 at 1 kHz, MPU-6050 model at U3's real position and orientation, battery from full charge with sag. Board checked at net, rating and pin level from recorded results, not at transistor level.</div>`;
    $("debTitle").textContent = "Debrief: " + title;
    $("debBody").innerHTML = h;
    setMode("debrief");
  }
  function fix() {
    if (gate.variant.remap === "stock") return "Flip the Y and Z signs of gyro and accelerometer in step 2.4 of sensors_mpu6050_hm5883L_ms5611.c (README, Firmware), because U3 sits on the bottom side.";
    const pc = L.sesi.plant.cfg, W = pc.mp.mass_kg * D.G;
    const need = W / 4 / (D.DUTY_MAX_FW * D.DUTY_MAX_FW) / D.G * 1e3;       // thrust ~ duty^2
    const have = D.maxThrust(pc, 3.7)[0] / 4 / D.G * 1e3;
    return `Thrust: to hover at 3.7 V within the firmware duty cap each motor needs about ${need.toFixed(1)} g at full throttle (thrust ~ duty^2, derived); the placeholder motor gives ${have.toFixed(1)} g. Measure your motor + prop on a scale (sim/data/ukur_motor.csv, fit_motor.py) or fly without the camera (variant B, ${(G.preflight(D, data, "B").mass_g).toFixed(1)} g).`;
  }

  // ---------------- HUD
  function hud(o) {
    const tilt = Math.max(Math.abs(o.roll), Math.abs(o.pitch)), sp = Math.hypot(L.st.vel[0], L.st.vel[1], L.st.vel[2]);
    const wd = L.watchdog(), live = phoneLive();
    let rows = [
      ["Time", `${o.t.toFixed(1)} s`],
      aid === "hold" ? ["Target height", thr > 0.02 ? `${(thr * Z_MAX).toFixed(2)} m` : "off"] : ["Throttle", `${(thr * 100).toFixed(0)} %`],
      ["Thrust command", `${(L.st.setpointThrust / 600).toFixed(0)} %`], ["Battery (bus)", `${o.v_bus.toFixed(2)} V`],
      ["Current", `${o.i_batt.toFixed(2)} A`], ["Charge used", `${(chargeAs / 3.6).toFixed(0)} / 300 mAh`], ["Altitude", `${o.z.toFixed(2)} m`],
      ["Speed", `${sp.toFixed(2)} m/s`], ["Tilt", `${tilt.toFixed(0)} deg`], ["Max duty", `${Math.max(o.d1, o.d2, o.d3, o.d4).toFixed(3)} / 0.914`],
      ["Mode", stopLatched ? "STOPPED" : L.sesi.fw.commander.thrustLocked && thr > 0 ? "thrust locked: throttle to 0" : wd !== "normal" ? `watchdog: ${wd}` : "Angle (ESP-Drone)"],
    ];
    if (live) rows.push(["Controller", "phone"]);
    if (course.box) rows.push(["Hover box", prog.boxDone ? "done" : `${prog.boxT.toFixed(1)} / ${course.box.hold} s`]);
    if (course.room.gerbang.length) rows.push(["Gates", `${prog.next} / ${course.room.gerbang.length}`]);
    if (innerWidth < 760) {                                // phone: the few numbers a pilot glances at
      const keep = new Set(["Target height", "Throttle", "Altitude", "Speed", "Battery (bus)", "Mode", "Hover box", "Gates"]);
      rows = rows.filter((r) => keep.has(r[0]));
    }
    $("hud").innerHTML = `<div class="t">ESP32-S3 whoop, variant ${gate.variant.id}</div><table>${rows.map((r) => `<tr><td>${r[0]}</td><td class="v">${esc(r[1])}</td></tr>`).join("")}</table>` +
      (aid === "hold" ? `<div class="aid">Height hold is a training aid</div>` : "");
    const hb = $("hud"), inner = hb.firstElementChild ? hb.scrollHeight : 0;   // fixed height + strict containment: no stale paint
    if (inner && hb.style.height !== inner + "px") hb.style.height = inner + "px";
    $("help").textContent = (live ? "Flying from the phone." : `T take off, L land. U/J or wheel: ${aid === "hold" ? "height" : "throttle"}. Arrows move (Shift: faster). Q/E turn.`) + " Esc stop, R restart, C camera, V FPV." + (pairCode ? ` Pairing code ${pairCode}.` : "");
  }

  // ---------------- loop
  let capture = false;                                       // frame-by-frame capture for recordings (scripted sticks)
  function frame(now) {
    requestAnimationFrame(frame);
    if (performance.now() > flashT) $("msg").textContent = "";
    if (capture || mode !== "run" || !L) return;
    const dt = tWall === null ? 0 : Math.min(0.05, (now - tWall) / 1000);
    tWall = now;
    runFrame(dt, null, now);
  }
  function runFrame(dt, scripted, now) {
    const inp = scripted ? { live: true, s: scripted } : readSticks(dt);
    if (scripted) thr = scripted.throttle;
    if (inp.live) L.input(inp.s);              // a lost phone sends nothing: the firmware watchdog takes over
    const nMsg = L.messages.length;
    L.advance(dt, capture ? Infinity : 14);
    for (const m of L.messages.slice(nMsg)) if (!/^passed gate/.test(m.text)) log(m.text);   // gates are logged by track()
    L.messages.length = 0;
    const o = L.outputs();
    chargeAs += o.i_batt * dt;
    if (!L.crashed) track(o, dt);
    else if (crashAt === null) { crashAt = now; flash("Crashed: " + L.crashReason); }
    if (crashAt !== null && now - crashAt > 1500 && !capture) debrief("Crash (" + L.crashReason + ")");
    const st = L.st;
    scene.render({ t: st.t, pos: st.pos, quat: st.quat, rpy_est: st.eulerEst, omega_motor: st.motorOmega, thrust: st.thrust, duty: st.duty, wind: st.wind });
    hud(o);
  }
  window.__field = { get L() { return L; }, get prog() { return prog; }, get thr() { return thr; }, get pairCode() { return pairCode; }, start, debrief,
    capture(on) { capture = !!on; }, telemetry: () => telemetry(), capStep(s, dt, now) { if (mode === "run" && L) runFrame(dt, s, now); }, cycleCam, toggleFpv, flash };
  setMode("menu");
  requestAnimationFrame(frame);
})();

/* app_drone.js: the one-file flight simulator page. Physics, IMU and firmware run here (drone_model.js); the 3D
 * axes come from sim/live (scene.js), the subplots from the interactive-physics-sim skill (plot.js). */
(function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const fmt = (v, d) => (Math.abs(v) < 0.5 * 10 ** -d ? 0 : v).toFixed(d);
  const D = window.DroneSim, data = JSON.parse($("drone-data").textContent);
  const LOG_MAX = 60000;

  // Editable parameters: display unit, scale to the SI value in params.py, group, one line on where it comes from.
  const SHOW = [
    ["kv", "Motor Kv", "rpm/V", 1, "Motor", "coreless 0716 listing"],
    ["r_motor", "Winding resistance", "Ω", 1, "Motor", "measure across the motor leads"],
    ["i0", "No-load current", "mA", 1e-3, "Motor", "friction torque = Ke·i0"],
    ["j_rotor", "Rotor + prop inertia", "g·mm²", 1e-9, "Motor", "0.5 g rotor r 2.5 mm + 31 mm prop"],
    ["r_fet", "MOSFET Rds(on)", "mΩ", 1e-3, "Motor", "AO3400A at Vgs ≈ 3.3 V"],
    ["r_wire_motor", "Motor wire + pad", "mΩ", 1e-3, "Motor", ""],
    ["ct", "Thrust coefficient C_T", "", 1, "Propeller", "T = C_T ρ n² D⁴"],
    ["cq", "Torque coefficient C_Q", "", 1, "Propeller", "Q = C_Q ρ n² D⁵"],
    ["duct_factor", "Duct thrust factor", "", 1, "Propeller", ""],
    ["capacity_mah", "Capacity", "mAh", 1, "Battery", "1S 300 mAh (README)"],
    ["r_int", "Internal resistance", "mΩ", 1e-3, "Battery", "small 1S LiPo"],
    ["r_path", "Path resistance", "mΩ", 1e-3, "Battery", "Q5 DMG2305UX + J1 leads"],
    ["i_elec", "Electronics current", "mA", 1e-3, "Battery", "ESP32-S3 with WiFi, LED, IMU"],
    ["k_rotor_drag", "Rotor drag", "s/m", 1, "Aero", "F = −k·T·v horizontal"],
    ["cda_xy", "Cd·A side", "cm²", 1e-4, "Aero", ""],
    ["cda_z", "Cd·A top", "cm²", 1e-4, "Aero", "ducts"],
    ["gyro_noise", "Gyro noise density", "°/s/√Hz", 1, "IMU", "PS-MPU-6000A"],
    ["acc_noise", "Accel noise density", "µg/√Hz", 1e-6, "IMU", "PS-MPU-6000A"],
    ["gyro_bias", "Gyro bias", "°/s", 1, "IMU", "datasheet tolerance ±20"],
    ["m_frame", "Frame", "g", 1, "Mass", "frame.stl, PLA"],
    ["m_tray", "Battery tray", "g", 1, "Mass", "tray.stl, PLA"],
    ["m_cam_mount", "Camera mount", "g", 1, "Mass", "cam_mount.stl, PLA"],
    ["m_camera", "FPV camera", "g", 1, "Mass", "BETAFPV H01 listing"],
    ["m_battery", "Battery", "g", 1, "Mass", "generic 1S 300 mAh"],
    ["m_motor", "Motor (each)", "g", 1, "Mass", ""],
    ["m_prop", "Propeller (each)", "g", 1, "Mass", ""],
    ["m_fc", "Flight controller", "g", 1, "Mass", "1.0 mm FR4 + parts"],
    ["m_wires", "Wires", "g", 1, "Mass", ""],
    ["m_screws", "Screws (4)", "g", 1, "Mass", ""],
  ];
  const byId = Object.fromEntries(data.params.map((q) => [q.id, q]));
  const round = (v) => Number(v.toPrecision(6));
  const overrides = {};
  const isEstimate = (id) => byId[id].status === "placeholder";

  let html = "";
  for (const g of [...new Set(SHOW.map((r) => r[4]))]) {
    html += `<fieldset><legend>${g}</legend>`;
    for (const [id, label, unit, scale, grp, note] of SHOW.filter((r) => r[4] === g)) {
      const q = byId[id], est = isEstimate(id), tip = `${id} · ${est ? "estimate" : q.status === "ukur" ? "measured" : q.status}${note ? " · " + note : ""}`;
      html += `<div class="prow" title="${esc(tip)}"><label for="p_${id}">${esc(label)}${est ? ' <span class="est">*</span>' : ""}</label>` +
        `<input type="text" inputmode="decimal" id="p_${id}" value="${round(q.value / scale)}"><span class="unit">${esc(unit)}</span></div>`;
    }
    html += "</fieldset>";
  }
  const nEst = SHOW.filter((r) => isEstimate(r[0])).length;
  $("params").innerHTML = html + `<div class="note" style="margin:-2px 0 6px"><span class="est">*</span> estimate, not from a datasheet, the CAD model or a measurement (${nEst} values). Hover a row for its source.</div>`;

  // ---------------------------------------------------------------- simulation, scene, plots
  const live = new D.LiveSim(data, {});
  const scene = SimScene.buat($("scene"), data.mesh, data.room, { label: $("label3d"), fpvKanvas: $("fpv") });
  scene.setKamera($("camera").value);
  $("fpv_title").textContent = `FPV camera (tilt ${data.mesh.kamera_fpv.tilt_deg}°, FOV ${data.mesh.kamera_fpv.fov_deg}°)`;
  const plot = SimPlot.timePlot($("plot_canvas"), [
    { title: "Attitude (°)", series: [{ key: "roll", name: "roll", color: "#0072BD" }, { key: "pitch", name: "pitch", color: "#D95319" },
      { key: "roll_est", name: "roll est", color: "#0072BD", dash: true }, { key: "pitch_est", name: "pitch est", color: "#D95319", dash: true }], min: [-5, 5] },
    { title: "Altitude (m)", series: [{ key: "z", name: "z" }], min: [0, 0.5] },
    { title: "Motor duty", series: ["d1", "d2", "d3", "d4"].map((k, i) => ({ key: k, name: `M${i + 1}` })), lim: [0, 1] },
  ], { window: 10 });

  let paused = false, speed = 1, rt = 1, last = null, log = [], msgSeen = 0, msg = "", tMsg = 0;
  const say = (text) => { msg = text; tMsg = performance.now(); };

  function sample() {                                             // every 10 ms of sim time: plots and the CSV log
    const o = live.outputs();
    plot.push(o.t, o);
    if (log.length < LOG_MAX) log.push(o);
  }
  function restarted() {
    log = [];
    plot.clear();
    scene.resetWaktu();
    msgSeen = live.messages.length;
    sample();
    const m = live.margin, opt = $("motors").options;
    opt[0].text = `scaled ×${m.scale.toFixed(2)} to T/W 2.0`;
    opt[1].text = `placeholder (T/W ${m.tw.toFixed(2)})`;
  }
  restarted();

  // ---------------------------------------------------------------- input: keyboard and gamepad (sim/live input.js)
  const input = SimInput.buat((m) => live.input(m.stik), (k) => {
    if (k === "r" || k === "R") reset();
    else if (k === "p" || k === "P") setPaused(!paused);
  });

  function reset() {
    live.reset();
    input.nolkan();
    restarted();
    say("reset, gyro recalibrated. Lower throttle to 0 to unlock");
  }
  function setPaused(v) {
    paused = v;
    $("pause").textContent = paused ? "▶ Run" : "❚❚ Pause";
    $("pause").classList.toggle("on", paused);
  }
  function apply(changes, text) {
    const didReset = live.set(changes);
    if (didReset) { input.nolkan(); restarted(); }
    say(text + (didReset ? ", restarted" : ""));
  }
  const num = (el, fallback) => {
    const v = Number(String(el.value).replace(",", "."));
    if (!Number.isFinite(v)) { el.value = fallback; return null; }
    el.value = v;
    return v;
  };

  $("pause").addEventListener("click", () => setPaused(!paused));
  $("reset").addEventListener("click", reset);
  $("speed").addEventListener("change", (e) => (speed = Number(e.target.value)));
  $("camera").addEventListener("change", (e) => scene.setKamera(e.target.value));
  $("gust").addEventListener("click", () => live.gust(Number($("gust_dir").value)));
  $("imp_roll").addEventListener("click", () => live.impulse("roll"));
  $("imp_pitch").addEventListener("click", () => live.impulse("pitch"));
  for (const id of ["wind_x", "wind_y"])
    $(id).addEventListener("change", () => {
      const x = num($("wind_x"), 0), y = num($("wind_y"), 0);
      if (x !== null && y !== null) apply({ wind: [x, y] }, `steady wind x ${x}, y ${y} m/s`);
    });
  $("turb").addEventListener("change", (e) => { const v = num(e.target, 0); if (v !== null) apply({ turbulence: Math.max(0, v) }, `turbulence σ ${v} m/s`); });
  $("motors").addEventListener("change", (e) => apply({ motors: e.target.value }, `motors: ${e.target.selectedOptions[0].text}`));
  $("weak").addEventListener("change", (e) => apply({ weakMotor: e.target.value === "" ? null : Number(e.target.value) }, `weak motor: ${e.target.selectedOptions[0].text}`));
  $("battery").addEventListener("change", (e) => apply({ battery: e.target.value }, `battery: ${e.target.selectedOptions[0].text}`));
  $("batcomp").addEventListener("change", (e) => apply({ batComp: e.target.checked }, `battery compensation ${e.target.checked ? "on" : "off"}`));
  $("remap").addEventListener("change", (e) => apply({ remap: e.target.value }, `IMU remap: ${e.target.selectedOptions[0].text}`));
  $("camera_on").addEventListener("change", (e) => apply({ withCamera: e.target.checked }, `FPV camera ${e.target.checked ? "mounted" : "removed"}`));
  $("noise").addEventListener("change", (e) => apply({ noise: e.target.checked }, `IMU noise ${e.target.checked ? "on" : "off"}`));
  $("assist").addEventListener("change", (e) => apply({ altAssist: e.target.checked }, `altitude assist ${e.target.checked ? "on" : "off"}`));
  for (const [id, label, unit, scale] of SHOW)
    $(`p_${id}`).addEventListener("change", (e) => {
      const v = num(e.target, round(byId[id].value / scale));
      if (v === null) return;
      overrides[id] = v * scale;
      apply({ params: { ...overrides } }, `${label} = ${v} ${unit}`);
    });
  $("ghost").addEventListener("change", (e) => scene.setHantu(e.target.checked));
  $("arrows").addEventListener("change", (e) => scene.setPanah(e.target.checked));
  $("trail").addEventListener("change", (e) => scene.setJejak(e.target.checked));
  $("fpv_on").addEventListener("change", (e) => { $("fpv_panel").hidden = !e.target.checked; $("right").classList.toggle("no-fpv", !e.target.checked); });
  $("csv").addEventListener("click", () => {
    if (!log.length) { say("nothing logged yet"); return; }
    const U = { t: "s", x: "m", y: "m", z: "m", vz: "m/s", roll: "deg", pitch: "deg", yaw: "deg", roll_est: "deg", pitch_est: "deg",
      yaw_est: "deg", v_bus: "V", v_fw: "V", i_batt: "A" };
    const keys = Object.keys(log[0]);
    const head = keys.map((k) => (U[k] ? `${k} (${U[k]})` : k)).join(",");
    const body = log.map((r) => keys.map((k) => r[k]).join(",")).join("\n");
    const a = document.createElement("a");
    a.href = URL.createObjectURL(new Blob([head + "\n" + body + "\n"], { type: "text/csv" }));
    a.download = `drone_flight_${log.length}_rows.csv`;
    a.click();
    say(`exported ${a.download}`);
  });
  // Buttons and selects give focus back after use, so the flight keys keep reaching the drone.
  document.addEventListener("click", (e) => { if (e.target.tagName === "BUTTON") e.target.blur(); });
  document.addEventListener("change", (e) => { if (e.target.tagName === "SELECT" || e.target.type === "checkbox") e.target.blur(); });

  // ---------------------------------------------------------------- render loop
  function frameState() {
    const st = live.st;
    return { t: st.t, pos: st.pos, quat: st.quat, rpy_est: st.eulerEst, omega_motor: st.motorOmega, thrust: st.thrust, duty: st.duty, wind: st.wind };
  }
  function statusBar() {
    const o = live.outputs(), wd = live.watchdog(), parts = [
      `<span>t = ${o.t.toFixed(2)} s</span>`, `<span>z = ${fmt(o.z, 2)} m</span>`, `<span>${o.v_bus.toFixed(2)} V</span>`,
      `<span>${o.i_batt.toFixed(2)} A</span>`, `<span>T/W = ${o.tw.toFixed(2)}</span>`, `<span>duty margin = ${fmt(o.duty_margin, 2)}</span>`];
    if (live.score) parts.push(`<span>gates ${live.score}</span>`);
    if (paused) parts.push("<b>paused</b>");
    else if (speed !== 1) parts.push(`<span>${speed}×</span>`);
    if (!paused && rt < 0.98) parts.push(`<b class="warn">real-time ×${rt.toFixed(2)}</b>`);
    if (wd !== "normal") parts.push(`<b class="warn">watchdog: ${wd === "off" ? "motors off" : "leveling"}</b>`);
    if (o.duty_margin <= 1e-9) parts.push('<b class="bad">motor at duty limit</b>');
    if (live.crashed) parts.push(`<b class="bad">crashed: ${esc(live.crashReason)}</b>`);
    if (live.messages.length > msgSeen) { say(live.messages[live.messages.length - 1].text); msgSeen = live.messages.length; }
    if (msg && performance.now() - tMsg < 5000) parts.push(`<i>${esc(msg)}</i>`);
    const s = live.settings, notes = [`${nEst} estimated parameters (*)`];
    if (s.motors === "tw2") notes.push(`motors ×${live.margin.scale.toFixed(2)} to reach T/W 2.0`);
    if (s.altAssist) notes.push("altitude assist (not firmware)");
    if (s.remap === "stock") notes.push("stock IMU remap (wrong for this board)");
    notes.push("IMU axes: datasheet assumption");
    parts.push(`<small>${esc(notes.join(" · "))}</small>`);
    $("status").innerHTML = parts.join("");
  }
  function frame(now) {
    const wall = last === null ? 0 : Math.min(0.05, (now - last) / 1000);   // a stalled tab does not make the sim jump
    last = now;
    if (!paused && wall > 0) {
      const want = wall * speed, done = live.advance(want, 12, (L) => { if (L.sesi.k % 10 === 0) sample(); });
      rt = 0.9 * rt + 0.1 * (done / want);
    }
    scene.render(frameState());
    plot.draw();
    statusBar();
    requestAnimationFrame(frame);
  }
  requestAnimationFrame(frame);
})();

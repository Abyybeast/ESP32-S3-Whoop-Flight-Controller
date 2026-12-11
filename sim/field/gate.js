/* Preflight gate for the ESP32-S3 whoop field test (skill project-field-test, step 2).
 * Reads only the project's own data: drone_data.json (sim/web/export_data.py), the plant and firmware in
 * drone_model.js, and results the project already recorded (DRC.rpt, CLAUDE.md, sim/hasil/laporan.md).
 * UMD: window.FieldGate in the page, module.exports in Node.
 * Every finding: id, subsystem, check, value, limit, limit_source, evidence, verdict, consequence. */
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.FieldGate = api;
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";

  const VARIANTS = [
    { id: "A", name: "As designed: FC + FPV camera (BETAFPV H01) + 300 mAh 1S", withCamera: true, remap: "pcb" },
    { id: "B", name: "Without the FPV camera and its mount", withCamera: false, remap: "pcb" },
    { id: "C", name: "Stock ESP-Drone IMU axes (README step 2.4 change not made)", withCamera: true, remap: "stock" },
  ];

  // Battery open-circuit voltage table of the project (sim/battery.py, same as drone_model.js OCV).
  const OCV = [[0.0, 3.0], [0.05, 3.45], [0.1, 3.68], [0.2, 3.74], [0.3, 3.77], [0.4, 3.79], [0.5, 3.82], [0.6, 3.87],
    [0.7, 3.92], [0.8, 3.98], [0.9, 4.06], [1.0, 4.2]];
  function socAt(v) {
    for (let i = 1; i < OCV.length; i++) if (v <= OCV[i][1]) {
      const [s0, v0] = OCV[i - 1], [s1, v1] = OCV[i];
      return s0 + (s1 - s0) * (v - v0) / (v1 - v0);
    }
    return 1.0;
  }

  function settings(v) {
    return { motors: "real", battery: "drain", remap: v.remap, withCamera: v.withCamera, batComp: false, noise: true, seed: 0 };
  }

  function preflight(D, data, variantId) {
    const v = VARIANTS.find((x) => x.id === variantId) || VARIANTS[0];
    const s = new D.SimSession(data, { withCamera: v.withCamera, vOcv: 3.7, noise: false });
    const pc = s.plant.cfg, P = pc.P, massG = pc.mp.mass_kg * 1e3, W = pc.mp.mass_kg * D.G;
    const ph = (id) => (data.params.find((p) => p.id === id) || {}).status;
    const findings = [];
    const add = (f) => findings.push(f);

    // ---------------- Board (results the project already recorded)
    add({ id: "B1", subsystem: "Board", check: "DRC errors and unconnected pads", value: "0 errors, 0 unconnected, 5 silk warnings",
      limit: "0 / 0", limit_source: "kicad-cli pcb drc --schematic-parity", evidence: "DRC.rpt (2026-11-29)", verdict: "ok",
      consequence: "Board powers up and arms." });
    add({ id: "B2", subsystem: "Board", check: "Battery voltage range against TPS63001 input range",
      value: "3.0 .. 4.2 V (1S LiPo, project OCV table)", limit: "1.8 .. 5.5 V", limit_source: "datasheet: TI TPS63001 SLVS520C",
      evidence: "drone_fc.kicad_sch U2, CLAUDE.md (U2)", verdict: "ok", consequence: "3.3 V rail stays up over the whole battery range." });
    add({ id: "B3", subsystem: "Board", check: "Pinout of U1, U2, U3 and discretes against data sheets; ERC",
      value: "274 pads match design.py, ERC 0", limit: "all match", limit_source: "datasheets listed in CLAUDE.md TODO 11",
      evidence: "CLAUDE.md TODO 11 (verified 2026-11-29)", verdict: "ok", consequence: "MCU, IMU and motor drivers work." });
    add({ id: "B4", subsystem: "Board", check: "VBAT drop from J1 to the motors at 4 x 1.5 A + 0.5 A",
      value: "max 46 mV (M4, Q5)", limit: "small against the 0.22 ohm battery + path", limit_source: "derived: generator/power_solve.py",
      evidence: "CLAUDE.md TODO 4, fix_power.py", verdict: "ok", consequence: "No extra sag beyond the battery model." });
    // MOSFET rating against the motor's steady current at the firmware duty cap on a full battery.
    const [, vFull] = D.maxThrust(pc, 4.2);
    const iMot = Math.max(...pc.motors.map((m) => D.steadyState(vFull * D.DUTY_MAX_FW, m)[2]));
    add({ id: "B5", subsystem: "Board", check: "AO3400A drain current against motor current at full throttle (4.2 V)",
      value: `${iMot.toFixed(2)} A per motor (model, ${ph("kv")} motor data)`, limit: "5.7 A continuous at 25 C",
      limit_source: "datasheet: Alpha & Omega AO3400A", evidence: "Q1..Q4, BOM_drone_fc.csv",
      verdict: iMot < 5.7 ? "ok" : "fail", consequence: iMot < 5.7 ? "Drivers do not limit thrust." : "Motor stops at full throttle." });

    // ---------------- Mechanical
    const placeholders = data.params.filter((p) => p.status === "placeholder" && p.unit === "g").map((p) => p.id);
    add({ id: "M1", subsystem: "Mechanical", check: "Take-off mass", value: `${massG.toFixed(1)} g`, limit: "-",
      limit_source: "CAD masses (frame, tray, mount) + BOM", evidence: `sim/web/data/drone_data.json; placeholders: ${placeholders.join(", ")}`,
      verdict: "ok", consequence: "Used as the plant mass." });
    add({ id: "M2", subsystem: "Mechanical", check: "Prop, frame, camera and antenna clearances", value: "7 of 7 checks OK",
      limit: "no overlap", limit_source: "CAD: 3d/render.ps1", evidence: "CLAUDE.md TODO 9", verdict: "ok",
      consequence: "No prop strike at spin-up." });

    // ---------------- Propulsion: hover duty against the firmware cap (MAX_THRUST 60000 -> duty 0.914)
    const trimAt = (vo) => D.hoverTrim(pc, vo);
    const t42 = trimAt(4.2), t37 = trimAt(3.7);
    const dMax = (t) => Math.max(...t.duty);
    let lo = 3.0, hi = 4.2, vStar = null;
    if (dMax(t42) <= D.DUTY_MAX_FW) {
      if (dMax(trimAt(3.0)) <= D.DUTY_MAX_FW) vStar = 3.0;
      else { for (let i = 0; i < 40; i++) { const m = (lo + hi) / 2; if (dMax(trimAt(m)) <= D.DUTY_MAX_FW) hi = m; else lo = m; } vStar = hi; }
    }
    const tw37 = D.maxThrust(pc, 3.7)[0] / W;
    const mean = (a) => (a[0] + a[1] + a[2] + a[3]) / 4;
    const hoverThr = mean(t42.duty) / D.DUTY_MAX_FW;          // stick 1.0 = thrust 60000 = duty 0.914
    let pv, pc2;
    if (vStar === null) { pv = "fail"; pc2 = "Props spin up at full throttle, the drone does not leave the ground."; }
    else if (vStar > 3.45) {
      pv = "marginal";
      pc2 = `Lifts off on a fresh battery; below ${vStar.toFixed(2)} V open-circuit (about ${(socAt(vStar) * 100).toFixed(0)} % charge) full throttle can no longer hold height and it sinks.`;
    } else { pv = "ok"; pc2 = "Hovers over the usable battery range."; }
    add({ id: "P1", subsystem: "Propulsion", check: "Hover duty against the firmware duty cap (MAX_THRUST 60000)",
      value: `${dMax(t42).toFixed(3)} at 4.2 V (about ${(hoverThr * 100).toFixed(0)} % throttle), ${dMax(t37).toFixed(3)} at 3.7 V; T/W ${tw37.toFixed(2)} at 3.7 V`,
      limit: `${D.DUTY_MAX_FW.toFixed(3)}`, limit_source: "firmware: ESP-Drone 9d5a4f8 power_distribution, MAX_THRUST",
      evidence: `kv, ct, r_motor, prop 31 mm: ${ph("kv")} (drone_data.json); sim/hasil/laporan.md check_hover`, verdict: pv, consequence: pc2 });
    const iHover = t37.iTotal + P.i_elec, minutes = (P.capacity_mah * P.usable_fraction / 1000) / iHover * 60;
    add({ id: "P2", subsystem: "Propulsion", check: "Hover current and flight time (80 % of 300 mAh)",
      value: `${iHover.toFixed(2)} A, ~${minutes.toFixed(1)} min`, limit: "-", limit_source: "derived: hover trim at 3.7 V",
      evidence: "drone_data.json capacity_mah, usable_fraction", verdict: "ok", consequence: "Battery drains in real time during the run." });
    add({ id: "P3", subsystem: "Propulsion", check: "Battery C-rating and internal resistance", value: "no part number in BOM",
      limit: "peak current ~" + (4 * iMot).toFixed(1) + " A", limit_source: "no data: battery data sheet", evidence: "BOM_drone_fc.csv (battery not listed)",
      verdict: "not checked", consequence: "Sag uses the placeholder r_int 0.15 ohm; no brownout modelled." });

    // ---------------- Firmware against hardware
    const stock = v.remap === "stock";
    add({ id: "F1", subsystem: "Firmware", check: "IMU axes (U3 on the bottom side) against the firmware remap",
      value: stock ? "stock ESP-Drone signs" : "Y and Z signs flipped in step 2.4 (README plan)",
      limit: "remap that matches the board", limit_source: "board: U3 side B, sim check_imu_orientasi",
      evidence: "drone_fc.kicad_pcb U3; README section Firmware; firmware not written yet", verdict: stock ? "fail" : "ok",
      consequence: stock ? "Control acts the wrong way: diverges as soon as it takes off." : "Attitude control works (fix still has to be made in firmware)." });
    add({ id: "F2", subsystem: "Firmware", check: "Roll/pitch loop phase margin with firmware PID gains", value: "14 deg roll, 15 deg pitch",
      limit: "45 deg (common target)", limit_source: "derived: sim/run_checks.py check_margin", evidence: "sim/hasil/laporan.md (motor time constant placeholder ~66 ms)",
      verdict: "marginal", consequence: "Visible wobble after quick stick moves; comes from the firmware translation, nothing added." });
    add({ id: "F3", subsystem: "Firmware", check: "Flight modes available on this board", value: "angle (stabilize) only",
      limit: "-", limit_source: "firmware: ESP-Drone; no barometer or ToF on the board", evidence: "design.py (no MS5611/VL53L1X)",
      verdict: "ok", consequence: "You hold height yourself with the throttle; no altitude hold." });

    const notChecked = [
      "Motor and propeller thrust table: placeholder (kv 19000, ct 0.12), not measured; fill sim/data/ukur_motor.csv",
      "Battery C-rating, real internal resistance and brownout of the ESP32-S3",
      "Frame vibration modes and motor noise into the IMU (needs a 3D / vibration study)",
      "Crash impact limit of the frame (any hard hit ends the run)",
      "WiFi link latency between the phone app and the drone",
    ];
    const counts = { ok: 0, marginal: 0, fail: 0, "not checked": 0 };
    findings.forEach((f) => counts[f.verdict]++);
    return { variant: v, settings: settings(v), mass_g: massG, vStar, findings, notChecked, counts };
  }

  return { VARIANTS, preflight, settings, socAt };
});

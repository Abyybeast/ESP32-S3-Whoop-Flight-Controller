// Headless checks of the field test (skill project-field-test, step 8). Run from sim/field: node check_field.mjs
// The plant and firmware have their own checks (sim/web/tests/check_drone.mjs, test_web_kontrak.py); these check the
// gate, its mutations and the courses. Exit code 1 if any check fails.
import { createRequire } from "node:module";
import fs from "node:fs";
const require = createRequire(import.meta.url);
const D = require("../web/drone_model.js"), G = require("./gate.js");
const data = JSON.parse(fs.readFileSync("../web/data/drone_data.json", "utf8"));
const scene = JSON.parse(fs.readFileSync("scene.json", "utf8"));
let bad = 0;
const check = (name, ok, detail) => { console.log(`[${ok ? "OK  " : "FAIL"}] ${name}: ${detail}`); if (!ok) bad++; };

function fly(variant, thr, secs, { vOcv = null, pitch = 0 } = {}) {
  const g = G.preflight(D, data, variant);
  const L = new D.LiveSim(data, { ...g.settings, ...(vOcv ? { battery: "fixed" } : {}) });
  if (vOcv) { L.settings.battery = "fixed"; }
  let zmax = 0, tilt = 0;
  for (let k = 0; k < secs * 1000; k++) {
    if (k % 20 === 0) L.input({ roll: 0, pitch: k > 1500 ? pitch : 0, yaw: 0, throttle: k < 200 ? 0 : thr });
    L.tick();
    const o = L.outputs(); zmax = Math.max(zmax, o.z); tilt = Math.max(tilt, Math.abs(o.roll), Math.abs(o.pitch));
  }
  return { L, zmax, tilt, o: L.outputs() };
}

const gA = G.preflight(D, data, "A"), gB = G.preflight(D, data, "B"), gC = G.preflight(D, data, "C");
check("gate A matches sim/hasil/laporan.md (31.9 g, T/W 1.07 at 3.7 V)", Math.abs(gA.mass_g - 31.87) < 0.05 && /T\/W 1\.07/.test(gA.findings.find((f) => f.id === "P1").value), `${gA.mass_g.toFixed(2)} g, ${gA.findings.find((f) => f.id === "P1").value}`);
check("gate A: P1 marginal, no fail", gA.counts.fail === 0 && gA.findings.find((f) => f.id === "P1").verdict === "marginal", JSON.stringify(gA.counts));
check("mutation C (stock IMU remap): F1 fail", gC.findings.find((f) => f.id === "F1").verdict === "fail", JSON.stringify(gC.counts));
check("variant B lighter: hover limit voltage lower than A", gB.vStar < gA.vStar, `A ${gA.vStar.toFixed(2)} V, B ${gB.vStar.toFixed(2)} V`);

let r = fly("A", 1.0, 3);
check("A, fresh battery, full throttle: lifts off", r.zmax > 0.3, `z max ${r.zmax.toFixed(2)} m`);
{ // A at 3.7 V open-circuit: hover needs duty above the cap, full throttle cannot climb out of ground effect
  const L = new D.LiveSim(data, { ...gA.settings, battery: "fixed" });
  L.settings.battery = "fixed";
  const s = new D.SimSession(data, { withCamera: true, vOcv: 3.7 }, { startInAir: true, altRef: 1.0 });
  let z0 = s.x[2];
  for (let k = 0; k < 2000; k++) s.step(k < 50 ? [0, 0, 0, 0] : [0, 0, 0, 60000]);
  check("A at 3.7 V, in the air at full throttle: sinks", s.x[2] < z0 - 0.05, `z ${z0.toFixed(2)} -> ${s.x[2].toFixed(2)} m in 2 s`);
}
r = fly("C", 1.0, 4);
check("C (stock remap): flips or crashes after lift-off", r.L.crashed && /flipped|hit/.test(r.L.crashReason), `${r.L.crashReason}, tilt max ${r.tilt.toFixed(0)} deg`);
r = fly("A", 0.0, 2);
check("throttle 0: stays on the floor, motors off", r.zmax < 0.02 && Math.max(r.o.d1, r.o.d2, r.o.d3, r.o.d4) === 0, `z max ${r.zmax.toFixed(3)} m`);
{ // thrust lock: throttle up without a 0 first
  const L = new D.LiveSim(data, gA.settings);
  for (let k = 0; k < 1500; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: 0.95 }); L.tick(); }
  check("ESP-Drone thrust lock: no lift without throttle 0 first", L.outputs().z < 0.02 && L.sesi.fw.commander.thrustLocked, `z ${L.outputs().z.toFixed(3)} m, locked ${L.sesi.fw.commander.thrustLocked}`);
}
{ // watchdog: packets stop in the air -> motors off within ~2 s
  const L = new D.LiveSim(data, gA.settings);
  for (let k = 0; k < 1500; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: k < 200 ? 0 : 0.5 }); L.tick(); }
  const dOn = Math.max(...L.st.duty);
  for (let k = 0; k < 2050; k++) L.tick();
  check("watchdog: motors spinning, packets stop for 2.05 s -> motors off (leveling keeps the last thrust until then)", dOn > 0.3 && L.watchdog() === "off" && Math.max(L.st.duty[0], L.st.duty[1], L.st.duty[2], L.st.duty[3]) === 0, `motors at duty ${dOn.toFixed(2)} when packets stopped, then ${L.watchdog()}`);
}
{ // height hold (training aid): reaches 0.8 m on a fresh battery; on a low battery the duty cap still wins
  const run = (soc) => {
    const L = new D.LiveSim(data, { ...gA.settings, altAssist: true });
    const x = L.sesi.x; x[x.length - 1] = soc;
    for (let k = 0; k < 8000; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: k < 200 ? 0 : 0.8 / 2.5 }); L.tick(); }
    return L.outputs().z;
  };
  const zFull = run(1.0), zLow = run(0.3);
  check("height hold: 0.8 m on a full battery, cannot hold it at 30 % charge (A)", Math.abs(zFull - 0.8) < 0.08 && zLow < 0.3, `z ${zFull.toFixed(2)} m full, ${zLow.toFixed(2)} m at 30 %`);
}
{ // stick sign: yaw > 0 turns right (clockwise from above = attitude yaw angle decreasing)
  const L = new D.LiveSim(data, { ...gB.settings, altAssist: true });
  for (let k = 0; k < 3500; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: k > 3000 ? 0.5 : 0, throttle: k < 300 ? 0 : 0.4 }); L.tick(); }
  check("yaw stick +0.5 for 0.5 s turns right (clockwise)", L.outputs().yaw < -10, `yaw angle ${L.outputs().yaw.toFixed(1)} deg`);
}
for (const c of scene.courses) {
  const [Lx, Wy, H] = c.room.ukuran;
  const inside = c.room.gerbang.every((g) => Math.abs(g.pusat[0]) + g.lebar < Lx / 2 && Math.abs(g.pusat[1]) + g.lebar < Wy / 2 && g.pusat[2] + g.tinggi / 2 < H);
  const start = D.collision(c.room, [0, 0, 0.05]) === null;
  const fits = c.room.gerbang.every((g) => g.lebar - 2 * c.room.r_drone > 0.096);
  check(`course ${c.id}: gates inside the room, start pad clear, opening wider than the drone`, inside && start && fits, `${c.room.gerbang.length} gates`);
}
process.exit(bad ? 1 : 0);

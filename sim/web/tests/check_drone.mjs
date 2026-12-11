// Headless checks of drone_model.js against closed-form results and the live rules (skill interactive-physics-sim,
// step 5). Run: node sim/web/tests/check_drone.mjs    Exit code 1 if any check fails.
import { createRequire } from "node:module";
import { fileURLToPath } from "node:url";
import path from "node:path";
import fs from "node:fs";

const require = createRequire(import.meta.url);
const here = path.dirname(fileURLToPath(import.meta.url));
const D = require(path.join(here, "..", "drone_model.js"));
const data = JSON.parse(fs.readFileSync(path.join(here, "..", "data", "drone_data.json"), "utf8"));
let failed = 0;
function check(name, fn) {
  try {
    const { ok, detail } = fn();
    console.log(`[${ok ? "OK  " : "FAIL"}] ${name}: ${detail}`);
    if (!ok) failed++;
  } catch (e) { console.log(`[FAIL] ${name}: threw ${e.stack}`); failed++; }
}

check("free fall without drag: z(t) = z0 − g t²/2 (RK4 is exact for a parabola)", () => {
  const s = new D.SimSession(data, { noise: false, params: { cda_xy: 0, cda_z: 0, k_rotor_drag: 0 } }, { startInAir: true, altRef: 2.0 });
  s.x = s.x.map((v, i) => (i >= 13 && i < 17 ? 0 : v));      // rotors stopped
  let x = s.x;
  for (let k = 0; k < 500; k++) [x] = s.plant.step(k * D.DT, x, [0, 0, 0, 0]);
  const exp = 2.0 - 0.5 * D.G * 0.5 ** 2;
  return { ok: Math.abs(x[2] - exp) < 1e-9, detail: `z(0.5 s) = ${x[2].toFixed(12)} m, analytic ${exp.toFixed(12)} m` };
});

check("hover trim: thrust = weight, net force and torque ≈ 0 at 2 m (outside ground effect)", () => {
  const s = new D.SimSession(data, { noise: false }, { startInAir: true, altRef: 2.0 });
  const T = s.trim.thrust.reduce((a, b) => a + b, 0), W = s.plant.m * D.G;
  const d = s.plant.derivs(0, s.x, s.trim.duty, s.trim.vBus);
  const acc = Math.hypot(...d.acc), wd = Math.hypot(...d.omegaDot), dmot = Math.max(...d.dx.slice(13, 17).map(Math.abs));
  return { ok: Math.abs(T - W) < 1e-12 && acc < 1e-3 && wd < 1e-3 && dmot < 1e-6,
    detail: `ΣT = ${(T * 1e3).toFixed(4)} mN, W = ${(W * 1e3).toFixed(4)} mN, |a| = ${acc.toExponential(2)} m/s², |ω̇| = ${wd.toExponential(2)} rad/s², max |dω_motor| = ${dmot.toExponential(2)}` };
});

check("motor at constant voltage settles at the analytic steady state (quadratic in ω)", () => {
  const P = D.paramValues(data), m = D.motorParams(P, data.prop_d_m), v = 2.0;
  const [wss] = D.steadyState(v, m);
  let w = 0;
  for (let k = 0; k < 15000; k++) {                        // 1.5 s, about 20 motor time constants, Euler at 0.1 ms
    const i = Math.max(0, (v - m.ke * w) / m.r_total), tq = m.ke * i - m.kq * w * w - (w > 0 ? m.ke * m.i0 : 0);
    w += (tq / m.j) * 1e-4;
  }
  return { ok: Math.abs(w - wss) / wss < 1e-3, detail: `ω after 1.5 s = ${w.toFixed(2)} rad/s, steady state ${wss.toFixed(2)} rad/s (${((wss * 60) / (2 * Math.PI)).toFixed(0)} rpm)` };
});

check("live: thrust stays locked until throttle 0, then the drone lifts off (throttle 0.9 > hover)", () => {
  const L = new D.LiveSim(data, { noise: false });
  const fly = (stick, s) => { for (let k = 0; k < s * 1000; k++) { if (k % 20 === 0) L.input(stick); L.tick(); } };
  fly({ roll: 0, pitch: 0, yaw: 0, throttle: 0.9 }, 0.5);
  const zLocked = L.outputs().z, said = L.messages.some((m) => m.text.includes("thrust locked"));
  fly({ roll: 0, pitch: 0, yaw: 0, throttle: 0 }, 0.2);
  fly({ roll: 0, pitch: 0, yaw: 0, throttle: 0.9 }, 0.8);
  const zUp = L.outputs().z;
  return { ok: said && zLocked < 0.02 && zUp > zLocked + 0.1, detail: `z locked ${zLocked.toFixed(3)} m, after unlock ${zUp.toFixed(3)} m, message: ${said}` };
});

check("live: altitude assist holds z = throttle × 2.5 m within 5 cm", () => {
  const L = new D.LiveSim(data, { noise: true, altAssist: true });
  for (let k = 0; k < 200; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: 0 }); L.tick(); }
  for (let k = 0; k < 6000; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: 0.4 }); L.tick(); }
  const z = L.outputs().z;
  return { ok: Math.abs(z - 1.0) < 0.05 && !L.crashed, detail: `z after 6 s = ${z.toFixed(3)} m (target 1.000 m)` };
});

check("live: flying into the +x wall is a crash and the drone stays inside the room", () => {
  const L = new D.LiveSim(data, { noise: false, altAssist: true });
  for (let k = 0; k < 200; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: 0 }); L.tick(); }
  for (let k = 0; k < 3000; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 0, yaw: 0, throttle: 0.4 }); L.tick(); }
  for (let k = 0; k < 8000 && !L.crashed; k++) { if (k % 20 === 0) L.input({ roll: 0, pitch: 1, yaw: 0, throttle: 0.4 }); L.tick(); }
  for (let k = 0; k < 2000; k++) L.tick();
  const o = L.outputs();
  return { ok: L.crashed && L.crashReason === "hit a wall" && Math.abs(o.x) < 3 && o.z < 0.05, detail: `crashed: ${L.crashReason || "no"}, rest at x = ${o.x.toFixed(2)} m, z = ${o.z.toFixed(3)} m` };
});

check("speed: the live session runs well above real time", () => {
  const L = new D.LiveSim(data, {}), t0 = performance.now();
  for (let k = 0; k < 10000; k++) { if (k % 20 === 0) L.input({ roll: 0.2, pitch: 0, yaw: 0, throttle: 0.6 }); L.tick(); }
  const ms = performance.now() - t0, f = 10000 / ms;
  return { ok: f > 3, detail: `10 s simulated in ${ms.toFixed(0)} ms (${f.toFixed(1)}× real time)` };
});

process.exit(failed ? 1 : 0);

// Tes fungsi murni viewer: node --test sim/live/tests_js/
const test = require("node:test");
const assert = require("node:assert");
const U = require("../static/js/util.js");

const dekat = (a, b, tol = 1e-9) => a.forEach((v, i) => assert.ok(Math.abs(v - b[i]) < tol, `${a} vs ${b}`));

test("duniaKeThree", () => assert.deepStrictEqual(U.duniaKeThree([1, 2, 3]), [1, 3, -2]));

test("quatKeThree", () => assert.deepStrictEqual(U.quatKeThree([1, 0.1, 0.2, 0.3]), { x: 0.1, y: 0.3, z: -0.2, w: 1 }));

test("deadzone", () => {
  assert.equal(U.deadzone(0.05, 0.08), 0);
  assert.ok(Math.abs(U.deadzone(1, 0.08) - 1) < 1e-12);
  assert.ok(Math.abs(U.deadzone(-1, 0.08) + 1) < 1e-12);
});

test("keyboard", () => {
  const s = U.keyboardKeStik(new Set(["w", "d", "ArrowUp"]), 0.5, 0.1);
  assert.deepStrictEqual([s.pitch, s.roll, s.yaw], [1, 1, 0]);
  assert.ok(Math.abs(s.throttle - 0.55) < 1e-12);
  assert.equal(U.keyboardKeStik(new Set([" "]), 0.7, 0.1).throttle, 0);
  assert.equal(U.keyboardKeStik(new Set(["ArrowDown"]), 0.01, 0.1).throttle, 0);
});

test("gamepad mode 2", () => {
  const d = (0.5 - 0.08) / (1 - 0.08);
  assert.deepStrictEqual(U.gamepadKeStik([0.5, -1, 0, -0.5]), { yaw: d, throttle: 1, roll: 0, pitch: d });
});

test("interpFrame", () => {
  const f = [{ t: 0, pos: [0, 0, 0], quat: [1, 0, 0, 0] }, { t: 1, pos: [2, 0, 0], quat: [1, 0, 0, 0] }];
  assert.deepStrictEqual(U.interpFrame(f, 0.5).pos, [1, 0, 0]);
  assert.deepStrictEqual(U.interpFrame(f, 9).pos, [2, 0, 0]);
  assert.deepStrictEqual(U.interpFrame(f, -1).pos, [0, 0, 0]);
});

// Kebalikan euler_from_quat (sensfusion6): rpy firmware = (phi, -theta, psi) dari ZYX standar.
test("rpyFwKeQuat", () => {
  dekat(U.rpyFwKeQuat(0, 0, 0), [1, 0, 0, 0]);
  const r = (d) => (d * Math.PI) / 180;
  dekat(U.rpyFwKeQuat(30, 0, 0), [Math.cos(r(15)), Math.sin(r(15)), 0, 0]);       // roll kanan
  dekat(U.rpyFwKeQuat(0, 20, 0), [Math.cos(r(10)), 0, -Math.sin(r(10)), 0]);      // hidung naik
  dekat(U.rpyFwKeQuat(0, 0, 90), [Math.cos(r(45)), 0, 0, Math.sin(r(45))]);       // yaw kiri
});

test("teksJatuh", () => {
  assert.equal(U.teksJatuh("dinding"), "crashed: hit a wall");
  assert.equal(U.teksJatuh("flipped (roll 150°, pitch 3°)"), "crashed: flipped (roll 150°, pitch 3°)");
  assert.equal(U.teksJatuh(""), "crashed");
});

test("niceTicks (gaya sumbu MATLAB: langkah 1/2/5 x 10^k)", () => {
  assert.deepStrictEqual(U.niceTicks(0, 1, 5).ticks, [0, 0.2, 0.4, 0.6, 0.8, 1]);
  assert.deepStrictEqual(U.niceTicks(-12.3, 27.8, 5).ticks, [-10, 0, 10, 20]);
  assert.deepStrictEqual(U.niceTicks(0, 3, 4).ticks, [0, 1, 2, 3]);
  assert.equal(U.niceTicks(2, 2, 5).ticks.length >= 1, true);              // rentang nol tidak error
});

/* Fungsi murni viewer (diuji dengan node --test). Script klasik: window.SimUtil di browser,
 * module.exports di Node. Tidak ada fisika di sini: hanya konversi, masukan, dan interpolasi. */
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.SimUtil = api;
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";
  const DEG = Math.PI / 180;
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);

  /** Dunia sim (z atas) -> three.js (y atas): (x, y, z) -> (x, z, -y). */
  function duniaKeThree(v) {
    return [v[0], v[2], -v[1]];
  }

  /** Kuaternion sim [w, x, y, z] -> kuaternion three {x, y, z, w} di kerangka three (y atas). */
  function quatKeThree(q) {
    return { x: q[1], y: q[3], z: -q[2], w: q[0] };
  }

  function deadzone(v, dz) {
    const a = Math.abs(v);
    if (a < dz) return 0;
    return Math.sign(v) * (a - dz) / (1 - dz);
  }

  /** Tombol keyboard -> stik. throttle naik/turun bertahap 0.5/s dengan panah atas/bawah. */
  function keyboardKeStik(tombol, throttleLama, dt) {
    const ada = (k) => tombol.has(k) || tombol.has(k.toUpperCase());
    let throttle = throttleLama;
    if (tombol.has("ArrowUp")) throttle += 0.5 * dt;
    if (tombol.has("ArrowDown")) throttle -= 0.5 * dt;
    if (tombol.has(" ")) throttle = 0;
    return {
      roll: (ada("d") ? 1 : 0) - (ada("a") ? 1 : 0),
      pitch: (ada("w") ? 1 : 0) - (ada("s") ? 1 : 0),
      yaw: (tombol.has("ArrowRight") ? 1 : 0) - (tombol.has("ArrowLeft") ? 1 : 0),
      throttle: clamp(throttle, 0, 1),
    };
  }

  /** Gamepad mode 2: stik kiri = yaw (x) dan throttle (y, atas = penuh), stik kanan = roll/pitch. */
  function gamepadKeStik(axes, dz = 0.08) {
    return {
      yaw: deadzone(axes[0] || 0, dz),
      throttle: clamp((1 - (axes[1] || 0)) / 2, 0, 1),
      roll: deadzone(axes[2] || 0, dz),
      pitch: -deadzone(axes[3] || 0, dz),
    };
  }

  function nlerp(a, b, f) {
    const dot = a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3];
    const s = dot < 0 ? -1 : 1;
    const q = a.map((v, i) => v + (s * b[i] - v) * f);
    const n = Math.hypot(...q) || 1;
    return q.map((v) => v / n);
  }

  /** Frame rekaman pada waktu t (vektor linear, kuaternion nlerp, dijepit di kedua ujung). */
  function interpFrame(frames, t) {
    if (!frames.length) return null;
    if (t <= frames[0].t) return frames[0];
    const last = frames[frames.length - 1];
    if (t >= last.t) return last;
    let lo = 0, hi = frames.length - 1;
    while (hi - lo > 1) {
      const mid = (lo + hi) >> 1;
      if (frames[mid].t <= t) lo = mid; else hi = mid;
    }
    const a = frames[lo], b = frames[hi];
    const f = (t - a.t) / (b.t - a.t || 1);
    const out = Object.assign({}, f < 0.5 ? a : b);
    for (const k of Object.keys(a)) {
      if (k === "quat") out.quat = nlerp(a.quat, b.quat, f);
      else if (Array.isArray(a[k]) && typeof a[k][0] === "number") out[k] = a[k].map((v, i) => v + (b[k][i] - v) * f);
      else if (typeof a[k] === "number") out[k] = a[k] + (b[k] - a[k]) * f;
    }
    return out;
  }

  /** Kebalikan euler_from_quat (sensfusion6): rpy firmware (derajat) -> [w, x, y, z].
   *  Firmware: roll = phi, pitch = asin(gx) = -theta, yaw = psi, terhadap ZYX standar. */
  function rpyFwKeQuat(roll, pitch, yaw) {
    const hr = (roll * DEG) / 2, hp = (-pitch * DEG) / 2, hy = (yaw * DEG) / 2;
    const cr = Math.cos(hr), sr = Math.sin(hr), cp = Math.cos(hp), sp = Math.sin(hp), cy = Math.cos(hy), sy = Math.sin(hy);
    return [
      cy * cp * cr + sy * sp * sr,
      cy * cp * sr - sy * sp * cr,
      cy * sp * cr + sy * cp * sr,
      sy * cp * cr - cy * sp * sr,
    ];
  }

  /** Base64 float32 little-endian -> Float32Array. */
  function b64KeFloat32(b64) {
    const bin = typeof atob === "function" ? atob(b64) : Buffer.from(b64, "base64").toString("binary");
    const buf = new ArrayBuffer(bin.length);
    const u8 = new Uint8Array(buf);
    for (let i = 0; i < bin.length; i++) u8[i] = bin.charCodeAt(i);
    return new Float32Array(buf);
  }

  /** Tick sumbu "rapi" seperti MATLAB: langkah 1/2/5 x 10^k, sekitar n buah, di dalam [min, max]. */
  function niceTicks(min, max, n = 5) {
    let lo = min, hi = max;
    if (!(hi - lo > 0)) { const r = Math.abs(hi) || 1; lo = hi - r / 2; hi = hi + r / 2; }
    const kasar = (hi - lo) / n, mag = Math.pow(10, Math.floor(Math.log10(kasar))), nr = kasar / mag;
    const step = (nr < 1.5 ? 1 : nr < 3 ? 2 : nr < 7 ? 5 : 10) * mag;
    const dec = Math.max(0, -Math.floor(Math.log10(step)) + 1);
    const ticks = [];
    for (let k = Math.ceil(lo / step - 1e-9); k <= Math.floor(hi / step + 1e-9); k++) ticks.push(Number((k * step).toFixed(dec)) + 0);
    return { step, ticks };
  }

  /** Alasan jatuh dari server (kode tabrakan dunia.py, atau "flipped (...)") -> teks status. */
  const TABRAK = { dinding: "hit a wall", plafon: "hit the ceiling", gerbang: "hit a gate" };
  function teksJatuh(alasan) {
    if (!alasan) return "crashed";
    return `crashed: ${TABRAK[alasan] || alasan}`;
  }

  return { duniaKeThree, quatKeThree, deadzone, keyboardKeStik, gamepadKeStik, interpFrame, rpyFwKeQuat, b64KeFloat32, clamp, niceTicks, teksJatuh };
});

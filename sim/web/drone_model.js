/* drone_model.js: JavaScript twin of the Python simulator in sim/ for the one-file page.
 *   plant 6-DOF (physics.py, motor.py, battery.py, aero.py), MPU-6050 model (sensors.py),
 *   ESP-Drone 9d5a4f8 firmware (firmware/*.py, itself a line-by-line translation of the C),
 *   hover trim (trim.py), tick-by-tick session (simulate.py SimSession), live rules (live/sesi.py, dunia.py, kendali.py).
 * Each section follows its Python file in the same order of operations, so tests/test_web_kontrak.py can run both
 * engines on the same commands and compare them. Data derived from CAD/PCB/firmware headers comes from
 * web/data/drone_data.json (export_data.py). UMD: window.DroneSim in the page, module.exports in Node. */
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.DroneSim = api;
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";
  const DT = 1e-3, G = 9.81, PREROLL_S = 1.5;
  const DEG2RAD = Math.PI / 180, RAD2DEG = 180 / Math.PI;
  const POS = 0, VEL = 3, QUAT = 6, OMEGA = 10, MOT = 13, SOC = 17, NX = 18;

  // ------------------------------------------------------------------ small helpers (Python semantics)
  /** Python round(): half to even. int(round(v)) on a double. */
  function roundHalfEven(v) {
    const f = Math.floor(v), d = v - f;
    if (d > 0.5) return f + 1;
    if (d < 0.5) return f;
    return f % 2 === 0 ? f : f + 1;
  }
  const trunc = Math.trunc;                                    // C cast to int, Python int(float)
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const cross3 = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
  const matVec = (M, v) => [M[0][0] * v[0] + M[0][1] * v[1] + M[0][2] * v[2], M[1][0] * v[0] + M[1][1] * v[1] + M[1][2] * v[2],
    M[2][0] * v[0] + M[2][1] * v[1] + M[2][2] * v[2]];
  const matTVec = (M, v) => [M[0][0] * v[0] + M[1][0] * v[1] + M[2][0] * v[2], M[0][1] * v[0] + M[1][1] * v[1] + M[2][1] * v[2],
    M[0][2] * v[0] + M[1][2] * v[1] + M[2][2] * v[2]];
  const transpose = (M) => [0, 1, 2].map((i) => [M[0][i], M[1][i], M[2][i]]);
  const matMul = (A, B) => [0, 1, 2].map((i) => [0, 1, 2].map((j) => A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j]));

  function inv3(M) {
    const [a, b, c] = M[0], [d, e, f] = M[1], [g, h, i] = M[2];
    const A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g, det = a * A + b * B + c * C;
    return [[A / det, -(b * i - c * h) / det, (b * f - c * e) / det],
      [B / det, (a * i - c * g) / det, -(a * f - c * d) / det],
      [C / det, -(a * h - b * g) / det, (a * e - b * d) / det]];
  }

  /** Solve A x = b (4x4) by Gaussian elimination with partial pivoting, like LAPACK dgesv. */
  function solve(A, b) {
    const n = b.length, M = A.map((r, i) => [...r, b[i]]);
    for (let c = 0; c < n; c++) {
      let p = c;
      for (let r = c + 1; r < n; r++) if (Math.abs(M[r][c]) > Math.abs(M[p][c])) p = r;
      [M[c], M[p]] = [M[p], M[c]];
      for (let r = c + 1; r < n; r++) {
        const f = M[r][c] / M[c][c];
        for (let k = c; k <= n; k++) M[r][k] -= f * M[c][k];
      }
    }
    const x = new Array(n);
    for (let r = n - 1; r >= 0; r--) {
      let s = M[r][n];
      for (let k = r + 1; k < n; k++) s -= M[r][k] * x[k];
      x[r] = s / M[r][r];
    }
    return x;
  }

  /** Seeded PRNG (mulberry32) with standard normals (polar method). Not numpy's stream: noisy runs differ from
   *  Python by design; the contract test runs with noise off and passes the gyro bias explicitly. */
  function rng(seed) {
    let a = seed >>> 0, spare = null;
    function u() {
      a = (a + 0x6d2b79f5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    }
    function n() {
      if (spare !== null) { const s = spare; spare = null; return s; }
      let v1, v2, s;
      do { v1 = 2 * u() - 1; v2 = 2 * u() - 1; s = v1 * v1 + v2 * v2; } while (s >= 1 || s === 0);
      const m = Math.sqrt((-2 * Math.log(s)) / s);
      spare = v2 * m;
      return v1 * m;
    }
    return { u, n };
  }

  // ------------------------------------------------------------------ parameters (params.py)
  function paramValues(data, overrides = {}) {
    const P = {};
    for (const q of data.params) P[q.id] = q.value;
    for (const [k, v] of Object.entries(overrides)) {
      if (!(k in P)) throw new Error(`unknown parameter: ${k}`);
      P[k] = Number(v);
    }
    return P;
  }

  // ------------------------------------------------------------------ mass properties (mass_props.combine)
  function massProps(data, P, withCamera) {
    const parts = data.mass_parts[withCamera ? "camera" : "no_camera"].map((p) => {
      const m = P[p.param];
      return [m * p.factor, p.com_mm, p.I_gmm2.map((r) => r.map((v) => v * m))];
    });
    let m = 0;
    for (const p of parts) m += p[0];
    let s = [0, 0, 0];
    for (const p of parts) s = [s[0] + p[0] * p[1][0], s[1] + p[0] * p[1][1], s[2] + p[0] * p[1][2]];
    const com = s.map((v) => v / m);
    const I = [[0, 0, 0], [0, 0, 0], [0, 0, 0]];
    for (const [mi, ci, Ii] of parts) {
      const d = [ci[0] - com[0], ci[1] - com[1], ci[2] - com[2]], dd = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
      for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) I[i][j] += Ii[i][j] + mi * ((i === j ? dd : 0) - d[i] * d[j]);
    }
    const T = data.T_model_to_body, J = matMul(matMul(T, I), transpose(T)).map((r) => r.map((v) => v * 1e-9));
    return { mass_kg: m / 1000, com_m: [com[1] / 1000, -com[0] / 1000, com[2] / 1000], J };   // model_to_body: (Y, -X, Z)
  }

  // ------------------------------------------------------------------ motor (motor.py)
  function motorParams(P, propD, thrustScale = 1, jScale = 1) {
    const four_pi2 = 4.0 * Math.PI ** 2, rho = P.rho;
    return {
      ke: 60.0 / (2.0 * Math.PI * P.kv),
      r_total: P.r_motor + P.r_fet + P.r_wire_motor,
      i0: P.i0,
      j: P.j_rotor * jScale,
      kt: ((P.ct * rho * propD ** 4) / four_pi2) * P.duct_factor * thrustScale,
      kq: (P.cq * rho * propD ** 5) / four_pi2,
    };
  }
  const motorCurrent = (w, v, p) => Math.max(0.0, (v - p.ke * w) / p.r_total);
  function steadyState(v, p) {
    const a = p.kq, b = (p.ke * p.ke) / p.r_total, c = p.ke * (p.i0 - v / p.r_total);
    if (c >= 0.0) return [0.0, 0.0, motorCurrent(0.0, v, p)];
    const w = a === 0.0 ? -c / b : (-b + Math.sqrt(b * b - 4.0 * a * c)) / (2.0 * a);
    return [w, p.kt * w * w, motorCurrent(w, v, p)];
  }
  function voltageForOmega(w, p) {
    if (w <= 0.0) return 0.0;
    const i = (p.kq * w * w + p.ke * p.i0) / p.ke;
    return p.ke * w + p.r_total * i;
  }

  // ------------------------------------------------------------------ battery (battery.py)
  const OCV = [[0.0, 3.0], [0.05, 3.45], [0.1, 3.68], [0.2, 3.74], [0.3, 3.77], [0.4, 3.79], [0.5, 3.82], [0.6, 3.87],
    [0.7, 3.92], [0.8, 3.98], [0.9, 4.06], [1.0, 4.2]];
  function interp(x, tab) {                                      // np.interp: clamps at both ends
    if (x <= tab[0][0]) return tab[0][1];
    if (x >= tab[tab.length - 1][0]) return tab[tab.length - 1][1];
    let k = 1;
    while (tab[k][0] < x) k++;
    const [x0, y0] = tab[k - 1], [x1, y1] = tab[k];
    return y0 + ((x - x0) * (y1 - y0)) / (x1 - x0);
  }
  function battery(P, fixedOcv) {
    return {
      capacity_mah: P.capacity_mah, r_int: P.r_int, r_path: P.r_path, fixedOcv,
      ocv(soc) { return this.fixedOcv !== null ? this.fixedOcv : interp(soc, OCV); },
      terminal(soc, i) { return Math.max(0.0, this.ocv(soc) - i * (this.r_int + this.r_path)); },
      dsoc(i) { return this.fixedOcv !== null ? 0.0 : -i / (this.capacity_mah * 3.6); },
    };
  }

  // ------------------------------------------------------------------ aero and wind (aero.py)
  function groundEffect(h, r) {
    const hh = Math.max(h, r / 2.0);
    return 1.0 / (1.0 - (r / (4.0 * hh)) ** 2);
  }
  function wind({ constant = [0, 0, 0], gusts = [], turbSigma = 0, turbTau = 0.5, seed = 0 } = {}) {
    const w = { constant: [...constant], gusts: [...gusts], turbSigma, turb: null };
    if (turbSigma > 0) {                                          // AR(1) at 1 ms for 120 s, like Wind.__post_init__
      const n = Math.round(120.0 / 1e-3) + 1, r = rng(seed + 7), a = Math.exp(-1e-3 / turbTau), b = turbSigma * Math.sqrt(1 - a * a);
      const x = new Float64Array(3 * n);
      for (let i = 0; i < 3; i++) x[i] = turbSigma * r.n();
      for (let k = 1; k < n; k++) for (let i = 0; i < 3; i++) x[3 * k + i] = a * x[3 * (k - 1) + i] + b * r.n();
      w.turb = x;
    }
    w.velocity = function (t) {
      const v = [...this.constant];
      for (const g of this.gusts)
        if (g.t0 <= t && t <= g.t0 + g.duration) {
          const c = 1.0 - Math.cos((2.0 * Math.PI * (t - g.t0)) / g.duration);
          for (let i = 0; i < 3; i++) v[i] = v[i] + g.amplitude[i] * 0.5 * c;
        }
      if (this.turb) {
        const n = this.turb.length / 3, k = Math.min(Math.floor(t / 1e-3), n - 2), f = t / 1e-3 - k;
        for (let i = 0; i < 3; i++) v[i] = v[i] + (1.0 - f) * this.turb[3 * k + i] + f * this.turb[3 * (k + 1) + i];
      }
      return v;
    };
    return w;
  }

  // ------------------------------------------------------------------ plant (physics.py)
  function quatToRot(q) {
    const [w, x, y, z] = q;
    return [
      [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ];
  }

  class Plant {
    constructor(cfg) {
      this.cfg = cfg;
      this.m = cfg.mp.mass_kg;
      this.J = cfg.mp.J;
      this.Jinv = inv3(this.J);
      this.com = cfg.mp.com_m;
      this.arm = cfg.layout.pos_body_m.map((p) => [p[0] - this.com[0], p[1] - this.com[1], p[2] - this.com[2]]);
      this.spin = cfg.layout.spin;
      this.motors = [...cfg.motors];
      this.lastI = cfg.i_elec;
    }
    restHeight() { return this.com[2] - this.cfg.z_min_m; }
    initialState(pos = [0, 0, 0], soc = 1.0, motorOmega = null) {
      const x = new Array(NX).fill(0);
      x[0] = pos[0]; x[1] = pos[1]; x[2] = pos[2];
      x[QUAT] = 1.0;
      if (motorOmega) for (let k = 0; k < 4; k++) x[MOT + k] = motorOmega[k];
      x[SOC] = soc;
      return x;
    }
    applyImpulse(x, dDps) {
      const y = [...x];
      for (let i = 0; i < 3; i++) y[OMEGA + i] += dDps[i] * DEG2RAD;
      return y;
    }
    derivs(t, x, duty, vBus) {
      const q = [x[6], x[7], x[8], x[9]], R = quatToRot(q), omega = [x[10], x[11], x[12]];
      const thrusts = [0, 0, 0, 0], currents = [0, 0, 0, 0], dmot = [0, 0, 0, 0];
      let yawReact = 0.0, hRot = 0.0;
      for (let k = 0; k < 4; k++) {
        const p = this.motors[k];
        let w = x[MOT + k];
        if (w < 0.0) w = 0.0;
        const v = duty[k] * vBus;
        let i = (v - p.ke * w) / p.r_total;
        if (i < 0.0) i = 0.0;
        const tq = p.ke * i - p.kq * w * w - (w > 0.0 ? p.ke * p.i0 : 0.0);
        dmot[k] = w <= 0.0 && tq < 0.0 ? 0.0 : tq / p.j;
        const a = this.arm[k], hProp = x[2] + (R[2][0] * a[0] + R[2][1] * a[1] + R[2][2] * a[2]);
        thrusts[k] = p.kt * w * w * groundEffect(hProp, this.cfg.prop_r_m);
        currents[k] = i;
        yawReact -= this.spin[k] * p.ke * i;
        hRot += this.spin[k] * p.j * w;
      }
      const T = thrusts[0] + thrusts[1] + thrusts[2] + thrusts[3];
      const aero = this.cfg.aero, wv = this.cfg.wind.velocity(t);
      const vAir = matTVec(R, [x[3] - wv[0], x[4] - wv[1], x[5] - wv[2]]);
      const fb = [0.0, 0.0, T], tau = [0.0, 0.0, 0.0];
      if (aero.k_rotor_drag) {                                    // rotor drag acts at each hub: force and torque
        for (let k = 0; k < 4; k++) {
          const fk = [-aero.k_rotor_drag * thrusts[k] * vAir[0], -aero.k_rotor_drag * thrusts[k] * vAir[1], 0.0];
          for (let i = 0; i < 3; i++) fb[i] += fk[i];
          const tk = cross3(this.arm[k], fk);
          for (let i = 0; i < 3; i++) tau[i] += tk[i];
        }
      }
      if (aero.cda_xy || aero.cda_z) {
        const qd = 0.5 * aero.rho;
        fb[0] += -qd * aero.cda_xy * vAir[0] * Math.abs(vAir[0]);
        fb[1] += -qd * aero.cda_xy * vAir[1] * Math.abs(vAir[1]);
        fb[2] += -qd * aero.cda_z * vAir[2] * Math.abs(vAir[2]);
      }
      const acc = matVec(R, fb).map((v) => v / this.m);
      acc[2] -= G;
      for (let k = 0; k < 4; k++) {
        tau[0] += this.arm[k][1] * thrusts[k];
        tau[1] -= this.arm[k][0] * thrusts[k];
      }
      tau[2] += yawReact;
      tau[0] -= omega[1] * hRot;                                  // rotor gyroscopics: w x (0, 0, h)
      tau[1] -= -omega[0] * hRot;
      tau[2] -= 0.0;
      const Jw = matVec(this.J, omega), wJw = cross3(omega, Jw);
      const omegaDot = matVec(this.Jinv, [tau[0] - wJw[0], tau[1] - wJw[1], tau[2] - wJw[2]]);
      const [qw, qx, qy, qz] = q, [wx, wy, wz] = omega;
      const dq = [-qx * wx - qy * wy - qz * wz, qw * wx + qy * wz - qz * wy, qw * wy - qx * wz + qz * wx, qw * wz + qx * wy - qy * wx]
        .map((v) => 0.5 * v);
      const iTotal = duty[0] * currents[0] + duty[1] * currents[1] + duty[2] * currents[2] + duty[3] * currents[3] + this.cfg.i_elec;
      const dx = [x[3], x[4], x[5], acc[0], acc[1], acc[2], ...dq, ...omegaDot, ...dmot, this.cfg.battery.dsoc(iTotal)];
      return { dx, thrusts, currents, acc, omegaDot };
    }
    step(t, x, dutyIn, dt = DT) {
      const duty = dutyIn.map((d) => clamp(d, 0.0, 1.0));
      const vBus = this.cfg.battery.terminal(x[SOC], this.lastI);
      const d1 = this.derivs(t, x, duty, vBus), k1 = d1.dx;
      const k2 = this.derivs(t + dt / 2, x.map((v, i) => v + (dt / 2) * k1[i]), duty, vBus).dx;
      const k3 = this.derivs(t + dt / 2, x.map((v, i) => v + (dt / 2) * k2[i]), duty, vBus).dx;
      const k4 = this.derivs(t + dt, x.map((v, i) => v + dt * k3[i]), duty, vBus).dx;
      const xn = x.map((v, i) => v + (dt / 6.0) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]));
      const n = Math.sqrt(xn[6] * xn[6] + xn[7] * xn[7] + xn[8] * xn[8] + xn[9] * xn[9]);
      for (let i = 6; i < 10; i++) xn[i] /= n;
      for (let k = 0; k < 4; k++) xn[MOT + k] = Math.max(xn[MOT + k], 0.0);
      let acc = d1.acc, onGround = false;
      const rest = this.restHeight();
      if (xn[2] <= rest) {
        xn[2] = rest;
        xn[3] = xn[4] = xn[5] = 0.0;
        xn[10] = xn[11] = xn[12] = 0.0;
        onGround = true;
        if (x[2] <= rest + 1e-12) acc = [0, 0, 0];
      }
      const cur = d1.currents, iBatt = duty[0] * cur[0] + duty[1] * cur[1] + duty[2] * cur[2] + duty[3] * cur[3] + this.cfg.i_elec;
      this.lastI = iBatt;
      return [xn, { thrust: d1.thrusts, current: cur, vBus, acc, omegaDot: d1.omegaDot, onGround, iBatt }];
    }
  }

  // ------------------------------------------------------------------ filter.c lpf2p (firmware/filter_lpf2p.py)
  class Lpf2p {
    constructor(fs, fc) {
      const fr = fs / fc, ohm = Math.tan(Math.PI / fr), c = 1.0 + 2.0 * Math.cos(Math.PI / 4.0) * ohm + ohm * ohm;
      this.b0 = (ohm * ohm) / c;
      this.b1 = 2.0 * this.b0;
      this.b2 = this.b0;
      this.a1 = (2.0 * (ohm * ohm - 1.0)) / c;
      this.a2 = (1.0 - 2.0 * Math.cos(Math.PI / 4.0) * ohm + ohm * ohm) / c;
      this.d1 = 0.0;
      this.d2 = 0.0;
    }
    apply(s) {
      let d0 = s - this.d1 * this.a1 - this.d2 * this.a2;
      if (!Number.isFinite(d0)) d0 = s;
      const out = d0 * this.b0 + this.d1 * this.b1 + this.d2 * this.b2;
      this.d2 = this.d1;
      this.d1 = d0;
      return out;
    }
    reset(v = 0.0) {
      const d = v / (this.b0 + this.b1 + this.b2);
      this.d1 = d;
      this.d2 = d;
      return this.apply(v);
    }
  }

  // ------------------------------------------------------------------ MPU-6050 at U3 (sensors.py)
  const GYRO_LSB_PER_DPS = 32768.0 / 2000.0, ACC_LSB_PER_G = 32768.0 / 16.0, DLPF_HZ = 42.0;
  const int16 = (v) => clamp(roundHalfEven(v), -32768, 32767);

  class Mpu6050 {
    constructor(axesBody, posBody, P, noise, seed, biasG) {
      this.CT = transpose(axesBody);
      this.pos = posBody;
      this.noise = noise;
      this.rand = rng(seed + 1);
      const bw = Math.sqrt(1.57 * DLPF_HZ);
      this.sigmaG = P.gyro_noise * bw;
      this.sigmaA = P.acc_noise * bw;
      if (biasG) this.biasG = [...biasG];
      else {
        const d = [this.rand.n(), this.rand.n(), this.rand.n()], n = Math.hypot(...d);
        this.biasG = d.map((v) => (P.gyro_bias * v) / n);
      }
      this.lpfG = [0, 1, 2].map(() => new Lpf2p(1000.0, DLPF_HZ));
      this.lpfA = [0, 1, 2].map(() => new Lpf2p(1000.0, DLPF_HZ));
      this.started = false;
    }
    sample(x, info, com) {
      const R = quatToRot([x[6], x[7], x[8], x[9]]), w = [x[10], x[11], x[12]];
      const r = [this.pos[0] - com[0], this.pos[1] - com[1], this.pos[2] - com[2]];
      const accW = [info.acc[0], info.acc[1], info.acc[2] + G];
      const a1 = matTVec(R, accW), a2 = cross3(info.omegaDot, r), a3 = cross3(w, cross3(w, r));
      const fBody = [a1[0] + a2[0] + a3[0], a1[1] + a2[1] + a3[1], a1[2] + a2[2] + a3[2]];
      const gc = matVec(this.CT, w.map((v) => v * RAD2DEG)).map((v, i) => v + this.biasG[i]);
      const ac = matVec(this.CT, fBody.map((v) => v / G));
      if (this.noise) {
        for (let i = 0; i < 3; i++) gc[i] = gc[i] + this.sigmaG * this.rand.n();
        for (let i = 0; i < 3; i++) ac[i] = ac[i] + this.sigmaA * this.rand.n();
      }
      if (!this.started) {                                        // the chip ran before the sim: settle the DLPF
        for (let i = 0; i < 3; i++) { this.lpfG[i].reset(gc[i]); this.lpfA[i].reset(ac[i]); }
        this.started = true;
      }
      const g = [0, 1, 2].map((i) => int16(this.lpfG[i].apply(gc[i]) * GYRO_LSB_PER_DPS));
      const a = [0, 1, 2].map((i) => int16(this.lpfA[i].apply(ac[i]) * ACC_LSB_PER_G));
      return [g, a];
    }
  }

  // ------------------------------------------------------------------ firmware: sensors (sensors_proc.py)
  const remapApply = (r, v) => [r.sign[0] * v[r.perm[0]], r.sign[1] * v[r.perm[1]], r.sign[2] * v[r.perm[2]]];

  class SensorsProcessor {
    constructor(d, remap) {
      this.degPerLsb = d.SENSORS_DEG_PER_LSB_CFG;
      this.gPerLsb = d.SENSORS_G_PER_LSB_CFG;
      this.nBias = d.SENSORS_NBR_OF_BIAS_SAMPLES;
      this.varThreshold = d.GYRO_VARIANCE_BASE;
      this.nAccScale = d.SENSORS_ACC_SCALE_SAMPLES;
      this.remap = remap;
      this.gyroLpf = [0, 1, 2].map(() => new Lpf2p(1000, d.GYRO_LPF_CUTOFF_FREQ));
      this.accLpf = [0, 1, 2].map(() => new Lpf2p(1000, d.ACCEL_LPF_CUTOFF_FREQ));
      this.buffer = Array.from({ length: this.nBias }, () => [0, 0, 0]);
      this.head = 0;
      this.filled = false;
      this.bias = [0.0, 0.0, 0.0];
      this.biasFound = false;
      this.varianceSampleTime = 0;
      this.tick = 0;
      this.accScale = 1.0;
      this.accScaleSum = 0.0;
      this.accScaleCount = 0;
      this.accScaleFound = false;
    }
    processGyroBias(g) {
      this.buffer[this.head] = g;
      this.head++;
      if (this.head >= this.nBias) { this.head = 0; this.filled = true; }
      if (!this.biasFound && this.filled) {
        const n = this.nBias, sums = [0, 0, 0], sqs = [0, 0, 0];
        for (const b of this.buffer) for (let i = 0; i < 3; i++) { sums[i] += b[i]; sqs[i] += b[i] * b[i]; }
        const v = [0, 1, 2].map((i) => sqs[i] - Math.floor((sums[i] * sums[i]) / n));   // int64 like C (N * variance)
        if (v.every((x) => x < this.varThreshold) && this.varianceSampleTime + 1000 < this.tick) {
          this.varianceSampleTime = this.tick;
          this.bias = sums.map((s) => s / n);
          this.biasFound = true;
        }
      }
      return this.biasFound;
    }
    processAccScale(a) {
      if (!this.accScaleFound) {
        let s = 0;
        for (const v of a) s += (v * this.gPerLsb) ** 2;
        this.accScaleSum += Math.sqrt(s);
        this.accScaleCount++;
        if (this.accScaleCount === this.nAccScale) {
          this.accScale = this.accScaleSum / this.nAccScale;
          this.accScaleFound = true;
        }
      }
    }
    feed(gRaw, aRaw) {
      this.tick++;
      const g = gRaw.map(trunc), a = aRaw.map(trunc);
      const found = this.processGyroBias(g);
      if (found) this.processAccScale(a);
      const gb = remapApply(this.remap, [g[0] - this.bias[0], g[1] - this.bias[1], g[2] - this.bias[2]]);
      const gyro = [0, 1, 2].map((i) => this.gyroLpf[i].apply(gb[i] * this.degPerLsb));
      const ar = remapApply(this.remap, a), as = ar.map((v) => (v * this.gPerLsb) / this.accScale);
      // sensorsAccAlignToGravity with roll/pitch calibration 0 (cos 1, sin 0), kept literal
      const rx = as[0], ry = as[1] * 1 - as[2] * 0, rz = as[1] * 0 + as[2] * 1;
      const al = [rx * 1 - rz * 0, ry, -rx * 0 + rz * 1];
      const acc = [0, 1, 2].map((i) => this.accLpf[i].apply(al[i]));
      if (!found) return null;
      return { gyro, acc };
    }
  }

  // ------------------------------------------------------------------ firmware: Mahony (sensfusion6.py)
  function eulerFromQuat(q) {
    const [qw, qx, qy, qz] = q;
    let gx = 2.0 * (qx * qz - qw * qy);
    const gy = 2.0 * (qw * qx + qy * qz), gz = qw * qw - qx * qx - qy * qy + qz * qz;
    gx = Math.max(-1.0, Math.min(1.0, gx));
    const yaw = Math.atan2(2.0 * (qw * qz + qx * qy), qw * qw + qx * qx - qy * qy - qz * qz) * RAD2DEG;
    const pitch = Math.asin(gx) * RAD2DEG;                        // "Pitch seems to be inverted" (C comment)
    const roll = Math.atan2(gy, gz) * RAD2DEG;
    return [roll, pitch, yaw];
  }

  class Sensfusion6 {
    constructor(d) {
      this.twoKp = d.TWO_KP_DEF;
      this.twoKi = d.TWO_KI_DEF;
      this.ifb = [0.0, 0.0, 0.0];
      this.q = [1.0, 0.0, 0.0, 0.0];
    }
    updateQ(gx, gy, gz, ax, ay, az, dt) {
      gx *= DEG2RAD; gy *= DEG2RAD; gz *= DEG2RAD;
      let [qw, qx, qy, qz] = this.q;
      if (!(ax === 0.0 && ay === 0.0 && az === 0.0)) {
        const rn = 1.0 / Math.sqrt(ax * ax + ay * ay + az * az);
        ax *= rn; ay *= rn; az *= rn;
        const hvx = qx * qz - qw * qy, hvy = qw * qx + qy * qz, hvz = qw * qw - 0.5 + qz * qz;
        const hex = ay * hvz - az * hvy, hey = az * hvx - ax * hvz, hez = ax * hvy - ay * hvx;
        if (this.twoKi > 0.0) {
          this.ifb[0] += this.twoKi * hex * dt;
          this.ifb[1] += this.twoKi * hey * dt;
          this.ifb[2] += this.twoKi * hez * dt;
          gx += this.ifb[0]; gy += this.ifb[1]; gz += this.ifb[2];
        } else this.ifb = [0.0, 0.0, 0.0];
        gx += this.twoKp * hex; gy += this.twoKp * hey; gz += this.twoKp * hez;
      }
      gx *= 0.5 * dt; gy *= 0.5 * dt; gz *= 0.5 * dt;
      const qa = qw, qb = qx, qc = qy;
      qw += -qb * gx - qc * gy - qz * gz;
      qx += qa * gx + qc * gz - qz * gy;
      qy += qa * gy - qb * gz + qz * gx;
      qz += qa * gz + qb * gy - qc * gx;
      const rn = 1.0 / Math.sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
      this.q = [qw * rn, qx * rn, qy * rn, qz * rn];
    }
  }

  // ------------------------------------------------------------------ firmware: commander (commander_rpyt.py, commander.py)
  const nullSetpoint = () => ({ attitude: { roll: 0, pitch: 0, yaw: 0 }, attitudeRate: { roll: 0, pitch: 0, yaw: 0 }, thrust: 0.0,
    mode: { x: "disable", y: "disable", z: "disable", roll: "disable", pitch: "disable", yaw: "disable" } });
  const copySetpoint = (s) => ({ attitude: { ...s.attitude }, attitudeRate: { ...s.attitudeRate }, thrust: s.thrust, mode: { ...s.mode } });

  class CommanderRpyt {
    constructor(d) { this.minThrust = d.MIN_THRUST; this.maxThrust = d.MAX_THRUST; this.thrustLocked = true; }
    decode(roll, pitch, yawRate, thrustRaw, priorityDisabled) {
      const raw = trunc(thrustRaw) & 0xffff;
      if (priorityDisabled) this.thrustLocked = true;
      if (raw === 0) this.thrustLocked = false;
      const thrust = this.thrustLocked || raw < this.minThrust ? 0.0 : Math.min(raw, this.maxThrust);
      return { attitude: { roll, pitch, yaw: 0 }, attitudeRate: { roll: 0, pitch: 0, yaw: -yawRate }, thrust,   // yaw inverted (legacy)
        mode: { x: "disable", y: "disable", z: "disable", roll: "abs", pitch: "abs", yaw: "velocity" } };
    }
  }

  class Commander {
    constructor(wdt) { this.stabilizeMs = wdt.stabilize; this.shutdownMs = wdt.shutdown; this.priorityDisabled = true; this.sp = nullSetpoint(); this.ts = 0; }
    age(now) { return now - this.ts; }
    set(sp, now) { this.sp = sp; this.ts = now; this.priorityDisabled = false; }
    get(now) {
      const age = now - this.ts;
      if (age > this.shutdownMs) return nullSetpoint();
      if (age > this.stabilizeMs) {
        this.priorityDisabled = true;
        const sp = copySetpoint(this.sp);
        sp.mode.x = sp.mode.y = "disable";
        sp.mode.roll = sp.mode.pitch = "abs";
        sp.mode.yaw = "velocity";
        sp.attitude.roll = sp.attitude.pitch = 0.0;
        sp.attitudeRate.yaw = 0.0;
        return sp;                                                // "Keep Z as it is"
      }
      return this.sp;
    }
  }

  // ------------------------------------------------------------------ firmware: PID (pid.py, attitude_pid_controller.py, controller_pid.py)
  function pidNew(kp, ki, kd, dt, iLimit) {
    return { desired: 0.0, error: 0.0, prevError: 0.0, integ: 0.0, deriv: 0.0, kp, ki, kd, iLimit, outputLimit: 0.0, dt };
  }
  function pidUpdate(p, measured, updateError) {
    let output = 0.0;
    if (updateError) p.error = p.desired - measured;
    const outP = p.kp * p.error;
    output += outP;
    p.deriv = (p.error - p.prevError) / p.dt;                    // D filter disabled for this target (LPF_ENABLE 0)
    if (Number.isNaN(p.deriv)) p.deriv = 0.0;
    output += p.kd * p.deriv;
    p.integ += p.error * p.dt;
    if (p.iLimit !== 0) p.integ = clamp(p.integ, -p.iLimit, p.iLimit);
    output += p.ki * p.integ;
    if (p.outputLimit !== 0) output = clamp(output, -p.outputLimit, p.outputLimit);
    p.prevError = p.error;
    return output;
  }
  const pidReset = (p) => { p.error = 0.0; p.prevError = 0.0; p.integ = 0.0; p.deriv = 0.0; };
  const sat16 = (x) => (x > 32767 ? 32767 : x < -32767 ? -32767 : trunc(x));
  const capAngle = (a) => { while (a > 180.0) a -= 360.0; while (a < -180.0) a += 360.0; return a; };

  class ControllerPid {
    constructor(d) {
      if (d.ATTITUDE_RATE_LPF_ENABLE || d.ATTITUDE_LPF_ENABLE) throw new Error("D-term LPF enabled: not translated");
      this.mainRate = d.RATE_MAIN_LOOP;
      this.attRate = d.ATTITUDE_RATE;
      this.dt = 1.0 / this.attRate;
      const mk = (ax, loop) => pidNew(d[`PID_${ax}${loop}_KP`], d[`PID_${ax}${loop}_KI`], d[`PID_${ax}${loop}_KD`], this.dt, d[`PID_${ax}${loop}_INTEGRATION_LIMIT`]);
      this.rollRate = mk("ROLL", "_RATE"); this.pitchRate = mk("PITCH", "_RATE"); this.yawRate = mk("YAW", "_RATE");
      this.roll = mk("ROLL", ""); this.pitch = mk("PITCH", ""); this.yaw = mk("YAW", "");
      this.out = [0, 0, 0];
      this.desired = { roll: 0, pitch: 0, yaw: 0 };
      this.rateDesired = { roll: 0, pitch: 0, yaw: 0 };
      this.actuatorThrust = 0.0;
    }
    resetAll() { for (const p of [this.roll, this.pitch, this.yaw, this.rollRate, this.pitchRate, this.yawRate]) pidReset(p); }
    step(control, sp, sd, att, tick) {
      const doIt = tick % (this.mainRate / this.attRate) === 0;
      if (doIt) {
        if (sp.mode.yaw === "velocity") this.desired.yaw += sp.attitudeRate.yaw * this.dt;
        else this.desired.yaw = sp.attitude.yaw;
        this.desired.yaw = capAngle(this.desired.yaw);
      }
      if (doIt) {
        if (sp.mode.z === "disable") this.actuatorThrust = sp.thrust;
        if (sp.mode.x === "disable" || sp.mode.y === "disable") { this.desired.roll = sp.attitude.roll; this.desired.pitch = sp.attitude.pitch; }
        // correctAttitudePID
        this.roll.desired = this.desired.roll;
        const rr = pidUpdate(this.roll, att.roll, true);
        this.pitch.desired = this.desired.pitch;
        const pr = pidUpdate(this.pitch, att.pitch, true);
        let yawErr = this.desired.yaw - att.yaw;
        if (yawErr > 180.0) yawErr -= 360.0; else if (yawErr < -180.0) yawErr += 360.0;
        this.yaw.error = yawErr;
        const yr = pidUpdate(this.yaw, att.yaw, false);
        this.rateDesired = { roll: rr, pitch: pr, yaw: yr };
        if (sp.mode.roll === "velocity") { this.rateDesired.roll = sp.attitudeRate.roll; pidReset(this.roll); }
        if (sp.mode.pitch === "velocity") { this.rateDesired.pitch = sp.attitudeRate.pitch; pidReset(this.pitch); }
        // correctRatePID with (gyro.x, -gyro.y, gyro.z)
        this.rollRate.desired = this.rateDesired.roll;
        this.out[0] = sat16(pidUpdate(this.rollRate, sd.gyro[0], true));
        this.pitchRate.desired = this.rateDesired.pitch;
        this.out[1] = sat16(pidUpdate(this.pitchRate, -sd.gyro[1], true));
        this.yawRate.desired = this.rateDesired.yaw;
        this.out[2] = sat16(pidUpdate(this.yawRate, sd.gyro[2], true));
        control.roll = this.out[0]; control.pitch = this.out[1]; control.yaw = -this.out[2];
      }
      control.thrust = this.actuatorThrust;                       // no tilt compensation
      if (control.thrust === 0) {
        control.thrust = 0;
        control.roll = control.pitch = control.yaw = 0;
        this.resetAll();
        this.desired.yaw = att.yaw;                               // "Reset the calculated YAW angle for rate control"
      }
    }
  }

  // ------------------------------------------------------------------ firmware: mixer, PWM, battery read
  const limitU16 = (x) => { const v = trunc(x); return v < 0 ? 0 : v > 65535 ? 65535 : v; };
  function powerDistribution(c) {                                 // power_distribution_stock.c, QUAD_FORMATION_X
    const r = trunc(c.roll / 2.0), p = trunc(c.pitch / 2.0), t = c.thrust, y = c.yaw;
    return [limitU16(t - r + p + y), limitU16(t - r - p - y), limitU16(t + r - p + y), limitU16(t + r + p - y)].map((v) => Math.max(v, 0));
  }
  function ratioToDuty(ithrust, vBat, batComp) {                  // motors.c motorsSetRatio, 8-bit LEDC
    let ratio = trunc(ithrust);
    if (batComp) {
      const g = (ithrust / 65536.0) * 40.0, volts = -0.0006239 * g * g + 0.088 * g;
      if (vBat <= 0.1) return 0.0;
      ratio = trunc(Math.min(volts / vBat, 1.0) * 65535);
    }
    return ((ratio >> 8) & 255) / 256;
  }
  class PowerMonitor {                                            // pm_esplane.c: one ADC read every 100 ms, held
    constructor() { this.count = 0; this.voltage = 0.0; this.sampled = false; }
    feed(v) {
      if (!this.sampled || this.count >= 100) { this.voltage = v; this.sampled = true; this.count = 0; }
      this.count++;
      return this.voltage;
    }
  }

  // ------------------------------------------------------------------ firmware: stabilizer loop (stabilizer.py)
  class Firmware {
    constructor(data, { remap, batComp = false }) {
      const d = data.defines;
      this.batComp = batComp;
      this.sensors = new SensorsProcessor(d, remap);
      this.fusion = new Sensfusion6(d);
      this.attDiv = d.RATE_MAIN_LOOP / d.ATTITUDE_UPDATE_RATE;
      this.attDt = 1.0 / d.ATTITUDE_UPDATE_RATE;
      this.commander = new CommanderRpyt(d);
      this.cmdStore = new Commander(data.wdt_ms);
      this.ms = 0;
      this.controller = new ControllerPid(d);
      this.pm = new PowerMonitor();
      this.att = { roll: 0, pitch: 0, yaw: 0 };
      this.control = { roll: 0, pitch: 0, yaw: 0, thrust: 0.0 };
      this.tickCount = 1;
      this.calibrated = false;
    }
    tick(gRaw, aRaw, vBat, cmd, inject = [0, 0, 0]) {
      this.ms++;
      if (cmd) this.cmdStore.set(this.commander.decode(cmd[0], cmd[1], cmd[2], trunc(cmd[3]), this.cmdStore.priorityDisabled), this.ms);
      const vFw = this.pm.feed(vBat);
      const sd = this.sensors.feed(gRaw, aRaw);
      if (!sd) return { duty: [0, 0, 0, 0], ratio: [0, 0, 0, 0], control: { roll: 0, pitch: 0, yaw: 0, thrust: 0 }, applied: [0, 0, 0], att: { roll: 0, pitch: 0, yaw: 0 }, vFw, setpoint: null };
      this.calibrated = true;
      const tick = this.tickCount;
      if (tick % this.attDiv === 0) {                             // estimator_complementary.c at 250 Hz
        this.fusion.updateQ(sd.gyro[0], sd.gyro[1], sd.gyro[2], sd.acc[0], sd.acc[1], sd.acc[2], this.attDt);
        const [r, p, y] = eulerFromQuat(this.fusion.q);
        this.att = { roll: r, pitch: p, yaw: y };
      }
      const sp = this.cmdStore.get(this.ms);
      this.controller.step(this.control, sp, sd, this.att, tick);
      const c = this.control;
      const applied = c.thrust > 0 ? [c.roll + inject[0], c.pitch + inject[1], c.yaw + inject[2]] : [c.roll, c.pitch, c.yaw];
      const ratio = powerDistribution({ roll: applied[0], pitch: applied[1], yaw: applied[2], thrust: c.thrust });
      const duty = ratio.map((r) => ratioToDuty(r, vFw, this.batComp));
      this.tickCount++;
      return { duty, ratio, control: { ...c }, applied, att: { ...this.att }, vFw, setpoint: sp };
    }
  }

  // ------------------------------------------------------------------ trim and thrust margin (trim.py, checks.py)
  const DUTY_MAX_FW = ratioToDuty(60000, 4.0, false);
  function hoverTrim(pc, vOcv) {
    const arm = pc.layout.pos_body_m.map((p) => [p[0] - pc.mp.com_m[0], p[1] - pc.mp.com_m[1], p[2] - pc.mp.com_m[2]]);
    const spin = pc.layout.spin, ms = pc.motors;
    const A = [[1, 1, 1, 1], arm.map((a) => a[1]), arm.map((a) => -a[0]), ms.map((m, k) => (spin[k] * m.kq) / m.kt)];
    let s = 0;
    for (let k = 0; k < 4; k++) s += spin[k] * ms[k].ke * ms[k].i0;
    const T = solve(A, [pc.mp.mass_kg * G, 0.0, 0.0, -s]);
    let feasible = T.every((v) => v > 0);
    const omega = T.map((v, k) => Math.sqrt(Math.max(v, 0.0) / ms[k].kt));
    const vMot = omega.map((w, k) => voltageForOmega(w, ms[k]));
    const cur = omega.map((w, k) => motorCurrent(w, vMot[k], ms[k]));
    const r = pc.battery.r_int + pc.battery.r_path;
    let vBus = vOcv;
    for (let it = 0; it < 50; it++) {
      const duty = vMot.map((v) => Math.min(v / vBus, 1.0));
      let dc = 0;
      for (let k = 0; k < 4; k++) dc += duty[k] * cur[k];
      vBus = Math.max(1e-6, vOcv - (dc + pc.i_elec) * r);
    }
    const duty = vMot.map((v) => v / vBus);
    feasible = feasible && duty.every((d) => d <= DUTY_MAX_FW);
    let iTot = 0;
    for (let k = 0; k < 4; k++) iTot += duty[k] * cur[k];
    return { thrust: T, omega, duty, current: cur, iTotal: iTot, vBus, feasible };
  }
  function maxThrust(pc, vOcv) {
    const r = pc.battery.r_int + pc.battery.r_path;
    let vBus = vOcv;
    for (let it = 0; it < 50; it++) {
      let iTot = 0;
      for (const p of pc.motors) iTot += steadyState(vBus, p)[2];
      vBus = 0.5 * vBus + 0.5 * Math.max(0.0, vOcv - (iTot + pc.i_elec) * r);
    }
    let T = 0;
    for (const p of pc.motors) T += steadyState(vBus, p)[1];
    return [T, vBus];
  }
  function hoverThrustRaw(trim, batComp) {
    const mean = (a) => (a[0] + a[1] + a[2] + a[3]) / 4;
    if (batComp) {
      const targetV = mean(trim.duty) * trim.vBus, a = -0.0006239, b = 0.088, c = -targetV, disc = b * b - 4 * a * c;
      const tg = disc >= 0 ? (-b + Math.sqrt(disc)) / (2 * a) : 40.0;
      return trunc(Math.min(60000, Math.max(1000, (tg / 40.0) * 65536)));
    }
    return trunc(Math.min(60000, Math.max(1000, mean(trim.duty) * 65536)));
  }

  /** AltHelper: a pilot's thumb that holds altitude. A training aid of the simulator, NOT part of the firmware. */
  class AltHelper {
    constructor(hover, kp = 20000.0, kd = 8000.0) { this.hover = hover; this.kp = kp; this.kd = kd; }
    thrust(zRef, z, vz) { return trunc(Math.min(60000.0, Math.max(1000.0, this.hover + this.kp * (zRef - z) - this.kd * vz))); }
  }

  // ------------------------------------------------------------------ session (simulate.py SimSession)
  function buildPlantConfig(data, cfg) {
    const P = paramValues(data, cfg.params || {});
    const mp = massProps(data, P, cfg.withCamera !== false);
    const propD = data.prop_d_m, ms = cfg.motorScale || [1, 1, 1, 1];
    return {
      P, mp, propD,
      motors: [0, 1, 2, 3].map((i) => motorParams(P, propD, (cfg.thrustScale || 1) * ms[i], cfg.jScale || 1)),
      layout: data.layout, battery: battery(P, cfg.vOcv === undefined ? 3.8 : cfg.vOcv),
      aero: { k_rotor_drag: P.k_rotor_drag, cda_xy: P.cda_xy, cda_z: P.cda_z, rho: P.rho },
      wind: wind(), z_min_m: data.z_min_m, prop_r_m: propD / 2.0, i_elec: P.i_elec,
    };
  }

  /** Thrust-to-weight at 3.7 V with every motor at 100 % (with battery sag), and the scale that brings it to 2.0. */
  function thrustMargin(data, cfg) {
    const pc = buildPlantConfig(data, { ...cfg, thrustScale: 1 });
    const tw = maxThrust(pc, 3.7)[0] / (pc.mp.mass_kg * G);
    return { tw, scale: tw >= 2.0 ? 1.0 : 2.0 / tw };
  }

  class SimSession {
    /** cfg: { params, withCamera, vOcv (3.8 or null), startSoc, motorScale, thrustScale, jScale, remap, batComp,
     *        noise, seed, biasG }. startInAir/altRef/windCfg/prerollPacket as in Python. */
    constructor(data, cfg = {}, { startInAir = true, altRef = 0.5, windCfg = null, prerollPacket = true } = {}) {
      this.data = data;
      this.cfg = cfg;
      const pc = buildPlantConfig(data, cfg);
      if (windCfg) pc.wind = wind(windCfg);
      this.P = pc.P;
      this.plant = new Plant(pc);
      this.fw = new Firmware(data, { remap: cfg.remap || data.imu.remap_pcb, batComp: !!cfg.batComp });
      const P = pc.P, u3 = data.imu;
      this.imu = new Mpu6050(u3.axes_body, u3.pos_body_m, P, cfg.noise !== false, cfg.seed || 0, cfg.biasG || null);
      const vOcv = pc.battery.fixedOcv !== null ? pc.battery.fixedOcv : pc.battery.ocv(cfg.startSoc ?? 1.0);
      this.trim = hoverTrim(pc, vOcv);
      this.com = this.plant.com;
      this.motors0 = [...this.plant.motors];
      const soc0 = cfg.startSoc ?? 1.0;
      this.x = startInAir ? this.plant.initialState([0, 0, altRef], soc0, this.trim.omega)
        : this.plant.initialState([0, 0, this.plant.restHeight()], soc0);
      const vIdle = pc.battery.terminal(soc0, pc.i_elec);
      const still = { thrust: [0, 0, 0, 0], current: [0, 0, 0, 0], vBus: vIdle, acc: [0, 0, 0], omegaDot: [0, 0, 0], onGround: false, iBatt: 0 };
      const packet = prerollPacket ? [0.0, 0.0, 0.0, 0] : null;
      for (let k = 0; k < Math.round(PREROLL_S / DT); k++) {
        const [g, a] = this.imu.sample(this.x, still, this.com);
        this.fw.tick(g, a, vIdle, packet);
      }
      if (!this.fw.calibrated) throw new Error("firmware not calibrated after the 1.5 s preroll");
      this.info = { thrust: [0, 0, 0, 0], current: [0, 0, 0, 0], vBus: startInAir ? this.trim.vBus : vIdle, acc: [0, 0, 0], omegaDot: [0, 0, 0], onGround: false, iBatt: 0 };
      this.k = 0;
    }
    get t() { return this.k * DT; }
    hoverThrustRaw() { return hoverThrustRaw(this.trim, this.fw.batComp); }
    applyImpulse(dDps) { this.x = this.plant.applyImpulse(this.x, dDps); }
    setMotorScale(i, s) { this.plant.motors[i] = { ...this.motors0[i], kt: this.motors0[i].kt * s }; }
    step(cmd, inject = [0, 0, 0]) {
      const t = this.k * DT;
      const [g, a] = this.imu.sample(this.x, this.info, this.com);
      const out = this.fw.tick(g, a, this.info.vBus, cmd ? [cmd[0], cmd[1], cmd[2], trunc(cmd[3])] : null, inject);
      [this.x, this.info] = this.plant.step(t, this.x, out.duty, DT);
      this.k++;
      const x = this.x, info = this.info;
      return {
        t, pos: x.slice(0, 3), vel: x.slice(3, 6), quat: x.slice(6, 10), eulerTrue: eulerFromQuat(x.slice(6, 10)),
        eulerEst: [out.att.roll, out.att.pitch, out.att.yaw], omegaDps: x.slice(10, 13).map((v) => v * RAD2DEG),
        motorOmega: x.slice(13, 17), thrust: info.thrust, current: info.current, duty: out.duty, vBus: info.vBus,
        vBatFw: out.vFw, iBatt: info.iBatt, control: [out.control.roll, out.control.pitch, out.control.yaw],
        setpointThrust: out.setpoint ? out.setpoint.thrust : 0.0, wind: this.plant.cfg.wind.velocity(t),
      };
    }
  }

  // ------------------------------------------------------------------ practice room (live/dunia.py)
  function gateSegments(g) {
    const [cx, cy, cz] = g.pusat, u = g.lebar / 2 + g.r_tiang, top = cz + g.tinggi / 2 + g.r_tiang, bot = cz - g.tinggi / 2 - g.r_tiang;
    const P = (s, z) => (g.arah === "x" ? [cx, cy + s, z] : [cx + s, cy, z]);
    return [[P(-u, 0.0), P(-u, top)], [P(u, 0.0), P(u, top)], [P(-u, top), P(u, top)], [P(-u, bot), P(u, bot)]];
  }
  function segDist(p, a, b) {
    const d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]], L2 = d[0] * d[0] + d[1] * d[1] + d[2] * d[2];
    const t = L2 === 0 ? 0 : clamp(((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1] + (p[2] - a[2]) * d[2]) / L2, 0, 1);
    return Math.hypot(p[0] - (a[0] + t * d[0]), p[1] - (a[1] + t * d[1]), p[2] - (a[2] + t * d[2]));
  }
  function collision(room, pos) {
    const [L, W, H] = room.ukuran, R = room.r_drone;
    if (Math.abs(pos[0]) + R > L / 2 || Math.abs(pos[1]) + R > W / 2) return "wall";
    if (pos[2] + R > H) return "ceiling";
    for (const g of room.gerbang) for (const [a, b] of gateSegments(g)) if (segDist(pos, a, b) < R + g.r_tiang) return "gate";
    return null;
  }
  function gatePassed(room, p0, p1) {
    for (let i = 0; i < room.gerbang.length; i++) {
      const g = room.gerbang[i], n = g.arah === "x" ? 0 : 1, lat = g.arah === "x" ? 1 : 0, c = g.pusat[n];
      const d0 = p0[n] - c, d1 = p1[n] - c;
      if (d0 === d1 || d0 * d1 > 0) continue;
      const f = d0 / (d0 - d1), p = [0, 1, 2].map((k) => p0[k] + f * (p1[k] - p0[k]));
      if (Math.abs(p[lat] - g.pusat[lat]) <= g.lebar / 2 - room.r_drone && Math.abs(p[2] - g.pusat[2]) <= g.tinggi / 2 - room.r_drone) return i;
    }
    return null;
  }

  // ------------------------------------------------------------------ live session (live/sesi.py, live/kendali.py)
  const STICK_LIMITS = { maxAngle: 30.0, maxYaw: 200.0, maxThrust: 60000 };
  const PACKET_MIN_S = 0.02, Z_REF_MAX = 2.5;
  const HIT = { wall: "hit a wall", ceiling: "hit the ceiling", gate: "hit a gate" };

  /** Sticks (-1..1, throttle 0..1) -> app packet (roll, pitch, yaw rate, thrust). Pitch forward is negative:
   *  firmware pitch + is nose up. Same mapping and signs as live/kendali.py, proven there by simulation. */
  function sticksToCmd(s, b = STICK_LIMITS) {
    const r = clamp(s.roll, -1, 1), p = clamp(s.pitch, -1, 1), y = clamp(s.yaw, -1, 1), th = clamp(s.throttle, 0, 1);
    return [r * b.maxAngle, -p * b.maxAngle, y * b.maxYaw, roundHalfEven(th * b.maxThrust)];
  }

  const DEFAULT_SETTINGS = { motors: "tw2", altAssist: false, batComp: false, battery: "fixed", remap: "pcb", weakMotor: null,
    wind: [0, 0], turbulence: 0, withCamera: true, noise: true, seed: 0, params: {} };

  class LiveSim {
    constructor(data, settings = {}) {
      this.data = data;
      this.room = data.room;
      this.settings = { ...DEFAULT_SETTINGS, ...settings };
      this.messages = [];
      this.reset();
    }
    say(text) { this.messages.push({ text, t: this.sesi ? this.sesi.t : 0 }); if (this.messages.length > 20) this.messages.shift(); }
    simConfig() {
      const s = this.settings, base = { params: s.params, withCamera: s.withCamera };
      this.margin = thrustMargin(this.data, base);
      return { ...base, vOcv: s.battery === "fixed" ? 3.8 : null, startSoc: 1.0, noise: s.noise, seed: s.seed,
        thrustScale: s.motors === "tw2" ? this.margin.scale : 1.0,
        remap: s.remap === "pcb" ? this.data.imu.remap_pcb : this.data.imu.remap_stock, batComp: s.batComp };
    }
    windCfg() { return { constant: [this.settings.wind[0], this.settings.wind[1], 0], turbSigma: this.settings.turbulence, seed: 1 }; }
    reset() {
      // No packets during the preroll: the firmware has just booted, thrust stays locked until throttle 0.
      this.sesi = new SimSession(this.data, this.simConfig(), { startInAir: false, windCfg: this.windCfg(), prerollPacket: false });
      this.crashed = false;
      this.crashReason = "";
      this.score = 0;
      this.tPacket = -Infinity;
      this.rest = 0;
      this.lockNotified = false;
      this.stick = { roll: 0, pitch: 0, yaw: 0, throttle: 0 };
      this.fresh = false;
      for (let i = 0; i < 4; i++) this.sesi.setMotorScale(i, this.settings.weakMotor === i ? 0.9 : 1.0);
      this.alt = new AltHelper(this.sesi.hoverThrustRaw());
      this.st = this.sesi.step(null);
      this.posOld = this.st.pos;
    }
    /** New stick values from the active input device (the page calls this at 50 Hz while a device is active). */
    input(stick) { this.stick = { ...stick }; this.fresh = true; }
    set(changes) {
      const resetKeys = ["motors", "battery", "remap", "withCamera", "params", "noise"];
      Object.assign(this.settings, changes);
      if (Object.keys(changes).some((k) => resetKeys.includes(k))) { this.reset(); return true; }
      if ("weakMotor" in changes) for (let i = 0; i < 4; i++) this.sesi.setMotorScale(i, this.settings.weakMotor === i ? 0.9 : 1.0);
      if ("wind" in changes || "turbulence" in changes) {
        const old = this.sesi.plant.cfg.wind;
        this.sesi.plant.cfg.wind = wind({ ...this.windCfg(), gusts: old.gusts });
      }
      if ("batComp" in changes) {
        this.sesi.fw.batComp = !!changes.batComp;
        this.alt = new AltHelper(this.sesi.hoverThrustRaw());
      }
      return false;
    }
    gust(dirDeg, speed = 3.0, duration = 0.5) {
      const a = dirDeg * DEG2RAD;
      this.sesi.plant.cfg.wind.gusts.push({ t0: this.sesi.t, duration, amplitude: [speed * Math.cos(a), speed * Math.sin(a), 0] });
      this.say(`gust ${speed} m/s for ${duration} s, toward ${dirDeg}°`);
    }
    impulse(axis, dps = 500.0) {
      this.sesi.applyImpulse(axis === "roll" ? [dps, 0, 0] : [0, dps, 0]);
      this.say(`${axis} impulse: +${dps} °/s angular rate`);
    }
    packet() {
      const s = this.sesi;
      if (this.crashed) return [0.0, 0.0, 0.0, 0];
      if (!this.fresh || s.t - this.tPacket < PACKET_MIN_S - 1e-9) return null;
      let [roll, pitch, yaw, thr] = sticksToCmd(this.stick);
      if (this.settings.altAssist) thr = this.stick.throttle > 0.02 ? this.alt.thrust(this.stick.throttle * Z_REF_MAX, s.x[2], s.x[5]) : 0;
      this.fresh = false;
      this.tPacket = s.t;
      return [roll, pitch, yaw, thr];
    }
    tick() {
      const cmd = this.packet(), st = this.sesi.step(cmd);
      if (!this.sesi.x.every(Number.isFinite)) { this.say("non-finite state (simulation diverged), session reset"); this.reset(); return; }
      if (this.crashed) this.keepInRoom();
      this.st = st;
      if (cmd && cmd[3] > 0 && !this.crashed && this.sesi.fw.commander.thrustLocked) {
        if (!this.lockNotified) { this.say("thrust locked, lower throttle to 0 first"); this.lockNotified = true; }
      } else if (cmd && cmd[3] === 0) this.lockNotified = false;
      if (!this.crashed) {
        let why = collision(this.room, st.pos);
        if (!why && (Math.abs(st.eulerTrue[0]) > 120 || Math.abs(st.eulerTrue[1]) > 120))
          why = `flipped (roll ${st.eulerTrue[0].toFixed(0)}°, pitch ${st.eulerTrue[1].toFixed(0)}°)`;
        if (why) {
          this.crashed = true;
          this.crashReason = HIT[why] || why;
          if (HIT[why]) this.stopAtContact();
          this.say(`crashed: ${this.crashReason}. Press R to reset`);
        } else {
          const g = gatePassed(this.room, this.posOld, st.pos);
          if (g !== null) { this.score++; this.say(`passed gate ${g + 1} (score ${this.score})`); }
        }
      }
      this.posOld = st.pos;
    }
    /** Walls, ceiling, gates: the drone stops at the contact point with the props stopped, then falls. */
    stopAtContact() {
      const x = this.sesi.x;
      for (let i = 3; i < 6; i++) x[i] = 0.0;
      for (let i = 10; i < 17; i++) x[i] = 0.0;
      this.keepInRoom();
    }
    keepInRoom() {
      const x = this.sesi.x, [L, W, H] = this.room.ukuran, m = this.room.r_drone + 1e-3;
      for (const [i, half] of [[0, L / 2], [1, W / 2]])
        if (Math.abs(x[i]) > half - m) { x[i] = Math.sign(x[i]) * (half - m); if (x[3 + i] * x[i] > 0) x[3 + i] = 0.0; }
      if (x[2] > H - m) { x[2] = H - m; x[5] = Math.min(0.0, x[5]); }
    }
    /** Advance dtSim of simulated time within budgetMs of wall time; returns sim seconds actually done. */
    advance(dtSim, budgetMs = Infinity, onTick = null) {
      this.rest += dtSim;
      const n = Math.floor(this.rest / DT + 1e-9), t0 = typeof performance !== "undefined" ? performance.now() : Date.now();
      let done = 0;
      for (; done < n; done++) {
        if ((done & 15) === 0 && done > 0 && (typeof performance !== "undefined" ? performance.now() : Date.now()) - t0 > budgetMs) break;
        this.tick();
        if (onTick) onTick(this);
      }
      this.rest = done < n ? 0 : this.rest - n * DT;
      return done * DT;
    }
    watchdog() {
      const c = this.sesi.fw.cmdStore, age = c.age(this.sesi.fw.ms);
      return age > c.shutdownMs ? "off" : age > c.stabilizeMs ? "leveling" : "normal";
    }
    /** Everything the page plots, draws, logs or shows. Angles in degrees (sensfusion6 convention). */
    outputs() {
      const st = this.st, m = this.sesi.plant.m, T = st.thrust[0] + st.thrust[1] + st.thrust[2] + st.thrust[3];
      return {
        t: st.t, x: st.pos[0], y: st.pos[1], z: st.pos[2], vz: st.vel[2],
        roll: st.eulerTrue[0], pitch: st.eulerTrue[1], yaw: st.eulerTrue[2],
        roll_est: st.eulerEst[0], pitch_est: st.eulerEst[1], yaw_est: st.eulerEst[2],
        d1: st.duty[0], d2: st.duty[1], d3: st.duty[2], d4: st.duty[3],
        v_bus: st.vBus, v_fw: st.vBatFw, i_batt: st.iBatt, tw: T / (m * G), duty_margin: DUTY_MAX_FW - Math.max(...st.duty),
      };
    }
  }

  return {
    DT, G, PREROLL_S, DUTY_MAX_FW, roundHalfEven, rng, paramValues, massProps, motorParams, steadyState, voltageForOmega,
    battery, wind, quatToRot, Plant, Lpf2p, Mpu6050, SensorsProcessor, Sensfusion6, eulerFromQuat, CommanderRpyt,
    Commander, ControllerPid, powerDistribution, ratioToDuty, Firmware, hoverTrim, maxThrust, thrustMargin,
    hoverThrustRaw, AltHelper, SimSession, collision, gatePassed, sticksToCmd, LiveSim, DEFAULT_SETTINGS,
  };
});

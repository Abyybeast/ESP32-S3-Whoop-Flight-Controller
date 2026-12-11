/* sim-core.js: fixed-step RK4, a discrete controller at its own rate (zero-order hold), seeded noise, sensor
 * quantization, real-time pacing, MATLAB-style tick spacing and stepinfo. No DOM here.
 * UMD: window.SimCore in a page, module.exports in Node (headless checks use the exact same code). */
(function (root, factory) {
  const api = factory();
  if (typeof module === "object" && module.exports) module.exports = api;
  else root.SimCore = api;
})(typeof self !== "undefined" ? self : this, function () {
  "use strict";
  const now = () => (typeof performance !== "undefined" ? performance.now() : Date.now());
  const clamp = (v, lo, hi) => (v < lo ? lo : v > hi ? hi : v);
  const DEG = Math.PI / 180;

  /** One classic RK4 step of dx/dt = f(t, x). x is a plain array; returns a new array. */
  function rk4(f, t, x, h) {
    const n = x.length, xa = new Array(n), out = new Array(n);
    const k1 = f(t, x);
    for (let i = 0; i < n; i++) xa[i] = x[i] + 0.5 * h * k1[i];
    const k2 = f(t + 0.5 * h, xa);
    for (let i = 0; i < n; i++) xa[i] = x[i] + 0.5 * h * k2[i];
    const k3 = f(t + 0.5 * h, xa);
    for (let i = 0; i < n; i++) xa[i] = x[i] + h * k3[i];
    const k4 = f(t + h, xa);
    for (let i = 0; i < n; i++) out[i] = x[i] + (h / 6) * (k1[i] + 2 * k2[i] + 2 * k3[i] + k4[i]);
    return out;
  }

  /** Seeded PRNG (mulberry32): u() uniform [0,1), n() standard normal. Same seed, same noise, same run. */
  function rng(seed = 1) {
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

  /** Ideal quantizer (ADC code width, encoder count): q * round(v / q). */
  const quantize = (v, q) => (q > 0 ? q * Math.round(v / q) : v);

  /** MATLAB-like "nice" ticks: step 1/2/5 x 10^k, about n of them inside [min, max]. */
  function niceTicks(min, max, n = 5) {
    let lo = min, hi = max;
    if (!(hi - lo > 0)) { const r = Math.abs(hi) || 1; lo = hi - r / 2; hi = hi + r / 2; }
    const raw = (hi - lo) / n, mag = Math.pow(10, Math.floor(Math.log10(raw))), nr = raw / mag;
    const step = (nr < 1.5 ? 1 : nr < 3 ? 2 : nr < 7 ? 5 : 10) * mag;
    const dec = Math.max(0, -Math.floor(Math.log10(step)) + 1);
    const ticks = [];
    for (let k = Math.ceil(lo / step - 1e-9); k <= Math.floor(hi / step + 1e-9); k++) ticks.push(Number((k * step).toFixed(dec)) + 0);
    return { step, ticks };
  }

  /** Parameter value in SI: the UI shows `value` in display units, `scale` converts (mH -> H is 1e-3). */
  const si = (q, v = q.value) => v * (q.scale || 1);

  /** One simulation of a MODEL (contract: see assets/examples/*.js and references/architecture.md). */
  function createSim(model, opts = {}) {
    const p = {}, inp = {};
    for (const q of model.params) p[q.id] = si(q);
    for (const c of model.inputs || []) if (c.type !== "button") inp[c.id] = c.value;
    const h = model.dt, rate = model.controller.rate, perCtrl = Math.round(1 / (rate * h));
    if (perCtrl < 1 || Math.abs(perCtrl * h * rate - 1) > 0.01)
      throw new Error(`controller period 1/${rate} s must be a whole number of integration steps (dt = ${h} s)`);
    const s = { t: 0, k: 0, x: null, u: null, meas: null, mem: null, dist: {}, rand: null };
    const f = (t, x) => model.deriv(t, x, s.u, p, s.dist);
    const onSample = opts.onSample, sampleEvery = Math.max(1, Math.round((opts.sampleDt || 0.01) / h));
    let rest = 0;

    function control() {
      s.meas = model.sense(s.t, s.x, p, s.rand);
      s.u = model.controller.step(s.meas, inp, p, s.mem, perCtrl * h);
    }

    function reset() {
      s.t = 0; s.k = 0; rest = 0; s.dist = {};
      s.rand = rng(opts.seed === undefined ? 1 : opts.seed);
      s.x = model.init(p);
      s.mem = model.controller.init ? model.controller.init(p) : {};
      control();
      if (onSample) onSample(s.t, outputs());
    }

    function tick() {
      if (s.k % perCtrl === 0 && s.k > 0) control();         // sample sensors, update the held output
      s.x = rk4(f, s.t, s.x, h);
      s.k++;
      s.t = s.k * h;                                           // no accumulated rounding in t
      for (let i = 0; i < s.x.length; i++)
        if (!Number.isFinite(s.x[i])) throw new Error(`state ${i} became non-finite at t = ${s.t.toFixed(4)} s`);
      if (onSample && s.k % sampleEvery === 0) onSample(s.t, outputs());   // fixed sim-time spacing for logs and plots
    }

    /** Advance by dtSim seconds of simulated time, but spend at most budgetMs of wall time. Work that does not fit
     *  is dropped, so a slow machine slows the simulation down instead of skipping steps. Returns sim seconds done. */
    function advance(dtSim, budgetMs = Infinity) {
      rest += dtSim;
      const n = Math.floor(rest / h + 1e-9), t0 = now();
      let done = 0;
      for (; done < n; done++) {
        if ((done & 31) === 0 && done > 0 && now() - t0 > budgetMs) break;
        tick();
      }
      rest = done < n ? 0 : rest - n * h;
      return done * h;
    }

    const outputs = () => model.outputs(s.t, s.x, s.u, p, s.meas, inp, s.mem);

    /** Headless run: T seconds, one outputs() sample every dtSample. */
    function run(T, dtSample = 0.001) {
      const out = [{ t: s.t, ...outputs() }], every = Math.max(1, Math.round(dtSample / h)), n = Math.round(T / h);
      for (let k = 1; k <= n; k++) { tick(); if (k % every === 0) out.push({ t: s.t, ...outputs() }); }
      return out;
    }

    function setParam(id, displayValue) {
      const q = model.params.find((r) => r.id === id);
      if (!q) throw new Error(`unknown parameter: ${id}`);
      p[id] = si(q, displayValue);
      if (q.reset) reset();
    }

    reset();
    return {
      p, inp, state: s, reset, tick, advance, run, outputs, setParam,
      setDist: (k, v) => (s.dist[k] = v),
      apply: (fn) => { s.x = fn(s.x.slice(), p) || s.x; },   // instantaneous events (impulse, kick)
      get t() { return s.t; },
    };
  }

  /** MATLAB stepinfo for samples [{t, [key]}] after a step to `final` (defaults to the last sample) at time t0. */
  function stepInfo(samples, key, { t0 = 0, y0, final, settle = 0.02 } = {}) {
    const S = samples.filter((r) => r.t >= t0);
    const yi = y0 === undefined ? S[0][key] : y0, yf = final === undefined ? S[S.length - 1][key] : final;
    const span = yf - yi, dir = Math.sign(span) || 1;
    const at = (frac) => { const r = S.find((q) => dir * (q[key] - yi) >= dir * frac * span); return r ? r.t : NaN; };
    let peak = S[0];
    for (const r of S) if (dir * r[key] > dir * peak[key]) peak = r;
    let tSettle = S[0].t;
    for (const r of S) if (Math.abs(r[key] - yf) > settle * Math.abs(span)) tSettle = r.t;
    return {
      riseTime: at(0.9) - at(0.1),
      settlingTime: tSettle - t0,
      overshoot: span ? Math.max(0, (dir * (peak[key] - yf)) / Math.abs(span)) * 100 : 0,   // percent
      peak: peak[key], peakTime: peak.t - t0, final: yf,
    };
  }

  return { rk4, rng, quantize, niceTicks, clamp, createSim, stepInfo, si, DEG };
});

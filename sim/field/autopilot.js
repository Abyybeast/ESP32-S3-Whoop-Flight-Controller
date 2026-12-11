// Scripted pilot used only to record demo videos: it sends the same stick packets a person would (height hold on)
// and turns the nose toward the next waypoint so the FPV camera looks where the drone goes.
// Yaw stick > 0 turns right (clockwise); the attitude yaw angle is counter-clockwise, hence the minus sign. WPS: [x, y, z, hold s].
(function (root) {
  const WPS = [[0, 0, 1.0, 2.0], [0.9, 0, 1.0, 0], [2.3, 0, 1.0, 0.6], [2.3, 0.9, 0.8, 0], [0, 0.9, 0.8, 0], [0, 2.3, 0.8, 0.6],
    [-0.8, 2.3, 1.2, 0], [-0.8, -1.0, 1.2, 0], [-2.3, -1.0, 1.2, 0.8], [-2.3, -1.0, 0.0, 99]];
  const wrap = (a) => Math.atan2(Math.sin(a), Math.cos(a));
  function make() {
    let i = 0, held = 0, psiD = 0, zt = 0;
    return function step(o, vel, dt) {
      const w = WPS[i], dx = w[0] - o.x, dy = w[1] - o.y, d = Math.hypot(dx, dy), dz = Math.abs(w[2] - o.z);
      if (d < 0.18 && (dz < 0.15 || w[2] === 0)) { held += dt; if (held > w[3] && i < WPS.length - 1) { i++; held = 0; } }
      const psi = (o.yaw * Math.PI) / 180;
      if (d > 0.35) psiD = Math.atan2(dy, dx);
      const err = wrap(psiD - psi), facing = Math.cos(err);
      const vmax = 0.9 * Math.max(0.25, facing), k = 1.2, s = Math.min(vmax, k * d) / Math.max(d, 1e-6);
      const vx = dx * s, vy = dy * s, kv = 0.5, c = (v) => Math.max(-0.6, Math.min(0.6, v));
      const ax = kv * (vx - vel[0]), ay = kv * (vy - vel[1]);
      const fwd = Math.cos(psi) * ax + Math.sin(psi) * ay, left = -Math.sin(psi) * ax + Math.cos(psi) * ay;
      zt += Math.max(-0.4 * dt, Math.min(0.6 * dt, w[2] - zt));         // height target moves at most 0.6 m/s up, 0.4 m/s down
      const thr = w[2] === 0 && o.z < 0.06 && zt < 0.08 ? 0 : Math.max(zt, 0.03) / 2.5;
      return { roll: c(-left), pitch: c(fwd), yaw: Math.max(-0.7, Math.min(0.7, -1.4 * err)), throttle: thr, wp: i };
    };
  }
  const api = { WPS, make };
  if (typeof module === "object" && module.exports) module.exports = api; else root.Autopilot = api;
})(typeof self !== "undefined" ? self : this);

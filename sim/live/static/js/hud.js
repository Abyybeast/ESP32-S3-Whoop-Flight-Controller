/* Baris status di bawah figure: angka ringkas, status, pesan terakhir (5 s), catatan model di kanan. */
(function (root) {
  "use strict";
  const U = root.SimUtil;
  const DUTY_MAX = 234 / 256;
  const esc = (s) => String(s).replace(/[&<>"]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;" }[c]));
  const RINGKAS = [[/^Motors: placeholder scaled ×([\d.]+) \(T\/W 2\.0\)$/, "placeholder motors ×$1 (T/W 2.0)"],
    [/^Motors: raw placeholder.*$/, "raw placeholder motors"], [/^Altitude assist.*$/, "altitude assist (not firmware)"],
    [/^IMU axes: datasheet assumption$/, "IMU axes: datasheet assumption"], [/^IMU remap: stock.*$/, "stock IMU remap (wrong)"]];

  function ringkas(b) {
    for (const [re, ganti] of RINGKAS) if (re.test(b)) return b.replace(re, ganti);
    return b;
  }

  function buat(el, mesh) {
    const g = 9.81 * mesh.massa_kg;
    let pSesi = null, tampil = "", tTampil = 0;
    function update(s) {
      const T = s.thrust.reduce((a, b) => a + b, 0), dmax = Math.max(...s.duty);
      const p = s.pesan && s.pesan.length ? s.pesan[s.pesan.length - 1] : "";
      if (pSesi === null) pSesi = p;                         // pesan lama sebelum terhubung tidak ditampilkan
      else if (p !== pSesi) { pSesi = p; if (p) { tampil = p; tTampil = performance.now(); } }
      const adaPesan = tampil && performance.now() - tTampil < 5000;
      const wd = s.watchdog === "normal" ? "" : `<b class="warn">watchdog: ${s.watchdog === "mati" ? "motors off" : "leveling"}</b>`;
      el.innerHTML =
        `<span>t = ${s.t.toFixed(2)} s</span><span>z = ${s.pos[2].toFixed(2)} m</span>` +
        `<span>${s.v_bus.toFixed(2)} V</span><span>${s.i_batt.toFixed(2)} A</span>` +
        `<span>T/W = ${(T / g).toFixed(2)}</span><span>duty margin = ${(DUTY_MAX - dmax).toFixed(2)}</span>` +
        (s.skor ? `<span>gates ${s.skor}</span>` : "") +
        (s.jeda ? "<b>paused</b>" : s.kecepatan !== 1 ? `<span>${s.kecepatan}×</span>` : "") +
        (s.lambat < 0.98 ? `<b class="warn">real-time ×${s.lambat.toFixed(2)}</b>` : "") +
        (s.rekam ? '<b class="bad">● rec</b>' : "") + wd +
        (s.kalibrasi ? '<b class="warn">gyro calibration</b>' : "") +
        (s.jatuh ? `<b class="bad">${esc(U.teksJatuh(s.alasan_jatuh))}</b>` : "") +
        (adaPesan ? `<i>${esc(tampil)}</i>` : "") +
        `<small title="${esc(s.banner.join("\n"))}">${esc(s.banner.map(ringkas).join(" · "))}</small>`;
    }
    update.pesan = (teks) => { tampil = teks; tTampil = performance.now(); };
    return update;
  }

  root.SimHud = { buat };
})(typeof self !== "undefined" ? self : this);

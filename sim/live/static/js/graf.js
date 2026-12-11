/* Subplot gaya MATLAB (satu kanvas, 3 sumbu): sudut, ketinggian, duty motor. Jendela 10 s. */
(function (root) {
  "use strict";
  const U = root.SimUtil;
  const JENDELA = 10.0;
  const C = ["#0072BD", "#D95319", "#EDB120", "#7E2F8E"];     // ColorOrder MATLAB
  const FONT = "10px Helvetica, Arial, sans-serif";

  const SUMBU = [
    { judul: "Attitude (°)", min: [-5, 5], seri: [
      { f: (b) => b.r, w: C[0], nama: "roll" }, { f: (b) => b.p, w: C[1], nama: "pitch" },
      { f: (b) => b.re, w: C[0], putus: true, nama: "roll est" }, { f: (b) => b.pe, w: C[1], putus: true, nama: "pitch est" }] },
    { judul: "Altitude (m)", min: [0, 0.5], seri: [{ f: (b) => b.z, w: C[0], nama: "z" }] },
    { judul: "Duty", seri: [0, 1, 2, 3].map((i) => ({ f: (b) => b.d[i], w: C[i], nama: `M${i + 1}` })), batas: [0, 1] },
  ];

  function buat(kanvas) {
    const ctx = kanvas.getContext("2d");
    let buf = [];

    function push(s) {
      if (buf.length && s.t < buf[buf.length - 1].t) buf = [];
      buf.push({ t: s.t, r: s.rpy[0], re: s.rpy_est[0], p: s.rpy[1], pe: s.rpy_est[1], z: s.pos[2], d: s.duty.slice() });
      while (buf.length && buf[0].t < s.t - JENDELA) buf.shift();
      gambar();
    }

    function gambar() {
      const dpr = root.devicePixelRatio || 1, w = kanvas.clientWidth, h = kanvas.clientHeight;
      if (kanvas.width !== Math.round(w * dpr) || kanvas.height !== Math.round(h * dpr)) { kanvas.width = Math.round(w * dpr); kanvas.height = Math.round(h * dpr); }
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.fillStyle = "#ffffff";
      ctx.fillRect(0, 0, w, h);
      const t1 = buf.length ? buf[buf.length - 1].t : JENDELA, t0 = Math.max(0, t1 - JENDELA);
      const kiri = 44, kanan = 10, atas = 16, bawah = 22, jarak = 26;
      const hAx = (h - atas - bawah - jarak * (SUMBU.length - 1)) / SUMBU.length;
      SUMBU.forEach((ax, k) => sumbu(ax, kiri, atas + k * (hAx + jarak), w - kiri - kanan, hAx, t0, t1, k === SUMBU.length - 1));
    }

    function sumbu(ax, x, y, w, h, t0, t1, labelWaktu) {
      let lo = Infinity, hi = -Infinity;
      if (ax.batas) [lo, hi] = ax.batas;
      else for (const b of buf) for (const s of ax.seri) { const v = s.f(b); if (v < lo) lo = v; if (v > hi) hi = v; }
      if (!isFinite(lo)) { lo = -1; hi = 1; }
      if (ax.min) { lo = Math.min(lo, ax.min[0]); hi = Math.max(hi, ax.min[1]); }   // rentang minimum: derau kecil tidak diperbesar
      const yt = U.niceTicks(lo, hi, 4);
      lo = Math.min(lo, yt.ticks[0] - (lo < yt.ticks[0] ? yt.step : 0));
      hi = Math.max(hi, yt.ticks[yt.ticks.length - 1] + (hi > yt.ticks[yt.ticks.length - 1] ? yt.step : 0));
      if (hi - lo < 1e-9) { lo -= 1; hi += 1; }
      const X = (t) => x + ((t - t0) / Math.max(1e-6, t1 - t0)) * w, Y = (v) => y + h - ((v - lo) / (hi - lo)) * h;
      ctx.font = FONT;
      ctx.strokeStyle = "#e6e6e6"; ctx.lineWidth = 1; ctx.setLineDash([]);
      const xt = U.niceTicks(t0, t1, 5).ticks;
      ctx.beginPath();
      for (const t of xt) { ctx.moveTo(X(t) + 0.5, y); ctx.lineTo(X(t) + 0.5, y + h); }
      for (const v of U.niceTicks(lo, hi, 4).ticks) { ctx.moveTo(x, Math.round(Y(v)) + 0.5); ctx.lineTo(x + w, Math.round(Y(v)) + 0.5); }
      ctx.stroke();
      ctx.save();
      ctx.beginPath(); ctx.rect(x, y, w, h); ctx.clip();
      ctx.lineWidth = 1.3;
      for (const s of ax.seri) {
        ctx.strokeStyle = s.w; ctx.setLineDash(s.putus ? [4, 3] : []);
        ctx.beginPath();
        buf.forEach((b, i) => (i ? ctx.lineTo(X(b.t), Y(s.f(b))) : ctx.moveTo(X(b.t), Y(s.f(b)))));
        ctx.stroke();
      }
      ctx.restore();
      ctx.setLineDash([]);
      ctx.strokeStyle = "#262626"; ctx.lineWidth = 1;
      ctx.strokeRect(x + 0.5, y + 0.5, w, h);
      ctx.fillStyle = "#262626"; ctx.textAlign = "right"; ctx.textBaseline = "middle";
      for (const v of U.niceTicks(lo, hi, 4).ticks) ctx.fillText(String(v), x - 4, Y(v));
      if (labelWaktu) {
        ctx.textAlign = "center"; ctx.textBaseline = "top";
        for (const t of xt) ctx.fillText(String(t), X(t), y + h + 3);
        ctx.fillText("t (s)", x + w / 2, y + h + 12);
      }
      ctx.textAlign = "left"; ctx.textBaseline = "bottom"; ctx.font = "bold " + FONT;
      ctx.fillText(ax.judul, x, y - 3);
      ctx.font = FONT; ctx.textAlign = "right";
      let lx = x + w - 4;
      for (const s of ax.seri.slice().reverse()) {
        const lw = ctx.measureText(s.nama).width;
        ctx.fillText(s.nama, lx, y - 3);
        lx -= lw + 4;
        ctx.strokeStyle = s.w; ctx.lineWidth = 1.3; ctx.setLineDash(s.putus ? [3, 2] : []);
        ctx.beginPath(); ctx.moveTo(lx - 12, y - 7); ctx.lineTo(lx, y - 7); ctx.stroke();
        lx -= 18;
      }
      ctx.setLineDash([]);
    }

    return { push, kosongkan: () => { buf = []; gambar(); } };
  }

  root.SimGraf = { buat };
})(typeof self !== "undefined" ? self : this);

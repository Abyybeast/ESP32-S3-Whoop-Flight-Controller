/* plot.js: MATLAB-style axes on a 2D canvas (needs SimCore.niceTicks).
 *   timePlot(canvas, axes, {window})   stacked subplots of signals vs time, like subplot(n,1,k); plot(t, y)
 *   axes2d(canvas, xlim, ylim, opts)   one axes in real units for an animation: axis equal; grid on; box on */
(function (root) {
  "use strict";
  const COLORS = ["#0072BD", "#D95319", "#EDB120", "#7E2F8E", "#77AC30", "#4DBEEE", "#A2142F"];   // MATLAB ColorOrder
  const FONT = "10px Helvetica, Arial, sans-serif";
  const INK = "#262626", GRID = "#e6e6e6";
  const ticks = (a, b, n) => root.SimCore.niceTicks(a, b, n);

  function fit(canvas) {
    const dpr = root.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight, ctx = canvas.getContext("2d");
    if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
      canvas.width = Math.round(w * dpr);
      canvas.height = Math.round(h * dpr);
    }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx.fillStyle = "#ffffff";
    ctx.fillRect(0, 0, w, h);
    return { ctx, w, h };
  }

  /** Grid, box, tick labels and title for one axes rectangle. X/Y map data to pixels. */
  function frame(ctx, r, xt, yt, X, Y, o) {
    ctx.font = FONT;
    ctx.lineWidth = 1;
    ctx.setLineDash([]);
    ctx.strokeStyle = GRID;
    ctx.beginPath();
    for (const v of xt) { const px = Math.round(X(v)) + 0.5; ctx.moveTo(px, r.y); ctx.lineTo(px, r.y + r.h); }
    for (const v of yt) { const py = Math.round(Y(v)) + 0.5; ctx.moveTo(r.x, py); ctx.lineTo(r.x + r.w, py); }
    ctx.stroke();
    ctx.strokeStyle = INK;
    ctx.strokeRect(Math.round(r.x) + 0.5, Math.round(r.y) + 0.5, Math.round(r.w), Math.round(r.h));
    ctx.fillStyle = INK;
    ctx.textAlign = "right"; ctx.textBaseline = "middle";
    for (const v of yt) ctx.fillText(String(v), r.x - 4, Y(v));
    if (o.xticks !== false) {
      ctx.textAlign = "center"; ctx.textBaseline = "top";
      for (const v of xt) ctx.fillText(String(v), X(v), r.y + r.h + 3);
      if (o.xlabel) ctx.fillText(o.xlabel, r.x + r.w / 2, r.y + r.h + 14);
    }
    if (o.ylabel) {
      ctx.save(); ctx.translate(r.x - 34, r.y + r.h / 2); ctx.rotate(-Math.PI / 2);
      ctx.textAlign = "center"; ctx.textBaseline = "bottom"; ctx.fillText(o.ylabel, 0, 0); ctx.restore();
    }
    if (o.title) {
      ctx.font = "bold " + FONT; ctx.textAlign = "left"; ctx.textBaseline = "bottom";
      ctx.fillText(o.title, r.x, r.y - 3);
      ctx.font = FONT;
    }
  }

  function legend(ctx, r, series) {
    ctx.font = FONT; ctx.textAlign = "right"; ctx.textBaseline = "bottom"; ctx.fillStyle = INK;
    let lx = r.x + r.w - 4;
    for (const s of series.slice().reverse()) {
      ctx.fillText(s.name, lx, r.y - 3);
      lx -= ctx.measureText(s.name).width + 4;
      ctx.strokeStyle = s.color; ctx.lineWidth = 1.3; ctx.setLineDash(s.dash ? [3, 2] : []);
      ctx.beginPath(); ctx.moveTo(lx - 12, r.y - 7); ctx.lineTo(lx, r.y - 7); ctx.stroke();
      lx -= 18;
    }
    ctx.setLineDash([]);
  }

  /** axes: [{ title, series: [{ key, name, color?, dash? }], lim?: [lo, hi], min?: [lo, hi] }]
   *  lim fixes the y range; min is the smallest range shown, so sensor noise is not blown up to fill the axes. */
  function timePlot(canvas, axes, opts = {}) {
    const WIN = opts.window || 10;
    axes.forEach((ax) => ax.series.forEach((s, i) => (s.color = s.color || COLORS[i % COLORS.length])));
    let buf = [];

    function push(t, out) {
      if (buf.length && t < buf[buf.length - 1].t) buf = [];
      buf.push({ t, ...out });
      while (buf.length && buf[0].t < t - WIN) buf.shift();
    }

    function draw() {
      const { ctx, w, h } = fit(canvas);
      const t1 = buf.length ? Math.max(buf[buf.length - 1].t, WIN) : WIN, t0 = t1 - WIN;
      const L = 46, R = 10, T = 16, B = 26, GAP = 26;
      const hAx = (h - T - B - GAP * (axes.length - 1)) / axes.length;
      const xt = ticks(t0, t1, 5).ticks;
      axes.forEach((ax, k) => {
        const r = { x: L, y: T + k * (hAx + GAP), w: w - L - R, h: hAx };
        let lo = Infinity, hi = -Infinity;
        if (ax.lim) [lo, hi] = ax.lim;
        else {
          for (const b of buf) for (const s of ax.series) { const v = b[s.key]; if (Number.isFinite(v)) { if (v < lo) lo = v; if (v > hi) hi = v; } }
          if (!Number.isFinite(lo)) { lo = -1; hi = 1; }
          if (ax.min) { lo = Math.min(lo, ax.min[0]); hi = Math.max(hi, ax.min[1]); }
          const yt0 = ticks(lo, hi, 4);                       // snap the range outward to whole ticks, like MATLAB
          lo = Math.floor(lo / yt0.step + 1e-9) * yt0.step;
          hi = Math.ceil(hi / yt0.step - 1e-9) * yt0.step;
          if (hi - lo < 1e-12) { lo -= 1; hi += 1; }
        }
        const X = (t) => r.x + ((t - t0) / WIN) * r.w, Y = (v) => r.y + r.h - ((v - lo) / (hi - lo)) * r.h;
        frame(ctx, r, xt, ticks(lo, hi, 4).ticks, X, Y, { title: ax.title, xticks: k === axes.length - 1, xlabel: "t (s)" });
        ctx.save();
        ctx.beginPath(); ctx.rect(r.x, r.y, r.w, r.h); ctx.clip();
        ctx.lineWidth = 1.3;
        for (const s of ax.series) {
          ctx.strokeStyle = s.color; ctx.setLineDash(s.dash ? [4, 3] : []);
          ctx.beginPath();
          let pen = false;
          for (const b of buf) {
            const v = b[s.key];
            if (!Number.isFinite(v)) { pen = false; continue; }
            if (pen) ctx.lineTo(X(b.t), Y(v)); else { ctx.moveTo(X(b.t), Y(v)); pen = true; }
          }
          ctx.stroke();
        }
        ctx.restore();
        legend(ctx, r, ax.series);
      });
    }

    return { push, draw, clear: () => { buf = []; draw(); } };
  }

  /** Axes in real units for an animation. Returns begin(), which clears the canvas, draws grid/box/ticks and
   *  returns { ctx, X, Y, s } where X, Y map data to pixels and s is pixels per data unit (axis equal). */
  function axes2d(canvas, xlim, ylim, opts = {}) {
    return function begin() {
      const { ctx, w, h } = fit(canvas);
      const L = 48, R = 14, T = opts.title ? 20 : 10, B = 34;
      let [x0, x1] = xlim, [y0, y1] = ylim;
      const pw = w - L - R, ph = h - T - B, s = Math.min(pw / (x1 - x0), ph / (y1 - y0));
      const ex = (pw / s - (x1 - x0)) / 2, ey = (ph / s - (y1 - y0)) / 2;   // axis equal: widen the short side
      x0 -= ex; x1 += ex; y0 -= ey; y1 += ey;
      const r = { x: L, y: T, w: pw, h: ph };
      const X = (x) => r.x + (x - x0) * s, Y = (y) => r.y + r.h - (y - y0) * s;
      frame(ctx, r, ticks(x0, x1, 6).ticks, ticks(y0, y1, 6).ticks, X, Y, { title: opts.title, xlabel: opts.xlabel, ylabel: opts.ylabel });
      ctx.save();
      ctx.beginPath(); ctx.rect(r.x, r.y, r.w, r.h); ctx.clip();
      return { ctx, X, Y, s, done: () => ctx.restore(), COLORS };
    };
  }

  root.SimPlot = { timePlot, axes2d, COLORS };
})(typeof self !== "undefined" ? self : this);

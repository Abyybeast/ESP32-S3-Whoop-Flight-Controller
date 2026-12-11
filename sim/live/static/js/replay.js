/* Pemutar rekaman (dipakai viewer live untuk demo dan oleh file replay mandiri).
 * Hanya memutar frame terekam; tidak ada fisika. */
(function (root) {
  "use strict";
  const U = root.SimUtil;
  const KEJADIAN = { hembusan: "gust", benturan: "impulse", reset: "reset" };

  function buat(rek, bar, onFrame, onTutup) {
    const frames = rek.frames, meta = rek.meta || {}, events = rek.events || [];
    const t0 = frames[0].t, t1 = frames[frames.length - 1].t;
    let t = t0, main = true, kecepatan = 1, raf = null, tLama = null;
    bar.innerHTML = `
      <button data-r="main" title="play / pause">❚❚</button>
      <select data-r="kec"><option value="1">1×</option><option value="0.5">0.5×</option><option value="0.25">0.25×</option></select>
      <input data-r="geser" type="range" min="${t0}" max="${t1}" step="0.01" value="${t0}">
      <span data-r="waktu"></span>
      ${meta.demo ? `<span class="catatan">${meta.judul || meta.demo} demo</span>` : ""}
      ${onTutup ? '<button data-r="tutup">Close</button>' : ""}`;
    const el = (r) => bar.querySelector(`[data-r="${r}"]`);
    el("main").onclick = () => { main = !main; el("main").textContent = main ? "❚❚" : "▶"; if (main && t >= t1) t = t0; };
    el("kec").onchange = (e) => (kecepatan = Number(e.target.value));
    el("geser").oninput = (e) => (t = Number(e.target.value));
    if (onTutup) el("tutup").onclick = () => { cancelAnimationFrame(raf); onTutup(); };

    function state(f) {
      const pesan = events.filter((e) => e.t <= f.t).slice(-3).map((e) => `t = ${Number(e.t).toFixed(2)} s: ${e.sumbu ? `${e.sumbu} ` : ""}${KEJADIAN[e.nama] || e.nama}${e.arah_deg !== undefined ? ` toward ${e.arah_deg}°` : ""}`);
      return Object.assign({ alasan_jatuh: "", sumber: "replay", banner: meta.banner || [],
        pesan, lambat: 1, rekam: false, bantuan: !!(meta.setelan && meta.setelan.bantuan_ketinggian), kalibrasi: false,
        jeda: !main, kecepatan }, f);
    }

    function langkah(now) {
      const dt = tLama === null ? 0 : Math.min(0.1, (now - tLama) / 1000);
      tLama = now;
      if (main) { t += dt * kecepatan; if (t >= t1) { t = t1; main = false; el("main").textContent = "▶"; } }
      el("geser").value = t;
      el("waktu").textContent = `${(t - t0).toFixed(2)} / ${(t1 - t0).toFixed(2)} s`;
      onFrame(state(U.interpFrame(frames, t)));
      raf = requestAnimationFrame(langkah);
    }
    raf = requestAnimationFrame(langkah);
    return { berhenti: () => cancelAnimationFrame(raf) };
  }

  root.SimReplay = { buat };
})(typeof self !== "undefined" ? self : this);

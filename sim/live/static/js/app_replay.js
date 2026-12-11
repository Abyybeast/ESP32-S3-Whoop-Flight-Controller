/* Halaman replay mandiri: data dari <script id="rekaman">, kode tampilan sama dengan viewer live. */
(function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const data = JSON.parse($("rekaman").textContent);
  const meta = data.meta || {};
  const ruang = meta.ruang || { ukuran: [6, 6, 3], gerbang: [] };
  const adegan = SimScene.buat($("kanvas"), data.mesh, ruang, { label: $("label3d"), fpvKanvas: $("fpv") });
  adegan.setKamera($("kamera").value);
  const hud = SimHud.buat($("hud"), data.mesh);
  const graf = SimGraf.buat($("graf"));
  const k = data.mesh.kamera_fpv;
  $("fpv_judul").textContent = `FPV camera (tilt ${k.tilt_deg}°, FOV ${k.fov_deg}°)`;
  $("kamera").addEventListener("change", (e) => adegan.setKamera(e.target.value));
  $("hantu").addEventListener("change", (e) => adegan.setHantu(e.target.checked));
  $("panah").addEventListener("change", (e) => adegan.setPanah(e.target.checked));
  $("jejak").addEventListener("change", (e) => adegan.setJejak(e.target.checked));
  $("fpv_toggle").addEventListener("change", (e) => {
    $("fpv_panel").hidden = !e.target.checked;
    $("kanan").classList.toggle("tanpa_fpv", !e.target.checked);
  });
  let tLama = -1;
  SimReplay.buat(data, $("replay_bar"), (s) => {
    if (s.t < tLama) { adegan.resetWaktu(); graf.kosongkan(); }
    tLama = s.t;
    adegan.render(s);
    hud(s);
    graf.push(s);
  }, null);
  const dur = data.frames[data.frames.length - 1].t - data.frames[0].t;
  $("info").textContent = `${meta.demo ? `${meta.judul || meta.demo} demo` : "flight"} · ${dur.toFixed(1)} s, ${data.frames.length} frames` +
    (meta.dibuat ? ` · recorded ${meta.dibuat.replace("T", " ")}` : "");
})();

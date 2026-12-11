/* Viewer live: WebSocket ke server, adegan 3D, subplot, baris status, panel setelan, rekam/ekspor/demo. */
(function () {
  "use strict";
  const $ = (id) => document.getElementById(id);
  let ws = null, adegan = null, hud = null, graf = null, replay = null, jeda = false;

  function kirim(m) {
    if (ws && ws.readyState === 1 && !replay) ws.send(JSON.stringify(m));
  }

  function pesan(teks) {
    if (hud) hud.pesan(teks); else $("hud").textContent = teks;
  }

  function hubungkan() {
    ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
    ws.onmessage = async (ev) => {
      const m = JSON.parse(ev.data);
      if (m.type === "init") await siapkan(m);
      else if (m.type === "state" && adegan && !replay) tampilkan(m);
      else if (m.type === "pesan") pesan(m.teks);
      else if (m.type === "replay") mulaiReplay(m.rekaman);
    };
    ws.onclose = () => {
      $("hud").textContent = "lost connection to the server, retrying every 1.5 s";
      setTimeout(hubungkan, 1500);
    };
  }

  async function siapkan(init) {
    if (adegan) return;
    const mesh = await (await fetch(init.mesh_url)).json();
    adegan = SimScene.buat($("kanvas"), mesh, init.ruang, { label: $("label3d"), fpvKanvas: $("fpv") });
    adegan.setKamera($("kamera").value);
    hud = SimHud.buat($("hud"), mesh);
    graf = SimGraf.buat($("graf"));
    const k = mesh.kamera_fpv;
    $("fpv_judul").textContent = `FPV camera (tilt ${k.tilt_deg}°, FOV ${k.fov_deg}°)`;
    isiPanel(init.setelan);
  }

  function tampilkan(s) {
    adegan.render(s);
    hud(s);
    graf.push(s);
    if (!replay && s.jeda !== jeda) {
      jeda = s.jeda;
      $("jeda").textContent = jeda ? "▶ Resume" : "❚❚ Pause";
      $("jeda").classList.toggle("aktif", jeda);
    }
  }

  function isiPanel(st) {
    const set = (id, v) => { const e = $(id); if (e.type === "checkbox") e.checked = v; else e.value = v; };
    set("skala_motor", st.skala_motor); set("bantuan_ketinggian", st.bantuan_ketinggian);
    set("kompensasi_baterai", st.kompensasi_baterai); set("baterai", st.baterai); set("remap", st.remap);
    set("motor_lemah", st.motor_lemah === null ? "" : String(st.motor_lemah)); set("kecepatan", String(st.kecepatan));
    set("angin_x", st.angin[0]); set("angin_y", st.angin[1]); set("turbulensi", st.turbulensi);
  }

  function pasangPanel() {
    const ubah = (id, f) => $(id).addEventListener("change", () => kirim(Object.assign({ type: "setelan" }, f($(id)))));
    ubah("skala_motor", (e) => ({ skala_motor: e.value }));
    ubah("bantuan_ketinggian", (e) => ({ bantuan_ketinggian: e.checked }));
    ubah("kompensasi_baterai", (e) => ({ kompensasi_baterai: e.checked }));
    ubah("baterai", (e) => ({ baterai: e.value }));
    ubah("remap", (e) => ({ remap: e.value }));
    ubah("motor_lemah", (e) => ({ motor_lemah: e.value === "" ? null : Number(e.value) }));
    ubah("kecepatan", (e) => ({ kecepatan: Number(e.value) }));
    ubah("turbulensi", (e) => ({ turbulensi: Number(e.value) }));
    const angin = () => kirim({ type: "setelan", angin: [Number($("angin_x").value), Number($("angin_y").value)] });
    $("angin_x").addEventListener("change", angin);
    $("angin_y").addEventListener("change", angin);
    $("jeda").addEventListener("click", () => kirim({ type: "setelan", jeda: !jeda }));
    $("hembusan").addEventListener("click", () => kirim({ type: "event", nama: "hembusan", arah_deg: Number($("arah_hembusan").value), kuat: 3.0 }));
    $("benturan_roll").addEventListener("click", () => kirim({ type: "event", nama: "benturan", sumbu: "roll" }));
    $("benturan_pitch").addEventListener("click", () => kirim({ type: "event", nama: "benturan", sumbu: "pitch" }));
    $("reset").addEventListener("click", reset);
    $("kamera").addEventListener("change", (e) => adegan && adegan.setKamera(e.target.value));
    $("hantu").addEventListener("change", (e) => adegan && adegan.setHantu(e.target.checked));
    $("panah").addEventListener("change", (e) => adegan && adegan.setPanah(e.target.checked));
    $("jejak").addEventListener("change", (e) => adegan && adegan.setJejak(e.target.checked));
    $("fpv_toggle").addEventListener("change", (e) => {
      $("fpv_panel").hidden = !e.target.checked;
      $("kanan").classList.toggle("tanpa_fpv", !e.target.checked);
    });
    $("rekam").addEventListener("click", () => {
      const mulai = !$("rekam").classList.contains("aktif");
      kirim({ type: "rekam", aksi: mulai ? "mulai" : "berhenti" });
      $("rekam").classList.toggle("aktif", mulai);
      $("rekam").textContent = mulai ? "■ Stop recording" : "● Record";
    });
    $("ekspor").addEventListener("click", ekspor);
    $("demo_putar").addEventListener("click", () => {
      pesan(`running the ${$("demo").selectedOptions[0].text} demo...`);
      if (ws && ws.readyState === 1) ws.send(JSON.stringify({ type: "demo", nama: $("demo").value }));
    });
    // Tombol dan select melepas fokus setelah dipakai, supaya W/A/S/D langsung ke drone lagi.
    document.addEventListener("click", (e) => { if (e.target.tagName === "BUTTON") e.target.blur(); });
    document.addEventListener("change", (e) => { if (e.target.tagName === "SELECT" || e.target.type === "checkbox") e.target.blur(); });
  }

  function reset() {
    kirim({ type: "event", nama: "reset" });
    if (input) input.nolkan();
    if (adegan) adegan.resetWaktu();
    if (graf) graf.kosongkan();
  }

  async function ekspor() {
    const r = await fetch("/ekspor", { method: "POST" });
    if (!r.ok) { pesan(await r.text()); return; }
    const nama = (r.headers.get("Content-Disposition") || "").match(/filename="([^"]+)"/);
    const a = document.createElement("a");
    a.href = URL.createObjectURL(await r.blob());
    a.download = nama ? nama[1] : "replay.html";
    a.click();
    pesan(`exported ${a.download}, a copy is in sim/live/rekaman/`);
  }

  function mulaiReplay(rek) {
    if (!adegan) return;
    replay = SimReplay.buat(rek, $("replay_bar"), (s) => tampilkan(s), () => {
      replay = null;
      $("replay_bar").hidden = true;
      adegan.resetWaktu();
      graf.kosongkan();
      pesan("back to the live session");
    });
    $("replay_bar").hidden = false;
    adegan.resetWaktu();
    graf.kosongkan();
    pesan(`playing the ${(rek.meta && (rek.meta.judul || rek.meta.demo)) || ""} demo. Close returns to the live session`);
  }

  pasangPanel();
  const input = SimInput.buat(kirim, (k) => { if (k === "r" || k === "R") reset(); });
  hubungkan();
})();

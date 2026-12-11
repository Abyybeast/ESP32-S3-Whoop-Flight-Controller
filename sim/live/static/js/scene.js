/* Adegan 3D gaya figure MATLAB (three.js r147, global THREE). Dipakai viewer live DAN replay; hanya
 * menggambar state. Isi grup `dunia` memakai koordinat simulator (z atas, m); grup itu diputar -90 derajat
 * di sumbu x supaya tampil dengan y atas di three.js. */
(function (root) {
  "use strict";
  const U = root.SimUtil;
  const DUTY_MAX = 234 / 256;
  // Warna bawaan MATLAB (urutan ColorOrder).
  const M = { biru: 0x0072bd, oranye: 0xd95319, kuning: 0xedb120, ungu: 0x7e2f8e, hijau: 0x77ac30, cyan: 0x4dbeee, merah: 0xa2142f };
  const JEJAK_N = 900;                                  // 15 s pada 60 Hz

  function geomDariB64(b64) {
    const g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.BufferAttribute(U.b64KeFloat32(b64), 3));
    g.computeVertexNormals();
    return g;
  }

  function garis(titik, warna, opacity = 1) {
    const g = new THREE.BufferGeometry().setFromPoints(titik.map((p) => new THREE.Vector3(...p)));
    return new THREE.LineSegments(g, new THREE.LineBasicMaterial({ color: warna, transparent: opacity < 1, opacity }));
  }

  function silinderAntara(a, b, r, mat) {
    const va = new THREE.Vector3(...a), vb = new THREE.Vector3(...b);
    const d = new THREE.Vector3().subVectors(vb, va);
    const m = new THREE.Mesh(new THREE.CylinderGeometry(r, r, d.length(), 10), mat);
    m.position.copy(va).addScaledVector(d, 0.5);
    m.quaternion.setFromUnitVectors(new THREE.Vector3(0, 1, 0), d.clone().normalize());
    return m;
  }

  function segmenGerbang(g) {
    const [cx, cy, cz] = g.pusat;
    const u = g.lebar / 2 + g.r_tiang, top = cz + g.tinggi / 2 + g.r_tiang, bot = cz - g.tinggi / 2 - g.r_tiang;
    const P = (s, z) => (g.arah === "x" ? [cx, cy + s, z] : [cx + s, cy, z]);
    return [[P(-u, 0), P(-u, top)], [P(u, 0), P(u, top)], [P(-u, top), P(u, top)], [P(-u, bot), P(u, bot)]];
  }

  /** Grid dan kotak sumbu seperti `grid on; box on` di MATLAB. Kamera view(3) ada di kuadran (-x, -y),
   *  jadi bidang belakang = lantai, dinding x = +L/2, dan dinding y = +W/2 (BoxStyle 'back'). */
  function sumbuMatlab(L, W, H) {
    const g = new THREE.Group(), s = [], x0 = -L / 2, x1 = L / 2, y0 = -W / 2, y1 = W / 2;
    for (let x = x0; x <= x1 + 1e-9; x += 0.5) s.push([x, y0, 0], [x, y1, 0], [x, y1, 0], [x, y1, H]);
    for (let y = y0; y <= y1 + 1e-9; y += 0.5) s.push([x0, y, 0], [x1, y, 0], [x1, y, 0], [x1, y, H]);
    for (let z = 0.5; z <= H + 1e-9; z += 0.5) s.push([x1, y0, z], [x1, y1, z], [x0, y1, z], [x1, y1, z]);
    g.add(garis(s, 0xdfdfdf));
    const k = [[x0, y0, 0], [x1, y0, 0], [x1, y0, 0], [x1, y1, 0], [x1, y1, 0], [x0, y1, 0], [x0, y1, 0], [x0, y0, 0],
      [x1, y0, 0], [x1, y0, H], [x1, y1, 0], [x1, y1, H], [x0, y1, 0], [x0, y1, H],
      [x1, y0, H], [x1, y1, H], [x0, y1, H], [x1, y1, H]];
    g.add(garis(k, 0x262626));
    const lantai = new THREE.Mesh(new THREE.PlaneGeometry(L, W), new THREE.MeshBasicMaterial({ color: 0xffffff }));
    lantai.position.z = -0.001;
    g.add(lantai);
    return g;
  }

  /** Label tick (HTML di atas kanvas) pada tepi sumbu, seperti MATLAB. */
  function labelSumbu(el, L, W, H) {
    const item = [];
    const tambah = (teks, p, kelas) => {
      const s = document.createElement("span");
      s.className = kelas;
      s.textContent = teks;
      el.appendChild(s);
      item.push({ s, p: new THREE.Vector3(...p) });
    };
    for (const x of U.niceTicks(-L / 2, L / 2, 6).ticks) tambah(String(x), [x, -W / 2 - 0.25, 0], "tick");
    for (const y of U.niceTicks(-W / 2, W / 2, 6).ticks) tambah(String(y), [-L / 2 - 0.25, y, 0], "tick");
    for (const z of U.niceTicks(0, H, 4).ticks) tambah(String(z), [-L / 2 - 0.2, W / 2 + 0.2, z], "tick");
    tambah("x (m)", [0, -W / 2 - 0.8, 0], "nama");
    tambah("y (m)", [-L / 2 - 0.8, 0, 0], "nama");
    tambah("z (m)", [-L / 2 - 0.6, W / 2 + 0.6, H / 2], "nama");
    const v = new THREE.Vector3();
    return function perbarui(cam, dunia, w, h) {
      for (const it of item) {
        v.copy(it.p).applyMatrix4(dunia.matrixWorld).project(cam);
        const tampak = v.z < 1 && Math.abs(v.x) < 1.2 && Math.abs(v.y) < 1.2;
        it.s.style.display = tampak ? "" : "none";
        if (tampak) it.s.style.transform = `translate(${((v.x + 1) / 2) * w}px, ${((1 - v.y) / 2) * h}px) translate(-50%, -50%)`;
      }
    };
  }

  function buatDrone(mesh, hantu) {
    const drone = new THREE.Group(), isi = new THREE.Group();
    isi.position.set(-mesh.com_body_m[0], -mesh.com_body_m[1], -mesh.com_body_m[2]);
    drone.add(isi);
    const props = [], panah = [];
    for (const m of mesh.meshes) {
      if (hantu && m.nama !== "frame") continue;
      const mat = hantu
        ? new THREE.MeshBasicMaterial({ color: M.biru, transparent: true, opacity: 0.16, depthWrite: false, side: THREE.DoubleSide })
        : new THREE.MeshLambertMaterial({ color: m.nama === "cam_mount" ? 0x8c8c8c : 0x595959, side: THREE.DoubleSide });
      isi.add(new THREE.Mesh(geomDariB64(m.posisi_b64), mat));
    }
    if (hantu) return { drone, isi, props, panah };
    const warnaKotak = { fc: M.hijau, baterai: M.biru, kamera: 0x262626 };
    for (const k of mesh.kotak) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(...k.ukuran), new THREE.MeshLambertMaterial({ color: warnaKotak[k.nama] || 0x808080 }));
      b.position.set(...k.pusat);
      b.quaternion.set(k.quat[1], k.quat[2], k.quat[3], k.quat[0]);
      isi.add(b);
    }
    for (const mo of mesh.motor) {
      const r = mo.motor_d_m / 2;
      const cyl = new THREE.Mesh(new THREE.CylinderGeometry(r, r, mo.motor_len_m, 16), new THREE.MeshLambertMaterial({ color: 0xa6a6a6 }));
      cyl.rotation.x = Math.PI / 2;
      cyl.position.set(mo.pos[0], mo.pos[1], mo.motor_atas_z_m - mo.motor_len_m / 2);
      isi.add(cyl);
      const g = new THREE.Group();
      g.position.set(...mo.pos);
      const warna = mo.spin > 0 ? M.biru : M.oranye;          // CCW biru, CW oranye (README)
      const disk = new THREE.Mesh(new THREE.CircleGeometry(mo.prop_d_m / 2, 32), new THREE.MeshBasicMaterial({ color: warna, transparent: true, opacity: 0.1, depthWrite: false, side: THREE.DoubleSide }));
      g.add(disk);
      const bilah = new THREE.Group(), mb = new THREE.MeshLambertMaterial({ color: warna, transparent: true, opacity: 1 });
      for (let i = 0; i < 4; i++) {
        const bl = new THREE.Mesh(new THREE.BoxGeometry(mo.prop_d_m / 2, 0.004, 0.0006), mb);
        bl.position.set((mo.prop_d_m / 4) * Math.cos((i * Math.PI) / 2), (mo.prop_d_m / 4) * Math.sin((i * Math.PI) / 2), 0);
        bl.rotation.z = (i * Math.PI) / 2;
        bilah.add(bl);
      }
      g.add(bilah);
      isi.add(g);
      props.push({ spin: mo.spin, bilah, disk, mb, sudut: 0 });
      const a = new THREE.ArrowHelper(new THREE.Vector3(0, 0, 1), new THREE.Vector3(...mo.pos), 0.02, M.hijau, 0.01, 0.006);
      isi.add(a);
      panah.push(a);
    }
    const mata = new THREE.Object3D(), sasaran = new THREE.Object3D();
    const k = mesh.kamera_fpv, t = (k.tilt_deg * Math.PI) / 180;
    mata.position.set(...k.pos);
    sasaran.position.set(k.pos[0] + Math.cos(t), k.pos[1], k.pos[2] + Math.sin(t));
    isi.add(mata, sasaran);
    return { drone, isi, props, panah, mata, sasaran };
  }

  /** opsi: { label: elemen untuk label sumbu, fpvKanvas: kanvas FPV (opsional) } */
  function buat(kanvas, mesh, ruang, opsi = {}) {
    const renderer = new THREE.WebGLRenderer({ canvas: kanvas, antialias: true });
    renderer.setPixelRatio(Math.min(root.devicePixelRatio || 1, 2));
    renderer.setClearColor(0xffffff);
    const scene = new THREE.Scene();
    scene.add(new THREE.AmbientLight(0xffffff, 0.55));
    const dl = new THREE.DirectionalLight(0xffffff, 0.7);
    dl.position.set(2, 5, 3);
    scene.add(dl);

    const dunia = new THREE.Group();
    dunia.rotation.x = -Math.PI / 2;               // z atas (sim) -> y atas (three)
    scene.add(dunia);
    const [L, W, H] = ruang.ukuran;
    dunia.add(sumbuMatlab(L, W, H));
    const matG = new THREE.MeshLambertMaterial({ color: M.kuning });
    for (const g of ruang.gerbang) for (const [a, b] of segmenGerbang(g)) dunia.add(silinderAntara(a, b, g.r_tiang, matG));

    const d = buatDrone(mesh, false), h = buatDrone(mesh, true);
    dunia.add(d.drone, h.drone);
    const angin = new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(), 0.3, M.cyan, 0.06, 0.04);
    dunia.add(angin);
    const posJejak = new Float32Array(JEJAK_N * 3);
    const geomJejak = new THREE.BufferGeometry();
    geomJejak.setAttribute("position", new THREE.BufferAttribute(posJejak, 3));
    geomJejak.setDrawRange(0, 0);
    const jejak = new THREE.Line(geomJejak, new THREE.LineBasicMaterial({ color: M.biru }));
    jejak.frustumCulled = false;
    dunia.add(jejak);
    let nJejak = 0, tJejak = -1;

    const label = opsi.label ? labelSumbu(opsi.label, L, W, H) : null;
    const cam = new THREE.PerspectiveCamera(45, 1, 0.01, 80);
    const orto = new THREE.OrthographicCamera(-1, 1, 1, -1, 0.1, 100);     // proyeksi bawaan sumbu 3D MATLAB
    const R_BOLA = 0.5 * Math.hypot(L, W, H);
    const orbit = new THREE.OrbitControls(orto, renderer.domElement);
    orbit.enabled = false;
    let fpvR = null;
    const fpv = new THREE.PerspectiveCamera(mesh.kamera_fpv.fov_deg, 4 / 3, 0.005, 60);
    if (opsi.fpvKanvas) {
      fpvR = new THREE.WebGLRenderer({ canvas: opsi.fpvKanvas, antialias: true });
      fpvR.setPixelRatio(Math.min(root.devicePixelRatio || 1, 2));
      fpvR.setClearColor(0xffffff);
    }
    let mode = "ikut", tLama = null, tampilHantu = true, tampilPanah = true, tampilJejak = true;
    const camHalus = new THREE.Vector3(-1.2, 0.8, 1.2), vTmp = new THREE.Vector3(), vTmp2 = new THREE.Vector3();

    function ukurRenderer(r, c, kamera, kOrto) {
      const w = c.clientWidth, hh = c.clientHeight, pr = r.getPixelRatio();
      if (c.width !== Math.floor(w * pr) || c.height !== Math.floor(hh * pr)) {
        r.setSize(w, hh, false);
        kamera.aspect = w / Math.max(1, hh);
        kamera.updateProjectionMatrix();
        if (kOrto) {                                 // bola pembungkus ruangan muat di sisi terpendek
          const a = kamera.aspect, sy = R_BOLA * 1.2 * Math.max(1, 1 / a);
          kOrto.left = -sy * a; kOrto.right = sy * a; kOrto.top = sy; kOrto.bottom = -sy;
          kOrto.updateProjectionMatrix();
        }
      }
    }

    function view3() {                              // view(3): az -37.5, el 30 derajat, pusat ruangan
      const az = (-37.5 * Math.PI) / 180, el = (30 * Math.PI) / 180, R = 1.45 * Math.hypot(L, W, H);
      orto.position.set(...U.duniaKeThree([R * Math.cos(el) * Math.sin(az), -R * Math.cos(el) * Math.cos(az), H / 2 + R * Math.sin(el)]));
      orto.up.set(0, 1, 0);
      orto.lookAt(...U.duniaKeThree([0, 0, H / 2]));
      orto.zoom = 1;
      orto.updateProjectionMatrix();
    }

    function render(s) {
      ukurRenderer(renderer, kanvas, cam, orto);
      const dt = tLama === null ? 0 : Math.max(0, Math.min(0.1, s.t - tLama));
      tLama = s.t;
      d.drone.position.set(...s.pos);
      d.drone.quaternion.set(s.quat[1], s.quat[2], s.quat[3], s.quat[0]);
      const qe = U.rpyFwKeQuat(s.rpy_est[0], s.rpy_est[1], s.rpy_est[2]);
      h.drone.position.set(...s.pos);
      h.drone.quaternion.set(qe[1], qe[2], qe[3], qe[0]);
      h.drone.visible = tampilHantu;
      d.props.forEach((p, i) => {
        const w = s.omega_motor[i];
        p.sudut += p.spin * Math.min(w, 7000) * 0.015 * dt * 60;
        p.bilah.rotation.z = p.sudut;
        const f = U.clamp(w / 6000, 0, 1);
        p.mb.opacity = 1 - 0.85 * f;
        p.disk.material.opacity = 0.06 + 0.3 * f;
        d.panah[i].visible = tampilPanah && s.thrust[i] > 1e-4;
        d.panah[i].setLength(Math.max(0.002, s.thrust[i] * 0.9), 0.012, 0.007);
        d.panah[i].setColor(s.duty[i] >= DUTY_MAX - 1e-6 ? M.merah : M.hijau);
      });
      const wv = s.wind, wl = Math.hypot(wv[0], wv[1], wv[2]);
      angin.visible = wl > 0.05;
      if (angin.visible) {
        angin.position.set(s.pos[0] - (wv[0] / wl) * 0.35, s.pos[1] - (wv[1] / wl) * 0.35, s.pos[2] + 0.12);
        angin.setDirection(new THREE.Vector3(wv[0] / wl, wv[1] / wl, wv[2] / wl));
        angin.setLength(0.12 + 0.12 * wl, 0.05, 0.035);
      }
      if (s.t - tJejak >= 1 / 60 - 1e-6) {
        if (nJejak === JEJAK_N) { posJejak.copyWithin(0, 3); nJejak--; }
        posJejak.set(s.pos, nJejak * 3);
        nJejak++;
        geomJejak.setDrawRange(0, nJejak);
        geomJejak.attributes.position.needsUpdate = true;
        tJejak = s.t;
      }
      jejak.visible = tampilJejak;
      dunia.updateMatrixWorld(true);
      const target = d.drone.getWorldPosition(vTmp);
      if (mode === "ikut") {
        const q = s.quat, yaw = Math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] * q[2] + q[3] * q[3]));
        camHalus.lerp(vTmp2.set(...U.duniaKeThree([s.pos[0] - 0.8 * Math.cos(yaw), s.pos[1] - 0.8 * Math.sin(yaw), s.pos[2] + 0.4])), 0.08);
        cam.position.copy(camHalus);
        cam.lookAt(target);
      } else if (mode === "view3") {
        view3();
      } else {
        orbit.update();
      }
      const aktif = mode === "ikut" ? cam : orto;
      renderer.render(scene, aktif);
      if (label && mode !== "ikut") label(aktif, dunia, kanvas.clientWidth, kanvas.clientHeight);
      if (fpvR && opsi.fpvKanvas.clientWidth > 0) {
        ukurRenderer(fpvR, opsi.fpvKanvas, fpv);
        d.mata.getWorldPosition(fpv.position);
        fpv.up.copy(new THREE.Vector3(0, 0, 1).transformDirection(d.isi.matrixWorld));
        fpv.lookAt(d.sasaran.getWorldPosition(vTmp2));
        const simpan = [h.drone.visible, angin.visible, jejak.visible, ...d.panah.map((a) => a.visible)];
        h.drone.visible = angin.visible = jejak.visible = false;
        d.panah.forEach((a) => (a.visible = false));
        fpvR.render(scene, fpv);
        [h.drone.visible, angin.visible, jejak.visible] = simpan;
        d.panah.forEach((a, i) => (a.visible = simpan[3 + i]));
      }
    }

    function setKamera(m) {
      mode = m;
      orbit.enabled = m === "orbit";
      if (opsi.label) opsi.label.hidden = m === "ikut";        // kamera di dalam kotak sumbu: label tick tidak bermakna
      if (m === "orbit") { view3(); orbit.target.set(...U.duniaKeThree([0, 0, H / 2])); }
    }

    return {
      render, setKamera,
      setHantu: (v) => (tampilHantu = v),
      setPanah: (v) => (tampilPanah = v),
      setJejak: (v) => (tampilJejak = v),
      resetWaktu: () => { tLama = null; nJejak = 0; tJejak = -1; geomJejak.setDrawRange(0, 0); },
    };
  }

  root.SimScene = { buat };
})(typeof self !== "undefined" ? self : this);

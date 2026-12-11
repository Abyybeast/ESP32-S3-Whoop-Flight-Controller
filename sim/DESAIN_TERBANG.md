# Desain: simulator terbang interaktif (3D, real-time)

Status: **disetujui pengguna** (2026-11-29).
Membangun di atas `sim/` (lihat `sim/DESAIN.md`); pendekatan **A** dipilih pengguna.

## 1. Maksud dan alasan

Pengguna ingin **tiga hal sekaligus** dari satu simulator:

1. **Latihan menerbangkan** drone ini sebelum drone fisiknya jadi.
2. **Melihat fisikanya bekerja** secara jelas: dorong motor, angin, sudut, baterai, dan apa yang
   dilihat firmware.
3. **Demo atau presentasi** yang bisa diputar ulang dan dibagikan.

Nilainya datang dari hal yang sama seperti `sim/`: yang diterbangkan adalah **drone ini dengan
firmware ESP-Drone yang sama** (fisika, model MPU-6050, dan terjemahan firmware yang sudah teruji
114 tes). Simulator ini menambahkan tampilan 3D, kendali langsung, dan rekaman. Tidak ada fisika
baru.

## 2. Tujuan

- **Terbang real-time (1:1)**, dengan gerak lambat 0.25×/0.5× dan jeda.
- **Kendali seperti aplikasi ESP-Drone:** mode sudut (roll/pitch = sudut, yaw = kecepatan, thrust
  manual), dikirim ke firmware lewat `CommanderRpyt` yang sama.
  - Sumber masukan: keyboard, gamepad (Gamepad API browser), dan **HP** (halaman sentuh dua
    joystick, dibuka lewat WiFi rumah).
- **Watchdog commander seperti firmware:** setelah 500 ms tanpa masukan drone diratakan, setelah
  2000 ms motor mati, lalu thrust terkunci lagi sampai ada thrust 0.
- **Tampilan 3D:**
  - Drone dari STL asli (frame, tray, dudukan kamera) plus bentuk sederhana untuk FC, motor,
    prop yang berputar menurut kecepatan rotor, baterai, dan kamera.
  - Ruangan dalam (indoor) dengan lantai grid, dinding, dan beberapa gerbang latihan.
  - Kamera: ikut drone (chase), tetap, atau orbit bebas, plus jendela FPV dari posisi dan tilt
    kamera asli.
- **Visual fisika:**
  - Panah dorong tiap motor (panjang sebanding dorong, warna menurut arah putar).
  - Panah angin.
  - "Drone hantu" tembus pandang yang menunjukkan sudut **estimasi firmware** dibanding sudut
    sebenarnya, supaya drift Mahony terlihat.
  - HUD: tegangan baterai (sebenarnya dan yang dilihat firmware), arus, duty per motor, T/W saat
    ini, sisa kendali, dan mode.
  - Grafik berjalan: roll/pitch sebenarnya vs estimasi, dan duty motor.
- **Pemicu fisika saat terbang:**
  - Hembusan (pilih arah), benturan, dan angin konstan/turbulensi.
  - Satu motor lemah.
  - Remap IMU bawaan firmware (drone langsung tidak stabil).
  - Kompensasi baterai nyala/mati, dan baterai menurun vs tegangan tetap.
  - Pilihan motor: dorong diskalakan ke T/W 2.0 atau motor placeholder asli.
  - Bantuan ketinggian. Ini **alat latihan, bukan firmware**, dan diberi label jelas.
- **Tabrakan:** menyentuh dinding/gerbang/plafon atau terbalik dianggap jatuh. Motor dimatikan,
  drone jatuh ke lantai, lalu ada tombol reset.
- **Rekam dan replay:**
  - Setiap penerbangan bisa direkam.
  - Rekaman bisa diekspor jadi **satu file HTML mandiri** tanpa Python dan tanpa internet, dengan
    timeline, gerak lambat, kamera bebas, dan overlay yang sama.
- **Demo siap putar:** lepas landas, hover, langkah roll 20°, hembusan, dan IMU salah. Semuanya
  dijalankan oleh mesin yang sama (lebih cepat dari real-time), lalu ditonton sebagai replay dan
  bisa diekspor.

## 3. Bukan tujuan

- Mengubah fisika, firmware, atau ambang di `sim/`.
- Video FPV realistis (derau analog, distorsi lensa). Tampilan FPV cukup render 3D biasa dengan FOV
  kamera.
- Multipemain, VR, suara, atau server yang bisa diakses dari internet.
- Tuning PID otomatis.
- Menggantikan simulator FPV komersial untuk latihan akrobatik.

## 4. Anti-tujuan

- **Fisika atau firmware disalin ke JavaScript.** Browser hanya menggambar dan mengirim masukan.
  Replay hanya memutar state yang terekam; tidak ada fisika di JS.
- **Terasa mulus tapi bukan drone yang lulus cek.** Semua langkah simulasi lewat jalur yang sama
  dengan `run_checks.py`.
- **Menyembunyikan placeholder.** HUD selalu menampilkan apakah motor diskalakan (×1.87, T/W 2.0)
  atau placeholder asli, dan bahwa bantuan ketinggian bukan firmware.
- **Merusak `sim/`.** Ke-114 tes tetap hijau, dan `run_checks.py` memberi hasil yang sama.

## 5. Batasan

- Windows 11, Anaconda Python 3.11 (`D:\Anaconda\python.exe`).
- **tornado 6.3.3 sudah terpasang** (server HTTP dan WebSocket), jadi tidak perlu `pip install`.
- Node 24 sudah ada. Dipakai hanya untuk tes unit fungsi JS murni (`node --test`), bukan untuk
  build.
- **three.js diunduh sekali** (versi dipatok, dari cdnjs atau jsDelivr; sekitar 1–2 MB termasuk
  `STLLoader` dan `OrbitControls`) ke `sim/live/static/vendor/`. Dengan begitu viewer tetap jalan
  tanpa internet, juga dari HP lewat LAN. **Unduhan ini perlu persetujuan pengguna** (termasuk
  dalam persetujuan desain ini).
- File `commander.h` ESP-Drone (nilai `COMMANDER_WDT_TIMEOUT_*`) diambil dari commit `9d5a4f8` yang
  sama dan dicatat di `ref/esp-drone/SUMBER.md`, seperti aturan di `DESAIN.md`.
- **Akses dari HP:** server mendengarkan di LAN (port bawaan 8765). Windows Firewall akan
  menanyakan izin saat pertama kali, dan **pengguna sendiri yang harus menyetujui**. Tanpa izin
  itu, akses dari PC (localhost) tetap jalan.
- **Anggaran waktu:**
  - Satu tik simulasi sekitar 0.35 ms per 1 ms waktu nyata, jadi ada ruang sekitar 3× untuk
    real-time.
  - Simulasi berjalan di thread sendiri dengan jadwal `perf_counter`, dalam paket 4 ms.
  - State dikirim ke browser 60 kali per detik.
- **Bahasa:** UI, komentar, dan dokumen dalam bahasa Indonesia.

## 6. Pendekatan yang dipertimbangkan

| | Pendekatan | Kelebihan | Kekurangan |
|---|---|---|---|
| **A (dipilih)** | Mesin `sim/` Python real-time + viewer three.js di browser lewat WebSocket; replay diekspor jadi HTML mandiri | Satu sumber fisika/firmware yang sudah teruji; tampilan bagus; gamepad dan HP lewat browser; tanpa instalasi baru (tornado sudah ada) | Hanya jalan saat PC dan server menyala; jitter timer Windows harus diatasi (paket tik + jam `perf_counter`) |
| B | Fisika + firmware diterjemahkan ke JS, semuanya di browser | Satu file, mulus, mudah dibagikan | Salinan kedua yang bisa berbeda diam-diam dari versi teruji; pekerjaan paling besar |
| C | Jendela 3D desktop Python (pygame/PyVista) | Semua Python | Perlu instalasi; tampilan dan dukungan gamepad/HP lebih lemah; sulit dibagikan |

## 7. Desain

### 7.1 Arsitektur

```
browser (PC atau HP)                     server Python (sim/live/server.py, tornado)
  viewer.html  --WebSocket /ws-->  masukan (stick, pemicu, setelan)
               <--state 60 Hz---  thread simulasi 1 kHz: SimSession (sim/simulate.py)
  hp.html      --WebSocket /ws-->      IMU -> Firmware (ESP-Drone) -> Plant
  replay.html  (mandiri, tanpa server)   + perekam -> sim/live/rekaman/*.json -> ekspor HTML
```

- **`SimSession`** (baru di `simulate.py`): `build` + prarol + `step(cmd, inject, events)` per tik.
  Hasilnya state satu tik (posisi, kuaternion, sudut sebenarnya dan estimasi, ω rotor, dorong,
  duty, v_bus sebenarnya dan firmware, arus baterai, angin, status jatuh).
  - `run()` yang lama ditulis ulang di atas `SimSession`, dan **harus memberi hasil identik**
    (diuji).
  - **Prarol kalibrasi 1.5 s** (drone diam di lantai, perintah thrust 0) dijalankan setiap sesi
    dimulai dan setiap reset, sama seperti `run()`. Waktunya sekitar 0.5 s di jam dinding; HUD
    menampilkan "kalibrasi gyro…".
- **Server:**
  - HTTP untuk file statis, STL dari `3d/stl/`, dan endpoint ekspor replay.
  - WebSocket untuk masukan dan state.
  - Satu simulasi aktif. Banyak klien boleh menonton, dan masukan terakhir yang menang.
  - Sumber masukan aktif ditampilkan di HUD.
- **Protokol JSON:**
  - Klien → server:
    - `input` (roll, pitch, yaw, throttle dalam −1..1/0..1, sumber)
    - `event` (`hembusan` + arah, `benturan` + sumbu, `reset`)
    - `setelan` (angin, turbulensi, motor lemah, remap, kompensasi, mode baterai, skala motor,
      bantuan ketinggian, kecepatan, jeda)
    - `rekam` (mulai/berhenti)
    - `demo` (nama)
  - Server → klien: `init` (geometri, posisi motor, pose kamera, banner placeholder), `state`
    (60 Hz), dan `pesan` (jatuh, watchdog, rekaman tersimpan).

### 7.2 Kendali (masukan → perintah firmware)

- **Pemetaan** seperti aplikasi:
  - Stick kanan → roll/pitch sudut (maks `MAX_SUDUT` = 30°).
  - Stick kiri horizontal → yaw rate (maks 200°/s).
  - Stick kiri vertikal → thrust 0..60000 (linear, tidak kembali ke tengah).
  - Expo bisa diatur.
  - Angka maksimum ini usulan (mirip klien Crazyflie), bisa diubah, dan diberi tanda di HUD.
- **Tanda wajib diuji** (simulasi, bukan asumsi):
  - Stick maju → drone bergerak ke depan badan.
  - Stick kanan → bergerak ke kanan.
  - Yaw kanan → berputar searah jarum jam dilihat dari atas.

  Konvensi firmware: pitch + = hidung naik, dan yaw aplikasi dibalik oleh commander. Pemetaan tanda
  ditentukan dari tes ini.
- **Keyboard:** W/S/A/D untuk pitch/roll, ←/→ untuk yaw, ↑/↓ untuk throttle naik/turun bertahap,
  spasi untuk thrust 0 (juga membuka kunci thrust), R untuk reset.
- **Gamepad:** mode 2, dengan deadzone.
- **HP (`/hp`):** dua joystick sentuh seperti aplikasi ESP-Drone (kiri throttle/yaw, kanan
  roll/pitch). Halaman HP mengirim masukan; tampilan 3D di HP opsional.
- **Paket dan watchdog:**
  - Klien mengirim masukan sekitar 50 Hz selama aktif. Firmware hanya menerima **paket saat ada
    masukan baru**, seperti paket UDP aplikasi.
  - Di antara paket, firmware memakai setpoint terakhir dan menjalankan aturan
    `commanderGetSetpoint`:
    - lewat `COMMANDER_WDT_TIMEOUT_STABILIZE`: diratakan, dan prioritas menjadi disable, sehingga
      paket berikutnya mengunci thrust (`crtpCommanderRpytDecodeSetpoint`);
    - lewat `COMMANDER_WDT_TIMEOUT_SHUTDOWN`: setpoint nol.
  - Nilai timeout dibaca dari `commander.h`; kalau tidak ada, 500/2000 ms.
  - **Waktu watchdog dihitung dalam tik simulasi**, bukan jam dinding, supaya gerak lambat dan jeda
    tidak memicunya.
  - Jalur `run()`/`run_checks.py` tetap mengirim paket setiap tik, jadi perilakunya tidak berubah
    (diuji lewat kesamaan hasil).

### 7.3 Dunia dan tabrakan

- **Ruangan** 6 × 6 × 3 m, lantai z = 0, dan 3 gerbang 0.6 × 0.6 m dengan tiang. Drone mulai diam
  di tengah lantai, di tanah, dengan motor mati.
- **Tabrakan:** bola pembungkus drone (radius sekitar 0.06 m, dari frame 82 mm) dicek terhadap
  dinding, plafon, dan tiang/palang gerbang. Kontak dianggap jatuh (motor dimatikan lewat thrust
  0), drone dibiarkan jatuh ke lantai memakai tanah plant yang sudah ada, lalu reset. Terbalik
  > 120° juga dianggap jatuh, mengikuti batas divergensi `simulate.py`.
- **Melewati gerbang** dihitung dan ditampilkan sebagai skor latihan.

### 7.4 Tampilan

- **Kerangka:** dunia sim (z atas, m) dipetakan ke three.js (y atas) dengan satu fungsi
  `dunia_ke_three`, diuji `node --test`. Mesh STL dalam mm model dipetakan dengan transformasi yang
  sama seperti `mass_props.assembled_meshes` (tray dicerminkan, dudukan kamera + `fc_top`).
- **Prop:** cakram tembus pandang yang berputar menurut ω rotor (dengan efek blur saat cepat),
  warna CCW/CW seperti README.
- **FPV:** kamera virtual di posisi dan tilt kamera asli (`geom.json`), FOV 120° (placeholder,
  bisa diubah).
- **Drone hantu:** salinan tembus pandang di posisi yang sama dengan sudut estimasi firmware.

### 7.5 Rekam, replay, demo

- **Rekaman:** frame 60 Hz (t, posisi, kuaternion, sudut estimasi, ω rotor, dorong, duty,
  v_bus ×2, arus, angin, event, status) ke `sim/live/rekaman/<waktu>.json`. Panjang maksimum
  5 menit per rekaman; setelah itu rekaman berhenti otomatis dengan pesan.
- **Tombol "Ekspor replay"** di viewer memanggil endpoint server. File HTML disimpan di
  `sim/live/rekaman/` dan juga ditawarkan untuk diunduh browser.
- **Ekspor:** satu file `.html` berisi three.js yang di-inline, mesh yang disederhanakan (array
  verteks), dan frame. Target ukuran < 10 MB untuk 60 s.
  - Viewer replay memakai kode tampilan yang **sama** dengan viewer live (modul bersama), hanya
    sumber state-nya beda.
- **Demo:** skenario `Scenario` yang ada (dan beberapa baru) dijalankan lebih cepat dari real-time
  lewat `SimSession`, lalu disimpan sebagai rekaman.

### 7.6 Kejujuran tampilan

Banner di HUD selalu terlihat:
- "Motor: placeholder diskalakan ×1.87 (T/W 2.0)" atau "Motor: placeholder asli, tidak bisa
  melayang".
- "Bantuan ketinggian: ALAT LATIHAN, bukan firmware" (kalau aktif).
- "Sumbu IMU: asumsi datasheet".

Rekaman dan replay ikut membawa banner ini.

### 7.7 Pengujian

- **Python (pytest, di `sim/tests/`):**
  - `SimSession` identik dengan `run()` lama untuk beberapa skenario (state akhir sama persis).
  - Watchdog commander: 500 ms diratakan, 2000 ms mati, kunci thrust.
  - Tanda kendali: stick maju/kanan/yaw kanan menghasilkan gerak yang benar.
  - Tabrakan dengan dinding/gerbang/terbalik.
  - Penghitung gerbang.
  - Protokol server (`tornado.testing`): `init` terkirim, masukan diterapkan, state mengalir,
    event diterapkan.
  - Rekaman → ekspor menghasilkan HTML mandiri yang memuat frame dan tidak merujuk URL luar.
  - Ritme real-time: 5 s simulasi tidak tertinggal lebih dari 5% dari jam dinding.
- **JS (`node --test`, modul murni):** pemetaan stick (deadzone, expo), `dunia_ke_three`, dan
  interpolasi timeline replay.
- **Visual:** dicek dengan browser bawaan aplikasi (screenshot viewer live dan replay) sebelum
  diserahkan.

### 7.8 Susunan folder (usulan)

```
sim/live/
  server.py            tornado: HTTP + WebSocket + thread simulasi
  sesi.py              loop real-time di atas SimSession, masukan, watchdog, dunia, rekaman
  dunia.py             ruangan, gerbang, tabrakan, skor
  ekspor.py            rekaman -> HTML mandiri
  demo.py              skenario demo -> rekaman
  static/
    viewer.html, hp.html
    js/ (scene.js, input.js, hud.js, graf.js, util.js)   modul ES
    vendor/three/      three.js + STLLoader + OrbitControls (versi dipatok)
  rekaman/             rekaman JSON dan HTML ekspor
  tests_js/            tes node --test
```

Cara pakai: `D:\Anaconda\python.exe sim\live\server.py`, lalu buka `http://localhost:8765` di PC atau
`http://<IP-PC>:8765/hp` di HP.

## 8. Keputusan yang diambil Claude (bisa dikoreksi pengguna)

- Default motor **diskalakan ke T/W 2.0** (seperti cek dinamis), dengan sakelar ke placeholder asli.
- Bantuan ketinggian **mati secara default** (latihan harus sesuai drone asli).
- Batas kendali: 30° dan 200°/s, thrust 0–60000.
- Ruangan 6 × 6 × 3 m dengan 3 gerbang.
- FOV FPV 120°.
- Port 8765.
- three.js di-vendor lokal, bukan diambil dari CDN setiap kali.
- Satu simulasi untuk banyak penonton.
- Replay mandiri sebagai satu file HTML.

## 9. Diserahkan ke builder

- Tata letak HUD, warna, dan gaya.
- Posisi gerbang, dan detail ruangan (tekstur, pencahayaan).
- Penyederhanaan mesh untuk ekspor.
- Detail efek blur prop.
- Struktur internal modul JS (asal fungsi murni tetap teruji).
- Pilihan versi three.js (versi stabil yang sudah lama rilis, dipatok persis).

## 10. Lanjutan yang mungkin

- Mendengarkan paket UDP aplikasi ESP-Drone yang asli (perlu hotspot dengan IP drone, 192.168.43.42).
- Tampilan FPV bergaya analog.
- Membandingkan log terbang nyata dengan replay.

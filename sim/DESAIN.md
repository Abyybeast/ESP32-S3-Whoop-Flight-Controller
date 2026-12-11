# Desain: simulasi kestabilan terbang (Python)

Status: **disetujui pengguna** (2026-11-29).

## 1. Maksud dan alasan

Pengguna ingin tahu **sebelum drone dibuat dan diterbangkan** apakah whoop 65 mm ini stabil
dengan firmware ESP-Drone, dan di kondisi apa saja ia mulai bermasalah. Simulasi harus gratis,
tanpa risiko merusak hardware, dan bisa diulang sesering mungkin, misalnya setiap kali berat,
motor, atau gain PID berubah.

Yang membuat simulasi ini berguna adalah **kesetiaan pada drone yang sebenarnya**: geometri dan
massa dari proyek ini, dan **logika pengendali dari kode ESP-Drone itu sendiri**, bukan PID
generik. Hasilnya harus menjawab pertanyaan konkret dalam bentuk daftar cek OK/GAGAL, seperti
`3d/render.ps1`.

## 2. Tujuan

Simulasi menjawab hal-hal berikut untuk drone ini:

1. **Hover dan tenaga:** throttle (duty PWM) saat melayang, rasio dorong/berat, arus, dan
   perkiraan waktu terbang dengan baterai 1S 300 mAh, dengan dan tanpa kamera.
2. **Titik berat:** pergeseran titik berat karena kamera (3.6 g) dan dudukannya di depan-atas,
   ketidakseimbangan beban antar-motor, dan sisa kendali di motor yang paling berat bekerja.
3. **Kestabilan pengendali:**
   - Margin fase dan margin gain untuk loop rate dan loop sudut (roll, pitch, yaw), plus
     bandwidth-nya.
   - Respons langkah: overshoot, waktu menetap, dan osilasi.
4. **Gangguan:** hembusan angin, benturan (lonjakan kecepatan sudut), dan satu motor 10% lebih
   lemah, untuk setiap motor bergiliran.
5. **Baterai:** perilaku dari 4.2 V sampai 3.5 V. Kompensasi tegangan di firmware **mati secara
   default** (`ENABLE_THRUST_BAT_COMPENSATED` dikomentari di `motors.h`). Bandingkan hasilnya
   dengan kompensasi dinyalakan.
6. **Sensor dan arah:**
   - Noise, delay, dan filter IMU sesuai firmware.
   - **Orientasi MPU-6050 di sisi bawah PCB.** Firmware membalik gyro.x dan acc.x untuk board
     S2-Drone. Simulasi harus menunjukkan apakah kode sumbu bawaan langsung membuat drone
     terbalik, dan remap sumbu mana yang benar untuk U3.
   - Konsistensi tanda di seluruh rantai: IMU → estimator → PID → mixer → arah putar prop.
     Arah prop diambil dari README (M1/M3 CCW, M2/M4 CW).
7. **Kepekaan:** seberapa besar kesimpulan berubah kalau parameter yang belum pasti meleset.
   Parameternya: dorong motor ±30%, inersia ±30%, konstanta waktu motor ×0.5–×2, dan delay
   tambahan 0–5 ms. Ditambah sapuan skala gain PID 0.5–2× untuk melihat seberapa jauh dari
   batas tidak stabil.
8. **Kalibrasi dari pengukuran:** kalau nanti pengguna menimbang dorongan motor (timbangan dapur,
   duty vs gram di beberapa tegangan), satu skrip menyetel ulang parameter motor dari CSV itu.

## 3. Bukan tujuan (untuk versi ini)

- Menerbangkan drone secara interaktif (keyboard/gamepad) atau tampilan 3D yang indah. Grafik
  2D sudah cukup.
- Gambar FPV, latensi atau putus-sambung WiFi dari HP.
- CFD atau aerodinamika duct yang rinci. Duct cukup jadi faktor dorong dengan rentang
  ketidakpastian.
- Position hold atau altitude hold. Board tidak punya flow sensor, barometer, atau ToF, jadi
  drone terbang di mode sudut dengan throttle manual.
- Estimator Kalman. Defaultnya complementary (sensfusion6, Mahony), karena tanpa deck.
- Tuning PID otomatis. Sapuan gain menunjukkan rentang aman, tapi tidak memilih gain baru.
- Mengompilasi kode C ESP-Drone asli. Di PC ini tidak ada compiler (lihat bagian 9).
- Monte Carlo acak. Sapuan kepekaan per parameter dulu.

## 4. Anti-tujuan (gagal walaupun "jalan")

- **Memakai PID generik** atau gain karangan, bukan logika dan gain ESP-Drone. Hasilnya
  menyesatkan untuk drone yang sebenarnya.
- **Menyembunyikan ketidakpastian.** Laporan "OK" yang bertumpu pada angka dorong perkiraan
  tanpa diberi tanda. Setiap laporan wajib mencantumkan parameter mana yang masih placeholder.
- **Mengubah file desain** (`drone_fc.kicad_pcb`, `3d/*.scad`, STL). Simulasi hanya membaca.
- Simulasi yang terlalu lambat untuk diulang. Target: seluruh cek < 5 menit di PC ini.

## 5. Batasan

- Windows 11. **Anaconda Python 3.11 di `D:\Anaconda\python.exe`** (sudah ada numpy, scipy,
  matplotlib). Tambahan satu paket: `pip install control` (python-control, pure Python).
  Python KiCad (`D:\KiCad\bin\python.exe`) hanya dipakai untuk mengekspor data PCB, karena tidak
  punya matplotlib.
- Tidak ada MATLAB, WSL/Linux, atau compiler C.
- Bahasa dokumen, komentar, dan laporan: Indonesia.
- **Sumber firmware dikunci ke commit ESP-Drone `9d5a4f85199ea056f40472b2248e10dcb6988b5c`**
  (master, 2026-10-26).
  - 13 file sumber yang relevan (±128 KB) sudah dibaca di scratchpad. Kalau desain ini disetujui,
    file-file itu disalin ke `sim/ref/esp-drone/` sebagai acuan baca-saja.
  - Ditambah beberapa file yang dibutuhkan untuk terjemahan, diunduh dari commit yang sama
    (raw.githubusercontent.com, total < 300 KB): `stabilizer_types.h` (laju loop),
    `filter.c/.h` (lpf2p), `sensfusion6.h`, `estimator_complementary.c` (cara estimator memakai
    sensfusion6 dan tanda sudutnya), `crtp_commander_rpyt.c` (cara perintah aplikasi HP diubah
    jadi setpoint, termasuk tanda yaw), dan `attitude_controller.h`. Kalau terjemahan butuh file
    lain, ambil dari commit yang sama dan catat di `sim/ref/esp-drone/SUMBER.md`.
  - Clone penuh (±47 MB) baru diperlukan nanti untuk pekerjaan firmware (TODO 10).

## 6. Pendekatan yang dipertimbangkan

| | Pendekatan | Kelebihan | Kekurangan |
|---|---|---|---|
| **A (dipilih)** | Simulator Python khusus drone ini, dengan pengendali ESP-Drone diterjemahkan baris per baris | Jalan di Anaconda yang sudah ada; gain dan logikanya dari firmware yang akan dipakai; motor brushed + baterai dimodelkan dari tegangan; mudah dijadikan daftar cek | Aerodinamika disederhanakan; terjemahan bisa meleset dari C (dimitigasi dengan uji per modul dan acuan baris) |
| B | gym-pybullet-drones (model Crazyflie, parameter diganti) | Sudah jadi, ada 3D, ground effect, downwash | Pengendali tiruan Python versi lain; motor berbasis RPM, bukan PWM/tegangan; PyBullet di Windows perlu conda-forge |
| C | CrazySim (firmware Crazyflie asli SITL + Gazebo) | Kode C sungguhan | Perlu WSL2 + Ubuntu + Gazebo (beberapa GB); kodenya Crazyflie, bukan fork ESP-Drone |
| — | PX4/ArduPilot + Gazebo | Ekosistem besar | Menguji firmware lain; PX4 tidak jalan di ESP32, port ArduPilot ESP32 masih eksperimental; perlu Linux |
| — | MATLAB Simscape | Alat analisis kontrol yang kuat | Berbayar dan tidak terpasang; pengendali harus dibangun ulang di Simulink |

**Dipilih pengguna: A** (2026-11-29).

## 7. Yang sudah diketahui dari sumber ESP-Drone (commit di atas)

Target build: `CONFIG_TARGET_ESP32_S2_DRONE_V1_2` (config.h mengizinkan ESP32-S3).

- **Gain PID untuk target ini** (`pid.h`):

  | Loop | Kp | Ki | Kd | Batas integral |
  |---|---|---|---|---|
  | Roll/pitch rate | 190 | 440 | 2.6 | 33.3 |
  | Yaw rate | 120 | 16.7 | 0 | 166.7 |
  | Roll/pitch sudut | 5.3 | 2.5 | 0 | 20 |
  | Yaw sudut | 6.0 | 1.0 | 0.35 | 360 |

- **Struktur loop:**
  - Pengendali kaskade (`controller_pid.c`): loop sudut menghasilkan rate yang diinginkan, lalu
    loop rate menghasilkan perintah roll/pitch/yaw.
  - Loop rate memakai `gyro.x, -gyro.y, gyro.z`, jadi tanda pitch dibalik.
  - Thrust dibagi kompensasi kemiringan.
  - Laju loop dari `RATE_MAIN_LOOP`, `ATTITUDE_RATE`, dan `POSITION_RATE`. Definisinya ada di
    `stabilizer_types.h`; builder ambil nilainya dari sana (kemungkinan 1000/500/100 Hz).
- **Mixer** (`power_distribution_stock.c`, `QUAD_FORMATION_X`): `r = roll/2`, `p = pitch/2`.
  - m1 = T − r + p + y
  - m2 = T − r − p − y
  - m3 = T + r − p + y
  - m4 = T + r + p − y

  Hasilnya di-clamp ke uint16, dengan idle thrust 0.
- **Motor** (`motors.c/.h`):
  - PWM LEDC 8 bit pada 15 kHz. Duty sebanding dengan perintah 16 bit, lalu dipotong ke 8 bit.
  - Kalau kompensasi baterai aktif, perintah ditafsirkan sebagai gram (65536 ↔ 40 g), dikonversi
    ke volt dengan kurva `-0.0006239·t² + 0.088·t` (kurva motor Crazyflie), lalu dibagi
    tegangan baterai.
- **Sensor** (`sensors_mpu6050_hm5883L_ms5611.c`):
  - Gyro ±2000 °/s dan akselerometer ±16 g.
  - DLPF MPU-6050 42 Hz untuk target ini.
  - Filter `lpf2p` di 1000 Hz: gyro 80 Hz, akselerometer 30 Hz.
  - Bias gyro dari 1024 sampel saat diam.
  - **gyro.x dan acc.x dinegasikan** untuk semua target selain ESPlane V1.
- **Estimator:** `sensfusion6.c` Mahony, twoKp = 0.8, twoKi = 0.002.

## 8. Desain

### 8.1 Bentuk keluaran

Satu perintah menjalankan semua cek:

```
D:\Anaconda\python.exe sim\run_checks.py            # semua cek
D:\Anaconda\python.exe sim\run_checks.py hover gust # sebagian
```

Keluarannya:
- Ringkasan di konsol: satu baris per cek dengan status OK/GAGAL/INFO dan angka utamanya.
- `sim/hasil/laporan.md`: tabel cek, ambang batas, angka, dan grafik PNG di `sim/hasil/`.
- Bagian "Parameter belum pasti" di laporan, yaitu daftar parameter placeholder beserta
  sumbernya.

### 8.2 Model fisika

- **Benda kaku 6 derajat kebebasan** dengan kuaternion. Massa, titik berat, dan tensor inersia
  dihitung dari:
  - STL `3d/stl/frame.stl`, `tray.stl`, dan `cam_mount.stl`, diskalakan ke berat yang tercatat
    (5.7 / 1.2 / 0.9 g).
  - Massa tergumpal untuk FC, U1, motor, prop, baterai (kotak 12×45×7 di posisi tray), kamera
    (kotak di posisi dari `drone.scad`), dan kabel.

  Posisi diambil dari `drone.scad` dan `pcb_data.scad`. Massa yang belum ditimbang diberi
  rentang.
  - **Cek dulu apakah STL di `3d/stl/` diekspor di posisi rakit atau posisi cetak.** Bandingkan
    bounding box-nya dengan `drone.scad`. Kalau posisi cetak, ekspor STL posisi rakit lewat
    OpenSCAD (`D:\OpenSCAD\openscad.com`) dari **salinan** `drone.scad` ke `sim/data/`. File di
    `3d/` tidak diubah.
- **Konfigurasi default = drone lengkap dengan kamera dan dudukannya**, yaitu yang akan dirakit.
  `check_massa` dan `check_hover` juga dijalankan tanpa kamera sebagai pembanding.
- **Motor brushed per motor:**
  - Duty × V_baterai → V_motor.
  - Arus: `i = (V − Ke·ω)/R`, dengan tambahan Rds_on AO3400A dan kabel.
  - `J·dω/dt = Kt·i − kq·ω² − gesekan`.
  - Dorong: `T = kt·ω² · faktor_duct`.
  - Reaksi torsi yaw dari `kq·ω²` dan `J·dω/dt`.
- **Baterai 1S:** OCV(SoC) LiPo + hambatan dalam, dan SoC berkurang menurut arus total.
  Tegangannya turun saat motor menarik arus besar.
- **Aerodinamika sederhana:**
  - Drag rotor linear terhadap kecepatan.
  - Drag badan kuadratik.
  - Ground effect Cheeseman–Bennett untuk lepas landas.
- **Angin:** konstan, hembusan 1−cos, dan turbulensi acak terfilter.
- **Kerangka acuan:**
  - Badan simulasi = konvensi Crazyflie (x depan, y kiri, z atas), karena itu yang dipakai
    firmware.
  - Model 3D: X kanan, Y depan, Z atas.
  - PCB KiCad: x kanan, y ke bawah gambar = ke belakang drone, pusat (100, 100).

  Konversi antar-kerangka ditulis eksplisit dan diuji.
- **Urutan motor:** M1 depan-kanan (J2), M2 belakang-kanan (J3), M3 belakang-kiri (J4),
  M4 depan-kiri (J5). Arah putar sesuai README.

### 8.3 Model sensor

- MPU-6050 di posisi dan orientasi U3 yang sebenarnya, yaitu sisi bawah dengan rotasinya.
  Datanya diekspor dari PCB oleh skrip kecil dengan Python KiCad ke `sim/data/pcb_imu.json`.
- Keluarannya pembacaan **mentah dalam kerangka chip**, termasuk percepatan akibat jarak U3 dari
  titik berat.
- Noise density dan bias dari datasheet, kuantisasi sesuai rentang, DLPF 42 Hz beserta delay-nya.
- Getaran motor opsional: sinus di frekuensi putaran rotor dengan amplitudo parameter, karena
  besar aslinya belum diketahui.

### 8.4 Terjemahan firmware (`sim/firmware/`)

- Satu file Python per file C:
  - `pid.c`
  - `attitude_pid_controller.c`
  - `controller_pid.c`
  - `power_distribution_stock.c`
  - `motors.c` (bagian ratio dan PWM)
  - `sensfusion6.c` dan `estimator_complementary.c`
  - pemrosesan sensor dari `sensors_mpu6050...c` (bias, remap sumbu, lpf2p)
  - `filter.c` (lpf2p)
  - `crtp_commander_rpyt.c` (bagian konversi perintah ke setpoint mode sudut)
- Setiap fungsi diberi rujukan file dan nomor baris di commit yang dikunci.
- **Gain dan konstanta dibaca dari `sim/ref/esp-drone/*.h`** oleh parser `#define` kecil, bukan
  disalin. Parser gagal keras kalau ada nama yang tidak ditemukan. Dengan begitu, kalau nanti
  gain di firmware diubah, cukup ganti file acuannya.
- Remap sumbu IMU adalah parameter. "Bawaan firmware" menjadi salah satu pilihan yang diuji.
- Dijalankan pada laju loop firmware, dengan penjadwalan `RATE_DO_EXECUTE` yang sama.
- **Pilot uji:** skrip setpoint (roll/pitch/yaw-rate/thrust) seperti perintah dari aplikasi HP.
  Untuk cek yang butuh melayang, ada "pembantu ketinggian" sederhana yang berperan sebagai jempol
  pilot. Pembantu ini diberi label jelas sebagai bagian alat uji, bukan firmware.

### 8.5 Analisis linear (`sim/linear.py`)

- Linearisasi numerik model lengkap (fisika + firmware + filter, waktu diskrit pada laju loop)
  di titik hover.
- Loop diputus di masukan mixer per sumbu, lalu dihitung margin gain, margin fase, frekuensi
  crossover, dan Bode. Dikerjakan dengan python-control dalam waktu diskrit, sehingga delay
  sampling ikut terhitung.
- Hasil dicocokkan dengan simulasi waktu: respons langkah kecil harus sesuai dengan prediksi
  linear.

### 8.6 Daftar cek dan ambang awal

Ambang di bawah adalah **usulan Claude**, bisa diubah di satu file konfigurasi.

| Cek | Yang diuji | Ambang lulus |
|---|---|---|
| `check_massa` | Massa total, titik berat, inersia | INFO; titik berat dicetak relatif ke pusat motor |
| `check_hover` | Duty hover, dorong/berat, arus, waktu terbang | Duty hover ≤ 60% di 3.7 V; dorong/berat ≥ 2.0 di 3.7 V dan ≥ 1.6 di 3.5 V |
| `check_beban_motor` | Selisih beban motor karena titik berat | Motor terberat ≤ 10% di atas rata-rata |
| `check_arah` | Tanda di seluruh rantai: gangguan + di tiap sumbu dikoreksi. Arah putar prop yang **dibutuhkan** mixer yaw dibandingkan dengan arah di README/`drone.scad` (README sendiri minta dicocokkan dengan dokumentasi ESP-Drone) | Semua sumbu terkoreksi. Kalau arah prop README tidak cocok dengan mixer: GAGAL, dan laporan menyebut arah yang benar per motor |
| `check_imu_orientasi` | Remap sumbu bawaan firmware vs remap yang benar untuk U3 di sisi bawah | Remap benar lulus; hasil remap bawaan dilaporkan, dan perubahan kode yang perlu ditulis |
| `check_margin` | Margin loop rate dan sudut, untuk roll, pitch, dan yaw | Margin fase ≥ 45°, margin gain ≥ 6 dB |
| `check_langkah` | Langkah sudut 20° (roll/pitch), yaw rate 180 °/s | Overshoot ≤ 20%, menetap 2% ≤ 0.5 s, saturasi motor ≤ 50 ms |
| `check_hembusan` | Hembusan 3 m/s 1−cos selama 0.5 s, dari depan dan samping | Kemiringan maks ≤ 30°, pulih ≤ 1 s |
| `check_benturan` | Lonjakan kecepatan sudut 500 °/s di roll dan pitch | Pulih ≤ 0.5 s tanpa terbalik |
| `check_motor_lemah` | Tiap motor bergiliran 10% lebih lemah | Tetap stabil, galat sudut tunak ≤ 2°, yaw tertahan |
| `check_baterai` | Sapuan 4.2 → 3.5 V, kompensasi mati vs nyala | Stabil di seluruh rentang; margin per tegangan dilaporkan |
| `check_kepekaan` | Dorong, inersia, konstanta waktu motor, delay | INFO: tabel margin; tandai kombinasi yang gagal |
| `check_sapuan_gain` | Skala gain PID 0.5–2× | INFO: batas stabil dan jaraknya dari gain default |
| `check_getaran` (opsional) | Getaran motor → noise perintah motor | INFO |
| `check_lepas_landas` (opsional) | Ground effect saat lepas landas | INFO |

### 8.7 Kalibrasi motor (`sim/fit_motor.py`)

- Masukan: CSV hasil timbangan pengguna dengan kolom `tegangan, duty, gram` (dan `arus` kalau
  ada).
- Skrip menyetel R, Ke/Kt, kt, dan kq, lalu menulis `sim/data/motor_fit.json`.
- `run_checks.py` memakai file itu kalau ada. Laporan menyebut apakah parameter motor berasal dari
  pengukuran atau masih placeholder.
- Cara mengukurnya ditulis singkat di laporan: motor + prop dipasang terbalik di atas timbangan,
  lalu duty dinaikkan bertahap.

### 8.8 Susunan folder (usulan)

```
sim/
  DESAIN.md            dokumen ini
  run_checks.py        menjalankan cek, menulis laporan
  params.py            parameter fisik: nilai, rentang, sumber, status (ukur/datasheet/placeholder)
  config_cek.py        ambang cek
  mass_props.py        massa, titik berat, inersia dari STL + massa tergumpal
  physics.py           benda kaku, motor, baterai, aero, angin
  sensors.py           model MPU-6050
  firmware/            terjemahan ESP-Drone + parser #define
  linear.py            linearisasi dan margin
  checks.py            definisi cek
  fit_motor.py         kalibrasi motor dari CSV
  export_pcb.py        (Python KiCad) posisi/orientasi U3, U1, J2-J5 ke data/pcb_imu.json
  ref/esp-drone/       13 file C/H acuan, commit 9d5a4f8 (baca saja)
  data/                JSON hasil ekspor dan kalibrasi
  hasil/               laporan.md dan grafik PNG
  tests/               uji unit (konversi kerangka, modul firmware, fisika dasar)
```

### 8.9 Parameter awal (placeholder, semuanya diberi rentang)

| Parameter | Nilai awal | Keterangan |
|---|---|---|
| Massa total | ±30–35 g | Dihitung `mass_props.py` dari rincian; kamera termasuk |
| Motor | coreless 7×16 mm (0716) | CLAUDE.md menyebut 0702/0802, model 3D 0716/0720. Placeholder sampai motornya dipastikan |
| Dorong maks per motor | Diturunkan dari data motor/prop perkiraan, dengan rentang ±30% | Angka paling menentukan; diganti hasil `fit_motor.py` |
| Baterai | 1S 300 mAh, hambatan dalam ~0.15 Ω (rentang 0.08–0.3) | Placeholder |
| Faktor duct | 1.0 (rentang 0.9–1.2) | Placeholder |
| Noise IMU | Dari datasheet MPU-6050 | Datasheet |

## 9. Keputusan yang diambil Claude (bisa dikoreksi pengguna)

- Lokasi proyek `sim/` dan susunan foldernya.
- Python Anaconda sebagai interpreter, ditambah `python-control`.
- Ambang lulus di bagian 8.6.
- Konfigurasi default dengan kamera.
- Gain dibaca dari header firmware, bukan disalin.
- Hanya file sumber yang diperlukan yang diunduh (bukan clone penuh).
- Tidak ada tuning otomatis, mode terbang interaktif, atau tampilan 3D di versi ini.
- Motor placeholder 0716 sampai motor sebenarnya dipastikan.

## 10. Diserahkan ke builder

- Metode integrasi (misalnya RK4 dengan sub-langkah di dalam satu tik 1 kHz) dan struktur kode
  internal.
- Bentuk persis turbulensi dan hembusan, selama sesuai bagian 8.6.
- Cara linearisasi numerik, asalkan diverifikasi terhadap simulasi waktu.
- Gaya grafik dan tata letak laporan.
- Kerangka uji (pytest atau unittest).
- Nilai rinci placeholder, asal setiap angka diberi sumber dan rentang di `params.py`.

## 11. Lanjutan yang mungkin (di luar versi ini)

- Memasang compiler (misalnya MinGW lewat conda) lalu mengompilasi file C ESP-Drone asli sebagai
  DLL, untuk mencocokkan terjemahan Python dengan C.
- Monte Carlo, latensi WiFi, dan tampilan 3D.
- Setelah drone jadi: membandingkan log terbang nyata (ESP-Drone bisa mengirim log) dengan
  simulasi.

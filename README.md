# Drone FC ESP32-S3: Brushed Whoop 1S (Rev A)

Flight controller untuk mini drone 65 mm dengan motor brushed (0702/0802/0716), baterai LiPo 1S, dan kontrol lewat WiFi.

## Isi folder

| File | Isi |
|---|---|
| `drone_fc.kicad_pro` | Proyek KiCad, sudah termasuk net class dan aturan desain JLCPCB 4 layer |
| `drone_fc.kicad_sch` | Skematik lengkap: 70 komponen, 49 net |
| `drone_fc.kicad_pcb` | Board 29×29 mm dengan 4 layer (stackup 1.0 mm, ENIG), lubang mounting 25.5 mm, keepout antena, dan pour GND/VBAT |
| `drone.kicad_sym` + `sym-lib-table` | Library simbol proyek |
| `drone.pretty` + `fp-lib-table` | Library footprint proyek (pad solder J1–J5 dan J10) |
| `BOM_drone_fc.csv` | Daftar komponen. Nomor LCSC-nya sudah terisi dan dicek |
| `produksi/` | File order JLCPCB: `drone_fc_gerber_jlcpcb.zip`, `BOM_JLCPCB.csv`, `CPL_JLCPCB.csv`. Lihat bagian *Order ke JLCPCB* |
| `generator/` | Script Python pembuat file-file di atas, kalau desain mau diubah lewat kode |
| `riwayat_perbaikan/` | Script `fix_*.py` yang pernah dipakai untuk memperbaiki board. Semuanya sudah diterapkan; disimpan hanya sebagai catatan |
| `drone_fc-backups/` | Salinan board/skematik sebelum tiap perbaikan (`*.sebelum-*`) |
| `3d/` | Model 3D drone lengkap di OpenSCAD dan STL frame untuk dicetak. Lihat bagian *Model 3D drone* |
| `sim/` | Simulasi kestabilan terbang (Python): fisika drone + terjemahan firmware ESP-Drone. Lihat bagian *Simulasi kestabilan*. `sim/live/` adalah simulator yang bisa diterbangkan dari browser; lihat *Simulator terbang* |

## Ringkasan rangkaian

| Blok | Komponen | Keterangan |
|---|---|---|
| MCU | ESP32-S3-MINI-1-N8 | Antena PCB di tepi depan board. Versi tanpa PSRAM, jadi semua IO bebas dipakai |
| IMU | MPU-6050 di I2C0 (IO11 SDA, IO10 SCL, INT di IO12) | Alamat 0x68 |
| 3.3 V | TPS63001 buck-boost, output tetap 3.3 V | Arus sampai 800 mA dalam mode boost (VIN > 2.4 V). FB disambung langsung ke VOUT, jadi tanpa resistor pembagi. VINA (catu bagian kontrol) lewat filter RC R29 100 Ω + C18 100 nF seperti aplikasi tipikal TI. Footprint `Texas_DRC0010J` sudah ada di library KiCad |
| Jalur daya | USB → B5819W → VSYS; baterai → PMOS DMG2305UX (ideal diode) → VSYS | Saat USB dicolok, baterai tidak ikut terisi dari USB. Motor hanya mendapat daya dari baterai |
| Motor | 4× AO3400A low-side + gate 47 Ω + pulldown 10k + flyback B5819W | Kabel motor disolder ke pad J2–J5 di sisi bawah (pad 1 "+" = VBAT) |
| Baterai | VBAT/2 (100k/100k) ke IO2 | |
| USB | USB-C (CC 5.1k) + ESD USBLC6-2SC6 ke IO19/IO20 | USB bawaan ESP32-S3, tanpa chip USB-UART |
| Lain-lain | LED R/G/B (IO8/IO9/IO7; resistor 1k/330/330 Ω), tombol RESET dan BOOT, pad buzzer (IO39/IO38), UART0, header ekspansi 1.27 mm | Header ekspansi: I2C1 IO40/41, SPI IO34–37, EXT IO1. Cocok untuk deck PMW3901 + VL53L1X |

Pin GPIO mengikuti **ESP32-S2-Drone V1.2** milik ESP-Drone, jadi konfigurasi firmware-nya sudah mendekati.

Urutan motor mengikuti ESP-Drone/Crazyflie:
- M1 depan-kanan (J2)
- M2 belakang-kanan (J3)
- M3 belakang-kiri (J4)
- M4 depan-kiri (J5)

## Langkah di KiCad (versi 9)

Board sudah ditempatkan, dirouting, dan lolos DRC: 0 error, 0 sambungan terbuka, dan skematik cocok dengan PCB. Sebelum order:

1. **Buka** `drone_fc.kicad_pro`. Library simbol (`drone.kicad_sym`) dan footprint proyek (`drone.pretty`) sudah terdaftar di `sym-lib-table` dan `fp-lib-table`.
2. **Lihat board dan 3D viewer** (Alt+3) sekali. Semua perubahan dibuat lewat script, jadi board belum pernah dicek visual di GUI.
3. **Isi ulang zona** (tekan B), lalu **Inspect → Design Rules Checker**. Yang diharapkan: 0 error dan 0 unconnected. Lima peringatan silkscreen itu wajar: garis silk USB-C dan antena ESP32 melewati tepi board karena keduanya sengaja menjorok keluar, dan satu garis silk D5 dipotong otomatis oleh mask.
4. Footprint U1 memakai `RF_Module:ESP32-S2-MINI-1` karena KiCad 9 belum punya ESP32-S3-MINI-1. Pad dan nomor pinnya sudah dicocokkan dengan datasheet S3-MINI-1 v1.7 dan hasilnya sama.
5. Kalau skematik dibuat ulang lewat `generator/`, jalankan **Tools → Update PCB from Schematic (F8)** dengan opsi re-link by reference.

## Panduan routing

**Stackup**
- F.Cu: sinyal dan pour GND
- In1.Cu: GND solid. Jangan dipotong
- In2.Cu: pour VBAT, sebagai jalur arus motor
- B.Cu: sinyal dan pour GND

**Arus motor (sekitar 6 A total)**
- Pad VBAT di J1 disambung ke In2 dengan minimal 6 via 0.6/0.3, dan pad GND ke In1 dengan jumlah via yang sama.
- Jalur M*_NEG dari konektor ke drain MOSFET dan anoda dioda dibuat lebar minimal 0.5 mm (net class *Motor*) dan sependek mungkin.
- Source tiap MOSFET disambung ke GND dengan minimal 3 via.
- Kapasitor C1 dan C2 diletakkan sedekat mungkin dengan J1.

**Buck-boost**
- C4/C5 rapat di pin VIN–GND U2.
- L1 menempel ke pin L1/L2 dengan jalur pendek dan lebar.
- C6/C7 rapat di VOUT.
- Pin FB disambung ke VOUT dari titik C6/C7, dan jalurnya dijauhkan dari L1.
- Pad bawah (EP) U2 disambung ke GND dengan beberapa via.
- Beri via GND di sekitar U2.

**IMU**
- Jangan ada jalur atau via di F.Cu tepat di atas U3.
- Kapasitor C12–C16 rapat di pinnya.
- Jalur I2C dibuat pendek.
- Jalur motor (M*_NEG) dijauhkan dari area IMU.

**Antena**
- Area bertanda keepout harus kosong di semua layer, termasuk pour.
- Usahakan juga tidak ada logam (frame, baterai) tepat di bawah antena.

**USB**
- D+ dan D- dirouting berdampingan sebagai diff pair (net USB_D_P/N).
- U4 diletakkan dekat konektor.

**Lebar jalur**
- Sinyal: 0.15 mm
- +3V3: 0.3 mm
- Via standar: 0.45/0.2 mm, sesuai kemampuan JLCPCB 4 layer

## Firmware: ESP-Drone

1. Clone `github.com/espressif/esp-drone`, lalu `idf.py set-target esp32s3`.
2. Di `menuconfig`, pilih pin map yang sama dengan ESP32-S2-Drone V1.2, dan pilih tipe motor sesuai motor yang dipakai.
3. **Sesuaikan orientasi IMU.** Di board ini U3 berada di **sisi bawah**, jadi sensor terbalik. Perubahan di bawah diturunkan dari posisi pad U3 di PCB ditambah konvensi sumbu datasheet MPU-6050 (pin 1 kiri-atas, +X kanan, +Y atas). Konvensi datasheet itu belum dicek ulang ke PDF. Simulasi (`sim/`, cek `check_imu_orientasi`) memastikan rantai tanda firmware dengan asumsi itu: kode sumbu bawaan ESP-Drone membuat drone langsung tidak stabil, dan perubahan ini stabil. Yang perlu diubah: **tanda Y dan Z** (gyro dan akselerometer) di `components/core/crazyflie/hal/src/sensors_mpu6050_hm5883L_ms5611.c`, langkah 2.4. Langkah 2.1 (urutan baca buffer) dibiarkan. Baris pengganti untuk cabang non-ESPLANE:
   ```c
   sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;   // sama seperti asli
   sensorData.gyro.y = -(gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;   // dulu tanpa tanda minus
   sensorData.gyro.z = -(gyroRaw.z - gyroBias.z) * SENSORS_DEG_PER_LSB_CFG;   // dulu tanpa tanda minus
   accScaled.x = -(accelRaw.x) * SENSORS_G_PER_LSB_CFG / accScale;            // sama seperti asli
   accScaled.y = -(accelRaw.y) * SENSORS_G_PER_LSB_CFG / accScale;            // dulu tanpa tanda minus
   accScaled.z = -(accelRaw.z) * SENSORS_G_PER_LSB_CFG / accScale;            // dulu tanpa tanda minus
   ```
   **Uji meja wajib sebelum terbang** (tanpa prop, lihat log sudut di aplikasi):
   - Sisi kanan diturunkan → roll bertambah positif.
   - Hidung dinaikkan → pitch bertambah positif.
   - Diputar berlawanan jarum jam dilihat dari atas → yaw bertambah.

   Kalau ada yang terbalik, konvensi datasheet berbeda dari asumsi. Balik tanda sumbu itu, lalu jalankan ulang simulasi.
4. Flash lewat USB-C. Tahan BOOT, tekan RESET, lalu lepas BOOT. Kedua tombol ada di sisi atas, di tepi kanan. **Tombol atas (berlabel "RST") = RESET, tombol bawah = BOOT.** Label BOOT tidak muat di silkscreen.
5. Kontrol pakai aplikasi ESP-Drone di HP. Hubungkan HP ke WiFi yang dipancarkan drone.

## Kamera FPV

Board ini menyediakan pad daya kamera **J10 "CAM"** di sisi atas depan-kiri, dekat lubang mounting kiri depan. Pad "+" tersambung ke VBAT dan pad "−" ke GND.

**Kamera yang disarankan:** kamera AIO analog 5.8 GHz 25 mW untuk whoop 1S, yaitu kamera dan pemancar video jadi satu, cukup 2 kabel. Contohnya BETAFPV H01 (2.9–5.5 V, 3.6 g) atau Caddx Beetle V1 (2.5–5.5 V, sekitar 3 g). Jenis ini mudah dicari, ringan, dan bisa langsung memakai tegangan baterai 1S.
- **Pemasangan:** solder kabel merah kamera ke "+" dan kabel hitam ke "−". Kamera duduk di dudukan cetak 3D di atas modul ESP32, di antara kedua prop depan, menghadap ke depan dengan tilt 20°. Lihat "Dudukan kamera FPV" di bagian Model 3D.
- **Video tidak lewat ESP32.** Video dilihat lewat goggle atau receiver 5.8 GHz, sedangkan kontrol tetap lewat WiFi 2.4 GHz dari HP. Karena bandnya berbeda, keduanya tidak saling mengganggu.
- **Kalau muncul garis-garis di video akibat derau motor brushed,** pasang kapasitor elektrolit 100–220 µF 6.3 V (atau ferrite bead) di ujung kabel kamera.
- **Daya:** kamera AIO menarik sekitar 150–300 mA dari baterai, jauh di bawah arus satu motor. J10 disambung ke via VBAT yang sama dengan jalur motor M4.
- **Dudukan kamera sudah ada** (`3d/stl/cam_mount.stl`, dicetak terpisah dari frame, 2026-11-29).

## Model 3D drone (OpenSCAD)

| File di `3d/` | Isi |
|---|---|
| `drone.scad` | Model utama: frame whoop 65 mm, tray baterai, motor, prop, baterai, kabel, FC, serta kamera FPV dan dudukannya. Tampilan dipilih lewat variabel `part` |
| `fc_pcb.scad` | Model PCB FC, dibangun dari `pcb_data.scad` |
| `pcb_data.scad` | Outline, lubang, dan badan 70 komponen dari `drone_fc.kicad_pcb`. Dibuat oleh `generator/gen_scad.py`, jangan diedit manual |
| `render.ps1` | Membuat ulang data PCB, gambar, STL, dan cek tabrakan |
| `stl/frame.stl`, `stl/tray.stl`, `stl/cam_mount.stl` | Siap cetak, sudah dalam orientasi cetak |
| `render/*.png` | Gambar dari depan, bawah, atas, samping, terurai, dan close-up kamera (`kamera.png`, `kamera_samping.png`) |

Setelah PCB diubah, jalankan `powershell -ExecutionPolicy Bypass -File 3d\render.ps1`. Ketujuh cek tabrakan harus tampil "OK":
- `check_prop_fc`, `check_frame_fc`, `check_prop_frame`, `check_battery`: frame, FC, prop, dan baterai.
- `check_prop_camera`: sapuan prop × kamera, dudukan, kabel kamera, dan kepala sekrup depan.
- `check_camera_fc`: kamera dan dudukan × FC (termasuk header J7–J9 kalau dipasang), frame, dan jalur colokan USB-C.
- `check_camera_antenna`: kamera, dudukan, dan kabel × ruang di atas area antena ESP32 (mulai 1 mm di belakang awal area antena) dan di depan ujung antena.

**Ukuran utama**
- Wheelbase 65 mm, prop 31 mm 4 bilah, duct diameter dalam 33 mm dengan dinding 0.8 mm.
- Frame 82 × 82 × 11.1 mm. Beratnya sekitar 5.7 g PLA, ditambah tray sekitar 1.2 g dan dudukan kamera sekitar 0.9 g (kamera AIO sendiri sekitar 3.6 g).
- FC duduk di 4 tiang setinggi 2.8 mm. Sekrup M1.4 self-tapping masuk dari atas ke lubang pilot 1.1 mm. Tray baterai dibaut dari bawah ke tiang yang sama.
- Pod motor untuk motor coreless 7 mm, dengan bore 6.9 mm (press-fit) dan celah jepit.

**Kenapa susunannya begini**
- Lubang mounting 25.5 mm hanya berjarak 14.5 mm dari sumbu motor, sedangkan jari-jari prop 15.5 mm. Karena itu FC harus berada di bawah bidang prop, dan dinding duct sisi dalam dipotong di area FC.
- Bilah prop lewat 0.8 mm di atas modul ESP32 (setinggi 2.4 mm).
- J1–J5 berupa pad solder di sisi bawah (opsi C). Tinggi FC sekarang dibatasi oleh dioda SOD-123 D12/D13 di atas palang belakang. Frame tidak punya material di bawah kelima pad, supaya kabel leluasa keluar.
- Jalur colokan USB-C dari kiri dibiarkan terbuka.

**Opsi menurunkan FC (dihitung 2026-11-28; opsi C sudah diterapkan ke PCB)**

Dulu tinggi FC ditentukan oleh konektor di sisi bawah. Keempat cek tabrakan lolos untuk semua opsi berikut (lihat `render/perbandingan_konektor.png`).

| Opsi | J1 baterai | J2–J5 motor | FC di atas alas | Tinggi frame | Frame (PLA) |
|---|---|---|---|---|---|
| A, desain lama | PH tegak | PicoBlade 53398 tegak | 9.5 mm | 17.8 mm | 7.9 g |
| B | PH masuk-samping S2B-PH-SM4-TB | PicoBlade 53261 masuk-samping | 7.0 mm | 15.3 mm | 7.1 g |
| B2 | pigtail disolder | PicoBlade 53261 masuk-samping | 4.9 mm | 13.2 mm | 6.5 g |
| **C, dipakai** | pigtail disolder | kabel motor disolder | 2.8 mm | 11.1 mm | 5.7 g |

Catatan:
- Tinggi PH masuk-samping (5.5 mm) diambil dari listing JLCPCB, belum dari gambar JST. Tinggi PicoBlade 53261 (3.4 mm) dari model KiCad.
- Badan 53261 lebih dalam daripada 53398, dan plug-nya keluar ke samping. Ini belum dimodelkan.
- Untuk opsi C, `fc_z` diatur oleh dioda SOD-123 D12/D13 yang berada di atas palang belakang.

**Cara cetak**
- `frame.stl`: alas menempel di bed, tanpa support. Pakai nozzle 0.4 mm, layer 0.12–0.16 mm, 2 perimeter. PETG atau PLA+ lebih tahan benturan daripada PLA biasa.
- `tray.stl` sudah dibalik. Bibir penahan baterai dibuat miring 45°, jadi juga tanpa support.
- `cam_mount.stl` dicetak seperti terpasang, kaki di bed, tanpa support:
  - dinding dan kaki duduk langsung di bed;
  - palang alas kamera adalah jembatan sekitar 16 mm antar-dinding;
  - lengkungan di atas tombol dan R6 adalah jembatan ≤ 3.5 mm;
  - sisi yang menggantung paling miring 20° dari tegak.

  Pakai PETG atau TPU 95A. Kalau TPU, `cam_fit` boleh diturunkan ke 0 supaya kamera terjepit.

**Dudukan kamera FPV (2026-11-29)**

Dudukan dicetak terpisah dari frame. Kakinya dijepit oleh 2 sekrup FC depan, dan kedua dinding sampingnya berdiri di PCB di kiri dan kanan modul ESP32.

*Kenapa kamera duduk di atas modul ESP32:*
- Di garis motor depan (Y = +23), celah antara sapuan kedua prop depan hanya 14.4 mm, dan celah antar-duct depan malah hanya 9.8 mm. Kamera AIO selebar 14.8 mm tidak bisa lewat di bidang prop di situ.
- Ruang antar-prop yang cukup lebar baru ada lebih ke belakang, di atas FC. Jadi kamera ditaruh di atas shield modul ESP32, **di belakang area antena**.
- Kamera dipusatkan di atas modul (X = +2.5 mm, sedikit ke kanan dari garis tengah). Dengan begitu kedua dinding bisa turun sampai PCB di samping modul, dan dudukan bisa dicetak tanpa support. Geseran 2.5 mm ini tidak terasa di gambar FPV maupun di titik berat.

*Posisi dan jarak (nilai default):*
- **Tilt 20°**, hidung ke atas. Ubah lewat `cam_tilt` lalu cetak ulang dudukan; tinggi kamera menyesuaikan otomatis.
- Tepi bawah muka depan kamera ada di Y +10.5, Z 12.1 mm dari alas frame. Puncak kamera di Z 23.8 mm, jadi tinggi drone dari dasar motor sampai puncak kamera sekitar 34 mm (tanpa antena VTX).
- **Antena ESP32:** area antena mulai di Y +14.25. Badan kamera berada 3.75 mm di belakang garis itu, titik lensa paling depan 1.9 mm di belakangnya, dan alas kamera sekitar 6 mm di atas permukaan modul. Tidak ada kamera, kabel, maupun dudukan di atas atau di depan antena (`check_camera_antenna`).
- **Prop:** di bidang prop, dudukan berjarak ≥ 0.8 mm dari lingkaran ujung bilah (0.5 mm di luar silinder sapuan prop yang sudah berisi margin 0.3 mm). Kaki dan kepala sekrup depan ada di bawah piringan prop: kepala sekrup di Z 5.0–5.9 mm, sedangkan sisi bawah bilah di Z 7.0 mm.
- **Komponen:** dinding kanan melengkung di atas tombol RST/BOOT (SW1/SW2) dan R6. Kedua tombol tetap bisa ditekan dari atas di sisi luar dinding kanan, pakai ujung tusuk gigi atau obeng kecil.
- LED status D1–D3 tertutup dari atas oleh bagian belakang kamera, tetapi masih terlihat dari belakang dan samping.
- Colokan USB-C tidak terhalang.

*Parameter kamera di `drone.scad` (bagian "Kamera FPV AIO + dudukan"):*
- `cam_w`, `cam_h`, `cam_d`: lebar, tinggi, dan panjang badan.
- `cam_lens_d`, `cam_lens_l`: diameter lensa dan seberapa jauh lensa menonjol.
- `cam_tilt`: sudut kamera.
- `cam_y`: posisi kamera maju-mundur. Jangan terlalu maju; `check_camera_antenna` akan gagal kalau kamera masuk ke ruang antena.
- `cam_fit`: celah kamera ke dudukan.
- `camera = false` menyembunyikan kamera dari rakitan.

*Cara pasang:*
1. Solder kabel merah kamera ke pad "+" J10 dan kabel hitam ke "−" (sisi atas, depan-kiri) **sebelum** memasang dudukan.
2. Letakkan dudukan di atas FC. Kedua dinding berdiri di PCB di kiri-kanan modul ESP32, dan cincin kaki duduk di atas 2 lubang FC depan.
3. Pasang 2 sekrup FC depan lewat cincin kaki. Sekrup M1.4 self-tapping untuk lubang depan perlu 1.2 mm lebih panjang dari sekrup belakang, yang tidak berubah.
4. Tekan kamera masuk tegak lurus terhadap alasnya (miring 20°). Tepi belakang kamera menempel ke penahan belakang, dan tepi depannya tertahan bibir depan.
5. Rapikan kabel daya: keluar lewat takik di penahan belakang, ke kiri di belakang dinding kiri, maju di luar dinding kiri (di atas colokan USB-C), lalu turun ke J10.
6. Ikat kamera dengan cable tie 2.5 mm atau karet lewat lubang di kedua dinding. Tali lewat di bawah alas kamera (di atas shield ESP32), lalu melingkari bagian atas kamera.
7. Arahkan antena VTX ke atas-belakang, menjauhi prop belakang.

**Masih perkiraan (cek sebelum cetak)**
- Ukuran motor. 0702/0802 adalah penamaan motor brushless. Untuk motor brushed coreless, ukurannya 0716, 0720, atau 0820. Atur lewat `motor_d` dan `motor_len`.
- Ukuran baterai default 12 × 45 × 7 mm. Atur lewat `batt`.
- Panjang modul ESP32-S3-MINI-1 sudah benar sejak 2026-11-29: menurut datasheet v1.7 modul ini 15.4 × 20.5 × 2.4 mm, sedangkan outline Fab KiCad hanya 20.0 mm. `generator/gen_scad.py` memperpanjang badan U1 0.5 mm ke arah antena (`ANTENNA_EXTEND`), dan area antena di model 5.05 mm sesuai datasheet. Semua cek tabrakan memakai panjang 20.5 mm.
- Ukuran kamera AIO. `cam_w` 14.8 dan `cam_h` 12.5 mm dari listing BETAFPV H01/H02, tetapi panjang badan `cam_d` 14 mm hanya perkiraan. Ukur kamera yang dibeli, ubah parameternya, lalu jalankan `render.ps1`.
- Di opsi C, motor menjadi titik terendah (di bawah baterai), jadi motor juga berfungsi sebagai kaki.
- Arah putar prop di model mengikuti konvensi Crazyflie: M1 dan M3 CCW (biru), M2 dan M4 CW (oranye). Cocokkan dengan dokumentasi ESP-Drone sebelum memasang prop.

## Simulasi kestabilan

Folder `sim/` berisi simulator Python khusus drone ini. Isinya fisika 6 derajat kebebasan (motor brushed berbasis tegangan, baterai 1S dengan sag, drag, efek tanah, angin), model MPU-6050 di posisi dan orientasi U3 yang sebenarnya, dan **terjemahan baris per baris pengendali ESP-Drone** (commit `9d5a4f8`, gain dibaca langsung dari header firmware). Desain dan rencananya ada di `sim/DESAIN.md` dan `sim/RENCANA.md`.

**Menjalankan** (dari `D:\drone\sim`, sekitar 2,5 menit). Data geometri (`data/geom.json`, `data/pcb_imu.json`) otomatis dibuat ulang kalau model 3D atau PCB berubah:

```powershell
D:\Anaconda\python.exe run_checks.py
```

Hasilnya `sim/hasil/laporan.md` beserta grafik PNG: 15 cek dengan status OK/GAGAL/INFO. Bisa juga menjalankan sebagian, misalnya `run_checks.py hover margin`. Tes simulatornya: `D:\Anaconda\python.exe -m pytest` (tambah `-m "slow or not slow"` untuk tes yang lama).

**Hasil saat ini bergantung pada angka perkiraan.** Data motor (0716, prop 31 mm), baterai, dan drag masih placeholder, dan semuanya didaftar di bagian "Parameter belum pasti" di laporan. Temuan yang tidak bergantung pada angka itu:
- Kode sumbu IMU bawaan ESP-Drone tidak cocok untuk U3 di sisi bawah (lihat *Firmware*, langkah 3). Ini dengan asumsi konvensi sumbu datasheet, jadi uji meja tetap perlu.
- Arah putar prop di bagian *Model 3D* (M1/M3 CCW, M2/M4 CW) cocok dengan mixer ESP-Drone.
- Input yaw-rate dari aplikasi dibalik tandanya oleh firmware ("legacy rate input is inverted").

Temuan yang bergantung pada placeholder:
- Dengan motor perkiraan, drone 31,9 g (dengan kamera) hanya punya T/W sekitar 1,1 dan tidak bisa melayang stabil. Cek dinamis lalu dijalankan seolah dorongnya cukup (T/W 2), dan laporan menyebut skala ini.
- Margin fase loop roll/pitch hanya sekitar 15°, terutama karena konstanta waktu motor perkiraan (sekitar 66 ms).
- Kompensasi tegangan baterai (`ENABLE_THRUST_BAT_COMPENSATED`) tidak merusak kestabilan: PM sekitar 17° (mati: 14–15°). Firmware membaca tegangan tiap 100 ms, dan simulasi meniru cara itu.

**Mengganti placeholder dengan data ukur.** Pasang motor + prop terbalik di atas timbangan dapur, lalu catat `tegangan,duty,gram[,arus]` ke `sim/data/ukur_motor.csv` (formatnya ada di `contoh_ukur_motor.csv`). Kalau mengukur arus, pasang amperemeter di **kabel baterai**, bukan di kabel motor. Setelah itu jalankan:

```powershell
D:\Anaconda\python.exe fit_motor.py data\ukur_motor.csv
```

Lalu jalankan `run_checks.py` lagi.

**Kalau PCB atau model 3D berubah,** tidak perlu langkah manual. Kedua file data menyimpan hash sumbernya, jadi kalau `drone_fc.kicad_pcb` atau `3d/*.scad` berubah, file itu dibuat ulang otomatis lewat Python KiCad atau OpenSCAD. Kalau gagal, pesannya menyebut perintah yang perlu dijalankan.

## Simulator terbang

`sim/live/` menjalankan mesin yang sama dengan cek kestabilan (plant 6-DOF RK4 1 kHz dan terjemahan firmware ESP-Drone), tetapi secara real-time dan bisa diterbangkan dari browser. Tampilannya meniru jendela figure MATLAB: sumbu 3D, tiga subplot (sudut, ketinggian, duty motor), gambar kamera FPV, dan baris status di bawah. Semua teks antarmuka berbahasa Inggris.

Jalankan dari `D:\drone\sim`, lalu buka http://localhost:8765:

```powershell
D:\Anaconda\python.exe live\server.py
```

Saat start, server mencetak alamat untuk HP di WiFi yang sama (`http://<ip-pc>:8765/hp`). Server memakai tornado bawaan Anaconda dan three.js r147 yang sudah disimpan di `sim/live/static/vendor/`, jadi tidak perlu internet.

**Kendali.** Keyboard: W/S pitch, A/D roll, ←/→ yaw, ↑/↓ menaikkan dan menurunkan throttle bertahap (0,5 per detik), Space membuat throttle 0, dan R untuk reset. Gamepad mode 2 terbaca otomatis. Di HP, stik kiri mengatur throttle (tetap di posisinya saat dilepas) dan yaw, sedangkan stik kanan mengatur pitch dan roll.

Motor baru mau berputar setelah throttle pernah 0. Ini kunci thrust ESP-Drone, dan Space membukanya. Kalau masukan berhenti, watchdog firmware meratakan sikap setelah 0,5 s dan mematikan motor setelah 2 s, sama seperti saat HP putus dari WiFi drone.

**Panel kiri:**
- *Disturbances*: hembusan 3 m/s selama 0,5 s, benturan +500 °/s di sumbu roll atau pitch, angin konstan, dan turbulensi.
- *Model*: dorong motor (diskalakan ke T/W 2,0, atau placeholder asli yang tidak bisa melayang), satu motor lemah 90%, baterai tetap 3,8 V atau menurun (300 mAh), kompensasi baterai, dan remap IMU (sesuai PCB atau bawaan ESP-Drone).
- *Training*: *Altitude assist* menahan z di simulator. Fitur ini tidak ada di firmware, jadi jangan dipakai untuk menilai kestabilan.

**Di sumbu 3D:**
- Drone biru transparan ("hantu") menunjukkan sikap menurut estimator Mahony firmware.
- Panah hijau adalah dorong tiap motor. Panah berubah merah saat duty jenuh di 234/256.
- Prop biru berputar CCW dan prop oranye CW.
- Garis biru adalah jejak 15 detik terakhir.

Mode kamera ada tiga:
- *chase*: kamera mengikuti drone dari belakang.
- *view(3)*: ortografik, az −37,5°, el 30°, sama dengan bawaan MATLAB.
- *orbit*: seret dengan mouse.

Ruangannya 6 × 6 × 3 m dengan tiga gerbang latihan, dan skor gerbang muncul di baris status. Drone dianggap jatuh kalau menabrak dinding, plafon, atau gerbang, atau kalau roll/pitch melewati 120°. Tekan R untuk reset; gyro dikalibrasi ulang.

**Rekam, ekspor, dan demo.** Klik *● Record* lalu *Export HTML* untuk mendapat satu file HTML yang memutar ulang penerbangan tanpa server atau internet (sekitar 1,5 MB untuk 5 s rekaman). Salinannya tersimpan di `sim/live/rekaman/`. Menu *Demo* berisi lima skenario: takeoff, hover, 20° roll step, gust, dan stock IMU remap. Skenario dihitung di server, diputar di viewer, dan bisa diekspor dengan cara yang sama.

**Batasan.** Data motor, baterai, dan drag masih placeholder (lihat *Simulasi kestabilan*), jadi rasa terbangnya belum sama dengan drone asli. Kalau PC tidak sanggup real-time, baris status menampilkan misalnya "real-time ×0.85". Dalam keadaan itu simulasi melambat dan tidak melompati tik.

**Tes:** `D:\Anaconda\python.exe -m pytest -m "slow or not slow"` untuk Python, dan `node --test "live/tests_js/*.test.js"` untuk fungsi JS murni (konversi kerangka, masukan, interpolasi, tick sumbu).

### Versi satu file, tanpa Python (`sim/web/drone_sim.html`)

File ini adalah simulator yang sama dalam satu file HTML (1.5 MB). Buka dengan double-click di browser mana pun, tanpa Python, server, atau internet. Fisika, model MPU-6050, dan firmware ESP-Drone diterjemahkan ke JavaScript (`sim/web/drone_model.js`) dan berjalan di dalam halaman, sekitar 100× lebih cepat dari real-time.

Terjemahan itu dicek terhadap simulator Python. Tes `tests/test_web_kontrak.py` memberi kedua mesin perintah yang sama tik demi tik, lalu membandingkan posisi, sudut sebenarnya, sudut estimasi firmware, duty, dan tegangan. Selisih terbesar 9e-15 m dan 3e-12°; duty motor sama persis. Skenarionya:
- melayang dengan langkah roll, yaw, dan impuls;
- lepas landas dari tanah dengan kunci thrust dan watchdog;
- remap IMU bawaan dengan kompensasi baterai dan baterai yang terkuras.

`sim/web/tests/check_drone.mjs` menambah cek analitik: jatuh bebas, trim hover (dorong = berat), kecepatan motor tunak, kunci thrust, bantuan ketinggian, dan tabrakan dinding.

Kendali dan panel sama dengan versi server, dengan beberapa perbedaan:
- **P** untuk jeda, karena Space dipakai untuk throttle 0.
- Semua parameter fisik bisa diubah langsung di panel: motor, prop, baterai, aero, IMU, dan massa tiap komponen. Nilai yang masih perkiraan ditandai `*`, dan sumber tiap nilai muncul saat kursor diarahkan ke barisnya.
- **Export CSV** menyimpan log 100 Hz sejak reset.
- Belum ada remote HP, demo, maupun replay. Untuk itu pakai `live/server.py`.

Kalau PCB, model 3D, `params.py`, atau firmware berubah, bangun ulang dari `D:\drone\sim`:

```powershell
D:\Anaconda\python.exe web\build.py
```

## Order ke JLCPCB

Semua file ada di `produksi/` dan dibuat dari board terakhir (DRC 0 error, 0 unconnected, 0 isu parity skematik).

| File | Untuk |
|---|---|
| `drone_fc_gerber_jlcpcb.zip` | Upload di halaman order PCB. Isinya 11 layer Gerber (4 tembaga, paste, mask, silk, Edge.Cuts) dan drill Excellon. File drill PTH dan NPTH dipisah, satuan mm |
| `BOM_JLCPCB.csv` | Upload saat PCBA. Kolomnya Comment, Designator, Footprint, LCSC Part #. Berisi 30 baris dan 61 komponen |
| `CPL_JLCPCB.csv` | Upload saat PCBA. Kolomnya Designator, Mid X, Mid Y, Rotation, Layer. 19 komponen di sisi atas, 40 di sisi bawah |

Isi folder ini dibuat ulang dengan perintah berikut (pakai `powershell` atau Git Bash):
```
D:\KiCad\bin\kicad-cli.exe pcb export gerbers --output produksi/gerber/ --layers "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts" --no-x2 --no-netlist --subtract-soldermask drone_fc.kicad_pcb
D:\KiCad\bin\kicad-cli.exe pcb export drill --output produksi/gerber/ --format excellon --excellon-units mm --excellon-zeros-format decimal --excellon-separate-th --generate-map --map-format gerberx2 drone_fc.kicad_pcb
cd generator; D:\KiCad\bin\python.exe gen_jlc.py
```
`gen_jlc.py` membuat CPL dan BOM JLC, membuat zip, lalu mengecek bahwa designator di CPL dan BOM sama persis.

**Pilihan di halaman order PCB**
- **Layers: 4.** Thickness 1.0 mm, surface finish ENIG, outer copper 1 oz, inner copper 0.5 oz (bawaan JLC).
- **Via:** 73 via memakai bor 0.2 mm (0.45/0.2), sisanya 0.3 mm. Cek apakah ukuran bor 0.2 mm dikenai biaya tambahan. Via covering: tented.
- **Ukuran board 29 × 29 mm.** Untuk PCBA, JLC mungkin menambah edge rail atau panel karena board-nya kecil; ikuti saran mereka.
- **Nomor order di silkscreen:** ruang silkscreen sangat sempit, jadi pilih *Remove order number* (berbayar) atau biarkan JLC yang menaruhnya.

**Pilihan PCBA**
- **Pakai Standard PCBA dua sisi**, karena komponen ada di sisi atas **dan** bawah. Economic PCBA hanya untuk satu sisi.
- **J1–J5 dan J7–J10 tidak dirakit.** Itu pad untuk menyolder kabel baterai, motor, buzzer, UART, dan daya kamera, plus header ekspansi opsional. Semuanya sudah dikeluarkan dari BOM dan CPL.
- **Cek orientasi di preview penempatan JLC**, terutama untuk komponen berpolaritas dan berpin 1:
  - dioda SOD-123 D5 dan D11–D14 (garis katoda);
  - LED D1–D3;
  - U1 (ESP32), U2 (TPS63001), U3 (MPU-6050), dan U4;
  - MOSFET Q1–Q5;
  - USB-C J6.

  Rotasi footprint KiCad kadang beda dengan library JLC, dan 40 komponen di sisi bawah perlu dicek ekstra. Kalau ada yang miring atau terbalik, perbaiki rotasinya di preview JLC.
- ESP32-S3-MINI-1-N8 (C2913206) adalah part Extended, MSL3, dan butuh X-ray. Komponen 0201 (C12) dan beberapa komponen lain juga mungkin Extended, yang ada biaya tambahan per jenisnya.

## Status verifikasi

- **Footprint U1 sudah cocok.** U1 memakai footprint KiCad `ESP32-S2-MINI-1`, dan land pattern serta nomor pin 1–65 sudah dicocokkan dengan datasheet ESP32-S3-MINI-1 v1.7: identik.
- **Ukuran dan lubang:** board 29×29 mm dengan lubang 25.5 mm, dan frame di `3d/` dibuat untuk board ini. Cek tabrakan prop dan frame lolos.
- **Nomor LCSC** sudah diisi dan dicek ke halaman produk LCSC (2026-11-29). Stok dan harga tetap perlu dicek lagi saat order.
- **Board belum dibuka di GUI KiCad setelah perubahan terakhir.** Semua perubahan dibuat lewat script dan dicek dengan `kicad-cli` (DRC dan parity). Sebaiknya buka sekali di KiCad dan lihat 3D viewer sebelum order.

# Proyek: Flight Controller Mini Drone ESP32-S3 (brushed whoop 1S)

Ringkasan dari sesi chat sebelumnya, ditulis untuk dilanjutkan di Claude Code. Bahasa kerja: Indonesia.

## Tujuan
Membuat PCB flight controller untuk drone mini 65 mm. Spesifikasinya:
- motor brushed coreless (0702/0802), baterai LiPo 1S
- kontrol lewat WiFi dari HP
- firmware target: **ESP-Drone** (github.com/espressif/esp-drone), dengan pin map yang sama seperti board ESP32-S2-Drone V1.2

## Lingkungan di PC ini (Windows)
- **KiCad 9.0.5** di `D:\KiCad`
  - Python dengan modul `pcbnew`: `D:\KiCad\bin\python.exe`
  - CLI: `D:\KiCad\bin\kicad-cli.exe`
- **Node 24** dan **Java Temurin JRE 25** (dipakai Freerouting) sudah terpasang.
- **Plugin Freerouting** sudah terpasang lewat PCM KiCad, dan KiCad API sudah diaktifkan.
- **Plugin `kicad-mcp-server`** (261 tool) aktif di akun, tapi servernya gagal jalan di Claude desktop. Dugaan penyebabnya ada dua: bentrok nama server `kicad` dengan plugin `kicad-mcp`, atau Python-nya tidak menemukan KiCad di drive D. Log error-nya belum dicek. Plugin `kicad-mcp` (yang hanya untuk analisis) sudah dinonaktifkan.
- Di Claude Code, cara paling andal adalah langsung memakai `kicad-cli` dan `D:\KiCad\bin\python.exe` dengan `import pcbnew`.

## Isi folder
| File | Keterangan |
|---|---|
| `drone_fc.kicad_pro/.kicad_sch/.kicad_pcb` | Proyek KiCad. Board **sudah ditempatkan dan dirouting**, tinggal sisa masalah di bawah |
| `drone.kicad_sym`, `sym-lib-table` | Simbol proyek. Semua pin bertipe passive |
| `generator/` | Script Python yang menghasilkan skematik dan penempatan, plus alat analisis. Lihat bagian Generator |
| `riwayat_perbaikan/` | 11 script `fix_*.py` yang **sudah diterapkan** ke board (2026-11-28/29). Hanya untuk dokumentasi; jangan dijalankan lagi pada board sekarang. Isinya di tabel di bawah. Dipindah ke folder ini pada 2026-11-29 (`fix_cam.py` dan `fix_solderpads.py` sudah disesuaikan supaya path-nya tetap menunjuk ke root proyek) |
| `drone.3dshapes/` | Model 3D VRML kosmetik untuk U1 dan J6 (dipasang oleh `fix_3dmodels.py`) |
| `drone.pretty`, `fp-lib-table` | Library footprint proyek: `SolderPad_Batt_J1` dan `SolderPad_Motor_J2`..`J5` (satu per referensi, karena ruang kosong di tiap sudut berbeda) |
| `BOM_drone_fc.csv`, `README.md` | BOM (kolom LCSC sudah terisi) dan dokumentasi untuk pengguna |
| `DRC.rpt` | Laporan DRC terakhir |
| `produksi/` | File order JLCPCB: `gerber/`, `drone_fc_gerber_jlcpcb.zip`, `BOM_JLCPCB.csv`, dan `CPL_JLCPCB.csv` (2026-11-29). Buat ulang setiap kali board berubah. `render/` berisi render 3D dari `kicad-cli pcb render` |
| `3d/` | Model 3D drone di OpenSCAD (`drone.scad`, `fc_pcb.scad`), STL frame, tray, dan dudukan kamera (`stl/cam_mount.stl`), render, dan `render.ps1` (7 cek tabrakan). OpenSCAD 2021.01 ada di `D:\OpenSCAD\openscad.com` |
| `generator/gen_scad.py` | Ekspor geometri PCB ke `3d/pcb_data.scad`. Jalankan ulang setiap kali PCB berubah. Badan U1 diperpanjang 0.5 mm ke arah antena (`ANTENNA_EXTEND`, panjang datasheet 20.5 mm) |
| `sim/live/` | **Simulator terbang real-time (2026-11-30).** `live/server.py` (tornado, port 8765): sesi live 1 kHz + viewer three.js r147 (di-vendor) bergaya figure MATLAB (`static/css/figure.css`), remote HP `/hp`, rekam → HTML replay mandiri (`ekspor.py`, penanda `/*__X__*/`), 5 demo. Desain `sim/DESAIN_TERBANG.md`, rencana `sim/RENCANA_TERBANG.md`. Tes JS: `node --test "live/tests_js/*.test.js"`. Panduan pengguna: README bagian "Simulator terbang" |
| `sim/web/` | **Simulator terbang satu file (2026-11-30)**, dibuat dengan skill `interactive-physics-sim`. `drone_model.js` = terjemahan JS dari plant, MPU-6050, firmware ESP-Drone, trim, SimSession, dan aturan sesi live. `export_data.py` → `data/drone_data.json` (parameter, bagian massa per gram, IMU/remap dari PCB, defines, mesh). `build.py` → `drone_sim.html` (1.5 MB, three.js dan scene.js/input.js dari `live/static` ikut disisipkan; `lib/` = salinan mesin web skill). Kontrak `tests/test_web_kontrak.py`: JS = Python sampai ~1e-14. **Kalau Python sim diubah, ubah juga drone_model.js; tes kontrak akan gagal kalau lupa** |
| `sim/field/` | **Field test (2026-12-02)**, dibuat dengan skill `project-field-test`: terbang sendiri di ruangan bergerbang, tanpa panel parameter. `gate.js` = preflight gate (hasil saat ini: A marginal P1/F2, B tanpa kamera, C remap IMU bawaan = fail). Mesin = `sim/web/drone_model.js` + `live/static/js/scene.js`. `build.py` → `field_test.html` + `scene.json` + `preflight.json`; cek `node check_field.mjs` (13). `serve_field.py` (stdlib, HTTPS self-signed di `cert/`, relay WS) supaya iPhone bisa jadi controller tilt. Panduan: `sim/field/README.md` |
| `sim/` | **Simulasi kestabilan (2026-11-29).** Python (Anaconda `D:\Anaconda\python.exe`): plant 6-DOF + model MPU-6050 + terjemahan firmware ESP-Drone commit `9d5a4f8` (`sim/firmware/`, acuan C di `sim/ref/esp-drone/`). `run_checks.py` → `hasil/laporan.md`, 15 cek, sekitar 155 s. Desain: `sim/DESAIN.md`, rencana: `sim/RENCANA.md`. Tes: `python -m pytest` (169 tes dengan `-m "slow or not slow"`, termasuk `sim/live/`; 2026-11-30). Lihat bagian Simulasi di bawah |

Isi `riwayat_perbaikan/` (semua sudah diterapkan):

| File | Keterangan |
|---|---|
| `fix_regout.py` | Perbaikan REGOUT yang **sudah diterapkan** (2026-11-28). Hanya untuk dokumentasi. Jangan dijalankan lagi pada board yang sudah diperbaiki |
| `fix_zones.py` | Perbaikan net zona pour yang **sudah diterapkan** (2026-11-28). Hanya untuk dokumentasi |
| `fix_bbl1.py` | Perbaikan switch node TPS63001 (TODO 2) yang **sudah diterapkan** (2026-11-28). Hanya untuk dokumentasi |
| `fix_m3.py` | Perbaikan M3_NEG dan VBAT motor M3 (TODO 3) yang **sudah diterapkan** (2026-11-28). Hanya untuk dokumentasi |
| `fix_solderpads.py` | Opsi C yang **sudah diterapkan** (2026-11-28): J1–J5 diganti pad solder. Ada guard, jadi tidak mengubah apa pun kalau dijalankan lagi |
| `fix_power.py` | Distribusi daya VBAT/GND (TODO 4) yang **sudah diterapkan** (2026-11-29): 11 via, 3 stub, dan 30 track VBAT yang dilebarkan, ditulis sebagai daftar eksplisit. Ada guard |
| `fix_silk.py` | Perapian silkscreen (TODO 5) yang **sudah diterapkan** (2026-11-29). Ada guard (berhenti kalau teks "RST" sudah ada) |
| `fix_j7j9.py` | Mengecualikan J7–J9 dari BOM dan file posisi di PCB, **sudah diterapkan** (2026-11-29). Aman dijalankan ulang |
| `fix_3dmodels.py` | Model 3D pengganti yang **kosmetik** untuk U1, U2, U3, dan J6, karena model aslinya tidak ada di KiCad 9 (2026-11-29). U1 dan J6 memakai kotak VRML buatan sendiri. `gen_scad.py` memakai `HEIGHT_OVERRIDE` supaya tinggi untuk cek tabrakan tetap mengikuti datasheet |
| `fix_cam.py` | Pad daya kamera J10, **sudah diterapkan** (2026-11-29). Ada guard |
| `fix_vina.py` | Filter RC VINA TPS63001 (R29/C18), **sudah diterapkan** (2026-11-29). Ada guard (berhenti kalau R29 sudah ada) |

## Desain (final saat ini)
- **Board:** 29×29 mm, 4 layer, tebal 1.0 mm, ENIG, aturan JLCPCB. Lubang mounting NPTH 1.6 mm di pola 25.5 mm (whoop), dibuat sebagai lingkaran di Edge.Cuts. Pusat board di (100, 100) mm, dan sisi DEPAN ada di y kecil.
- **Layer** (net zona sudah benar sejak 2026-11-28):
  - F.Cu: sinyal dan pour GND (`GND_POUR`, net /GND)
  - In1.Cu: GND solid, satu bidang utuh sekitar 722 mm²
  - In2.Cu: tipe **mixed**, berisi sinyal dan pour VBAT (`VBAT_POUR`, net /VBAT). Isiannya satu area tersambung sekitar 419 mm², dan pulau-pulau terpisah dibuang otomatis
  - B.Cu: sinyal dan pour GND
  - Koneksi pad ke pour memakai thermal relief. Ada 4 pad GND yang di-set **solid** karena hanya kebagian 1 spoke: U2 pin 3, J6 A1/B12, dan C11 pad 2
- **U1 ESP32-S3-MINI-1-N8**
  - Footprint memakai `RF_Module:ESP32-S2-MINI-1`, karena KiCad 9 belum punya S3-MINI-1. **Cocokkan dimensi dan pad dengan datasheet S3.**
  - Ditempatkan di (102.5, 91.0), di sisi atas. Bagian antena menjorok sekitar 5 mm keluar dari tepi depan, sesuai rekomendasi Espressif.
- **U2 TPS63001DRCR**: buck-boost 3.3 V output tetap. Pin FB disambung ke VOUT, PS/SYNC ke GND, EN ke VSYS. Footprint `Package_SON:Texas_DRC0010J`.
  - **VINA (pin 8) lewat filter RC sejak 2026-11-29** (`fix_vina.py`), sesuai aplikasi tipikal TI: R29 100 Ω 0201 dari VSYS dan C18 100 nF 0201 ke GND. Keduanya di sisi bawah di celah antara U2 dan U3 (R29 di (95.95, 98.40), C18 di (96.85, 98.40)); celah courtyard di situ hanya 1.81 mm, jadi tidak muat 0402. C18 punya via GND sendiri di (96.85, 97.45). Loop B.Cu lama pin 6 ↔ pin 8 sudah dihapus.
  - **Catatan:** awalnya direncanakan TPS63802, tapi footprint paket DLA tidak ada di KiCad.
- **Induktor L1:** 2.2 µH ukuran 1008, di (89.9, 101.65), sisi bawah. **Pad 1 (BB_L1) di atas**, sejajar pin 4 U2, dan pad 2 (BB_L2) di bawah. Orientasi ini sudah diputar 180° pada 2026-11-28.
  - BB_L1: pin 4 → pad 1, 1.75 mm, lebar 0.4–0.5 mm, tanpa via.
  - BB_L2: pin 2 → turun lewat celah antara pad 1 L1 dan pin 1 U2 → pad 2, 2.7 mm, lebar 0.4 mm.
  - +3V3 dari loop pin 1/pin 10 ke C7 lewat di bawah pad 2 L1, memutari lubang pasak NPTH J6, dengan lebar 0.25 mm.
  - Via CC2 digeser ke (91.55, 101.95).
- **Jalur daya:**
  - USB → B5819W (D5) → VSYS
  - Baterai → PMOS DMG2305UX (Q5) sebagai ideal diode → VSYS. Gate Q5 dari VBUS dengan pulldown 100k (R20).
- **U3 MPU-6050** di I2C0 (SDA IO11, SCL IO10, INT IO12), alamat 0x68, di **sisi bawah**. Artinya sumbu harus dibalik di firmware (`sensors_mpu6050`).
  - **C12 (REGOUT) memakai 0201** di (101.87, 95.315), di kanan-atas pin 10. REGOUT dirutekan pendek dari pin 10 di B.Cu.
  - Pin 9 (AD0=GND) tidak lagi dijembatani ke pin 11. Pin 9 sekarang punya via sendiri di (99.75, 95.88) yang tersambung lewat F.Cu ke pad 61 (GND) milik U1. Satu ruas M2_G di F.Cu digeser ke y 96.33 untuk memberi ruang bagi via itu.
- **Motor:**
  - Driver: 4× AO3400A low-side, gate 47 Ω, pulldown 10k, flyback B5819W
  - **Tanpa konektor sejak 2026-11-28 (opsi C):** J2–J5 adalah pad solder kabel motor di sisi bawah. Pad 1 = VBAT (+, ada tanda "+" di silkscreen), pad 2 = M*_NEG. Pad lama tetap di posisinya, lalu diperbesar ke ruang kosong. Ukurannya 0.8–1.33 × 1.72–2.6 mm dengan celah antar-pad 0.625–0.8 mm. Pad terkecil adalah VBAT J5 (0.8 × 1.72 mm). Semua pad berjarak ≥ 1.95 mm dari pusat lubang mounting, karena di sana ada tiang frame d 3.2 mm. J3 pad 2 dan J5 pad 2 berada tepat di batas itu (1.96 mm), jadi kabel di kedua pad itu harus keluar menjauhi tiang. Dulu: PicoBlade 53398 tegak.
  - Urutan: M1 depan-kanan J2 (IO5), M2 belakang-kanan J3 (IO6), M3 belakang-kiri J4 (IO3), M4 depan-kiri J5 (IO4)
  - Semua jalur M*_NEG di B.Cu sekarang 0.5 mm. Track VBAT B.Cu 0.5–1.0 mm (dilebarkan di tempat yang muat, 2026-11-29).
  - **Distribusi daya (2026-11-29, `fix_power.py`, dianalisis dengan `generator/power_solve.py`):**
    - **Via VBAT 0.6/0.3** di (97.85, 113.3) [bawah J1], (92.45, 88.65) [J5], (107.55, 110.8) [J3], (107.4, 94.0) dan (105.92, 95.4) [jalur J2, menyambung track B.Cu ke track VBAT In2], serta (103.363, 107.274).
    - **Via GND 0.6/0.3** di (102.7, 111.75), (103.5, 111.8), dan (102.75, 112.55) [samping pad GND J1], (93.313, 104.2) [Q3], dan (94.35, 91.937) [Q4].
    - Beban uji: 4 motor masing-masing 1.5 A, ditambah Q5 0.5 A. **Drop VBAT dari J1:** M1 44, M2 19, M3 8, M4 46, Q5 46 mV (sebelumnya sampai 89 mV).
    - **Via terpanas:** VBAT 1.8 A di (98.5, 113.3), sebelumnya 2.9 A. GND 1.5 A, sebelumnya 5.1 A di satu via 0.45/0.2 (105.285, 111.618).
  - **M3 (J4/D13):** M3_NEG dari drain Q3 turun lurus di x 95.5 ke J4 pad 2 dan D13 pad 2.
  - **VBAT untuk J4/D13 lewat pour In2.** Secara topologi tidak bisa lewat B.Cu, karena terhalang M3_NEG. Rutenya: via VBAT (0.6/0.3) di (91.1, 111.8) dan (89.7, 112.85) → pita In2 bawah → via (98.5, 113.3) di ujung bawah J1 pad 1. Via (97.2, 109.5) dan (97.25, 108.75) menyambung J1 ke bagian pour di atas jalur USB_D_N In2. Jalur VBAT 0.18 mm di tepi bawah (D13–D12) sudah dibuang.
  - Untuk membuka koridor M3_NEG: cabang pull-up I2C1_SCL dari R13 dipindah ke x 97.15 dengan via (97.15, 107.25), dan lompatan LED_G lewat In2 diganti jalur F.Cu langsung.
- **Lain-lain:**
  - LED: R IO8, G IO9, B IO7. Resistor seri: merah 1 kΩ (R8), hijau/biru 330 Ω (R9/R10, sejak 2026-11-29)
  - VBAT/2 ke IO2
  - USB-C ke IO19/IO20 dengan ESD USBLC6
  - Buzzer: IO39/IO38
  - UART0
  - Header ekspansi SMD 1.27 mm: I2C1 IO40/41, SPI CS34/MOSI35/CLK36/MISO37, EXT IO1
  - Baterai: pad solder pigtail J1 di sisi bawah (sejak 2026-11-28; dulu JST PH tegak). Pad 1 VBAT 1.08 × 5.5 mm, pad 2 GND 1.65 × 5.5 mm, keduanya terhubung solid ke pour.
  - J1–J5 dikecualikan dari BOM dan file posisi, baik di simbol (`in_bom no`) maupun di footprint.
  - **Kamera FPV (J10, 2026-11-29):** pad solder daya untuk kamera AIO analog 5.8 GHz 25 mW, misalnya BETAFPV H01 (2.9–5.5 V, 3.6 g) atau Caddx Beetle (2.5–5.5 V). Kamera ini tidak memakai GPIO ESP32, dan videonya ke goggle/receiver FPV.
    - Letaknya di sisi atas depan-kiri: footprint `drone:SolderPad_Cam_J10` di (91.55, 87.3). Pad 1 "+" (VBAT) di (92.45, 87.3), disambung jalur F.Cu 0.5 mm ke via VBAT (92.45, 88.65). Pad 2 "−" (GND) di (90.65, 87.3), solid ke pour GND F.Cu.
    - Ukuran pad 1.0 × 1.6 mm, tidak dirakit, dan diberi label silk "CAM". Teks "FRONT ^" sedikit bergeser ke (90.70, 90.15).
    - Di `design.py`, bagian baru **selalu ditambah di akhir daftar** (sekarang setelah J10 ada R29 dan C18), karena UUID dari `gen_sch.py` dibuat berurutan.
    - Dudukan kamera di model 3D **sudah dibuat** (2026-11-29). Lihat TODO 9.
  - **J7 (buzzer), J8 (ekspansi 1x10), dan J9 (UART) juga hanya berupa pad sejak 2026-11-29.** Ketiganya tidak dirakit JLC dan dikecualikan dengan cara yang sama: `bom=False` di `design.py`, `in_bom no` di simbol, dan `exclude_from_bom` + `exclude_from_pos_files` di footprint (`fix_j7j9.py`). Footprint header SMD 1.27 mm tetap dipakai, jadi kabel atau header bisa disolder manual.
- **Net class** (pola di `.kicad_pro` WAJIB memakai awalan `/`, contohnya `/VBAT`):

  | Kelas | Net | Lebar jalur |
  |---|---|---|
  | Power | /VBAT, /VBUS | 0.5 mm |
  | Motor | /M*_NEG | 0.5 mm |
  | 3V3 | /+3V3, /VSYS, /BB_L* | 0.3 mm |
  | USB | /USB_D_* | 0.2 mm |
  | Default | lainnya | 0.127 mm, clearance 0.127 mm |

## Status terakhir (DRC, 2026-11-29, setelah TODO 0–5 dan pad solder J1–J5)
- 0 error, **0 sambungan belum terhubung**, 0 isu parity skematik (`kicad-cli pcb drc --schematic-parity`).
- Tersisa 5 peringatan silkscreen, semuanya wajar:
  - 4 karena garis silk J6 (USB-C) dan U1 (antena) melewati tepi board, karena kedua komponen itu sengaja menjorok keluar.
  - 1 karena satu garis silk footprint D5 di atas pad. Bagian itu terpotong otomatis oleh mask saat Gerber dibuat.
- 98 via (via GND C18 ditambah 2026-11-29).
- Backup board ada di `drone_fc-backups/`: `drone_fc.kicad_pcb.sebelum-regout`, `.sebelum-zona`, `.sebelum-bbl1`, `.sebelum-m3`, `.sebelum-padsolder`, `.sebelum-power`, `.sebelum-silk`, `.sebelum-j7j9`, `.sebelum-3dmodel`, `.sebelum-cam`, `.sebelum-vina`, dan `.sebelum-led`. Ada juga `drone_fc.kicad_sch.sebelum-padsolder`, `.sebelum-j7j9`, `.sebelum-cam`, `.sebelum-vina`, dan `.sebelum-led`, serta `BOM_drone_fc.csv.sebelum-lcsc`, `.sebelum-vina`, dan `.sebelum-led`.

## TODO sebelum order (urut prioritas)
0. ~~Zona pour tanpa net~~ **Selesai 2026-11-28.** Penyebabnya: `gen_pcb.py` menulis nama net tanpa `/`, jadi net zona hilang setelah Update PCB from Schematic. Generator sudah diperbaiki. Lihat juga `fix_zones.py`.
1. ~~REGOUT belum terhubung~~ **Selesai 2026-11-28.** Lihat catatan U3 di bagian Desain dan `fix_regout.py`.
2. ~~BB_L1 0.1 mm memutar jauh~~ **Selesai 2026-11-28.** Penyebabnya L1 terpasang terbalik: pad BB_L1 ada di bawah, padahal pin 4 di atas pin 2. L1 sudah diputar 180°. Lihat catatan L1 di bagian Desain dan `fix_bbl1.py`.
3. ~~M3_NEG 0.1 mm dan VBAT 0.18 mm~~ **Selesai 2026-11-28.** Ternyata J4 (M3) dulu mendapat VBAT hanya lewat jalur 0.18 mm itu. Lihat catatan Motor di bagian Desain dan `fix_m3.py`.
4. ~~Leher sempit VBAT~~ **Selesai 2026-11-29** dengan analisis DC VBAT dan GND. Lihat catatan "Distribusi daya" di bagian Motor. Sisa yang tidak bisa diperbaiki tanpa memindah komponen:
   - Dua ruas VBAT 0.5 mm di ujung atas J1, (99.0, 106.88) → (101.4, 105.82), sekitar 2.7 A pada beban penuh. Celahnya hanya 0.825 mm, terjepit pad GND C1 dan pad GND J1. Untuk melebarkannya, C1 perlu digeser atau diputar.
   - Via GND 0.45/0.2 di source Q1/Q3/Q4 dan di (105.285, 111.618) masih sekitar 1.5 A per via. Tidak ada tempat untuk via tambahan di dekat Q1, Q2, dan U2.
   - Pour VBAT In2 tetap dibelah oleh jalur USB_D_N In2 yang berbentuk U (x 90–100.8, y 99–110.3).
5. ~~Rapikan silkscreen~~ **Selesai 2026-11-29** (`fix_silk.py`).
   - Semua teks referensi disembunyikan dari silkscreen. Teks itu masih ada di layer Fab, dan JLC merakit dari BOM/CPL.
   - Teks lama "FRONT ^" (di bawah U1) dan "ESP32-S3 WHOOP FC" (menabrak J1) dihapus.
   - Label baru setinggi 0.8 mm dengan garis 0.15 mm, ditempatkan otomatis di area yang bebas pad, via, lubang, badan komponen (Fab), dan tiang frame:
     - Sisi bawah: M1–M4 di pad motor, BAT dan "−" di J1 (melengkapi "+" yang sudah ada), serta WHOOP FC.
     - Sisi atas: FRONT ^ dan RST (di atas SW1).
   - **BOOT tidak muat.** Tombol bawah (SW2) = BOOT, dan ini sudah ditulis di README.
   - Peringatan silk turun dari 144 ke 5.
6. ~~Footprint, frame, dan LCSC~~ **Selesai 2026-11-29.**
   - **Footprint U1:** `RF_Module:ESP32-S2-MINI-1` sudah dicocokkan dengan datasheet ESP32-S3-MINI-1 v1.7 (hlm. 10–12, 42, 45), dan hasilnya **sama**.
     - 60 pad 0.4 × 0.8 mm dengan pitch 0.85, dan bentang pusat 11.9 mm.
     - 4 pad sudut 0.8 × 0.8 mm dengan jarak pusat 14 mm.
     - 9 pad GND tengah 1.2 mm dengan pitch 1.65 (blok 4.5 mm), baris tengahnya 7.7 mm dari tepi bawah modul.
     - Area antena 5.05 mm, sama dengan garis keepout footprint.
     - Nomor pin 1–65 cocok dengan netlist: GND di 1, 2, 42, 43, 46–65; IO0 di pin 4; USB D−/D+ di 23/24; IO34–37 di 29/31/32/33; IO38–41 di 34–37; TXD0/RXD0 di 39/40; EN di 45.
     - Satu-satunya selisih ada di outline layer Fab footprint, yang panjangnya 20.0 mm padahal modul 20.5 mm. Kekurangan 0.5 mm ada di ujung antena, jadi ujung depan modul sebenarnya di y 80.75, bukan 81.25.
   - **Frame:** frame buatan sesi 3D dirancang untuk board ini. `check_prop_fc` dan `check_frame_fc` sudah dijalankan ulang di salinan dengan panjang U1 dikoreksi menjadi 20.5 mm (`pcb_data.scad`, U1 y1 = 19.3), dan **keduanya tetap OK**. Sejak 2026-11-29 `gen_scad.py` sudah memakai override panjang U1 (`ANTENNA_EXTEND`), jadi `pcb_data.scad` berisi U1 y1 = 19.3. Area antena di `fc_pcb.scad` juga 5.05 mm sesuai datasheet (dulu 5.5).
   - **LCSC:** sudah diisi untuk semua 31 baris BOM (61 komponen dirakit; J1–J5, J7–J10 adalah pad). Semua nomor sudah dicek ke halaman produk lcsc.com. Sumbernya peta `LCSC` di `design.py`, dan BOM dibuat oleh `generator/gen_bom.py`. Status Basic/Extended di JLC belum dicek.
     - ESP32-S3-MINI-1-N8 = C2913206 (Extended, MSL3).
     - C13/CPOUT memakai C1531, 50 V.
     - C12 0201 memakai C76939 (Murata, 25 V).
   - **J7–J9:** diputuskan pengguna untuk dibiarkan sebagai pad (tidak dirakit). Lihat catatan "Lain-lain" di bagian Desain.
7. ~~Ekspor file produksi~~ **Selesai 2026-11-29.** Semua file ada di `produksi/`:
   - `gerber/` berisi 11 layer Gerber (Protel ext, `--no-x2 --no-netlist --subtract-soldermask`), drill Excellon mm desimal dengan PTH/NPTH terpisah, peta drill X2, dan file job.
   - `drone_fc_gerber_jlcpcb.zip`.
   - `BOM_JLCPCB.csv`: 30 baris, 61 komponen (sejak R29/C18 dan R9/R10 330 Ω).
   - `CPL_JLCPCB.csv`: 19 atas, 42 bawah.

   Perintah lengkapnya ada di README (bagian "Order ke JLCPCB"). Setelah board berubah, ulangi ekspor dan jalankan `generator/gen_jlc.py`.
   - Isian zona sudah dicek mutakhir sebelum ekspor.
   - Drill: 73 × 0.2 mm, 25 × 0.3 mm, 4 slot USB-C, dan 2 NPTH 0.65 mm. Lubang mounting dibuat sebagai lingkaran Edge.Cuts.
   - Karena ada komponen di dua sisi, perlu Standard PCBA dua sisi.
   - Rotasi CPL belum dicek terhadap library JLC; cek di preview JLC.
8. Sebelum order, buka board sekali di GUI KiCad untuk cek visual dan 3D. Semua perubahan sejauh ini dibuat lewat script. Render otomatis ada di `produksi/render/`; render terakhir tidak menunjukkan kejanggalan.
9. ~~Dudukan kamera FPV di frame 3D~~ **Selesai 2026-11-29** (`3d/drone.scad`, bagian "KAMERA FPV AIO + DUDUKAN"; STL `3d/stl/cam_mount.stl`). Detail untuk pengguna ada di README, bagian "Dudukan kamera FPV".
   - **Posisi:** kamera tidak bisa di celah prop depan di garis motor. Di Y = +23 celah antar-sapuan prop hanya 14.4 mm dan celah antar-duct 9.8 mm, sedangkan kamera 14.8 mm. Jadi kamera duduk di atas shield ESP32, di belakang area antena.
     - Pusat kamera di X = +2.5 (tengah U1), tepi bawah muka depan di (Y 10.5, Z 12.09), puncak di Z 23.8, tilt 20°.
     - Kamera, kabel, dan dudukan tidak ada di atas area antena (dihitung dari atas modul, mulai 1 mm di belakang Y 14.25) maupun di depan ujung antena. Lensa paling depan di Y 12.34.
     - Satu-satunya bagian di samping antena adalah cincin kaki kanan-depan: plastik setebal 1.2 mm di permukaan PCB, 0.9 mm di samping modul.
   - **Dudukan (part terpisah):** dua dinding samping berdiri di PCB di kiri-kanan U1 (celah 0.25 mm). Di atas shield (Z ≥ 6.5) dinding bergeser 45° ke rapat kamera.
     - Dinding kanan melengkung di atas SW1, SW2, dan R6.
     - Palang alas depan dan belakang punya sisi bawah datar (jembatan saat dicetak), plus penahan belakang dengan takik kabel, bibir depan, dan lubang cable tie di kedua dinding.
     - Kaki berupa cincin di 2 lubang FC **depan** saja, tebal 1.2 mm, sehingga sekrup depan perlu 1.2 mm lebih panjang. Link kaki kiri lewat di belakang J10.
     - Tidak ada kaki ke lubang belakang, karena jalurnya terhalang J7–J9 dan LED. Saat ditabrak dari depan, momen mendorong bagian belakang dinding ke PCB.
     - Ruang komponen dikurangi otomatis (`cm_clearance`: bbox komponen sisi atas + 0.2 mm, pad J10 + 1.5 mm).
   - **Kabel daya:** keluar dari takik penahan belakang, lewat di belakang dinding kiri, maju di luar dinding kiri pada Z 8.4 (di atas USB-C dan header J7), lalu turun ke J10. Kabel hanya menyentuh FC di pad J10 (sudah dicek dengan irisan).
   - **Cek baru di `render.ps1`:** `check_prop_camera` (prop × kamera, dudukan, kabel, sekrup depan), `check_camera_fc` (kamera dan dudukan × FC, frame, jalur USB), dan `check_camera_antenna` (× ruang di atas area antena mulai 1 mm di belakangnya, dan ruang di depan ujung antena). Ketiganya OK, begitu juga keempat cek lama.
   - **`cam_d` = 14 mm masih perkiraan.** Listing BETAFPV hanya menyebut 47 × 14.8 × 12.5 termasuk antena. Ukur kamera yang dibeli.
   - Berat dudukan 0.87 g (PLA, 702 mm³).
   - `stl/frame.stl` ikut berubah sedikit, karena potongan ruang FC di frame mengikuti U1 yang sekarang 0.5 mm lebih panjang. Berat frame tetap 5.7 g.
10. Firmware: ESP-IDF **belum terpasang** di PC ini (hanya ada git).
11. **Verifikasi sambungan menyeluruh (2026-11-29): semua sambungan benar, board tidak diubah.**
   - DRC 0 error / 0 belum terhubung / parity 0, ERC 0, isian zona mutakhir. Semua 274 pad cocok dengan `design.py`; 29 pad NC memang disengaja.
   - Pinout dicek ke datasheet:
     - TPS63001 (SLVS520C hlm. 3).
     - MPU-6050 (PS-MPU-6000A rev 3.1 hlm. 21–22): CLKIN/FSYNC/AD0 = GND, RESV 19/21 dan CLKOUT NC, C12 100 nF, C13 2.2 nF 50 V, C15 10 nF.
     - ESP32-S3-MINI-1 (pin 1–65, strapping IO0/IO3/IO45/IO46 aman, IO35–37 bebas karena varian N8 tanpa PSRAM).
     - Diskret: AO3400A, DMG2305UX, B5819W, USBLC6, LED, dan USB-C CC 5.1k terpisah.
   - Q5 (ideal diode) dan arah dioda flyback juga benar.
   - Footprint MPU-6050 tanpa EP, sesuai §11.4.2 (EP tidak boleh disolder). Di area EP tidak ada track atau via B.Cu, dan In1 GND menutupi area EP 100%. Di In2 ada track +3V3 (DC) di bawah EP; ini bukan sinyal aktif, jadi diterima.
   - **Filter RC VINA sudah ditambahkan** (R29/C18, lihat catatan U2 di bagian Desain).
   - **Catatan terbuka (bukan salah sambung, hanya menyimpang dari rekomendasi):**
     - Jarak decoupling cukup jauh:
       - C9/C10 sekitar 16–18 mm dari pin 3V3 U1. Ini teredam karena modul sudah punya 10 µF + 1 µF + 3 × 0.1 µF internal.
       - C15 (VLOGIC) 6.6 mm dari U3 pin 8.
       - C4–C7 3.9–6 mm dari U2.
       - RC EN (R6/C11) sekitar 15 mm dari pin EN.
     - ~~LED hijau/biru dengan 1 kΩ redup (~0.3 mA)~~ **Selesai 2026-11-29:** R9/R10 diganti 330 Ω (C25104, UNI-ROYAL 0402WGF3300TCE, Basic), sekitar 1–2 mA. Merah (R8) tetap 1 kΩ. Hanya nilai yang berubah, layout sama.

## Pelajaran / jebakan
- Titik pusat (origin) footprint KiCad tidak sama dengan pusat badannya, misalnya pada header dan USB-C. Untuk penempatan, hitung dari courtyard. Lihat `generator/placer.py` dan `do_place.py`.
- Courtyard U1 melebar karena mencakup area keepout antena.
- Freerouting di board ini berputar ulang terus tanpa pernah mencapai 0 sambungan tersisa. Hasil terbaik didapat setelah In2 diubah ke mixed. Freerouting dihentikan dengan mengklik kanvasnya, lalu hasilnya otomatis diimpor ke KiCad.
- Ganti ini sudah dilakukan: konektor horizontal diganti versi tegak, dan header THT diganti versi SMD, karena kaki THT bertabrakan dengan komponen di sisi bawah.
- Area di atas pin 7–12 U3 sangat sempit. Pad VBAT D14 (flyback M4) berada 0.625 mm di atas deretan pin, dan di bawahnya ada keepout IMU. Setiap pin di sana hanya bisa keluar ke atas. Kantong kosong di antara D14, Q1, C14, dan U3 hanya 1.75 × 0.98 mm (courtyard), jadi tidak muat 0402. Kalau mau kembali ke 0402, D14 harus dipindah dulu, termasuk merutekan ulang VBAT, M4_NEG, dan beberapa via.
- USB-C J6 (sisi atas) punya lubang pasak NPTH, salah satunya di (91.6, 102.89), tepat di sebelah L1/U2. Lubang ini ikut menghalangi jalur di B.Cu (hole clearance 0.2 mm). Pad shell S1-nya THT, jadi juga ada di B.Cu.
- Di F.Cu di bawah U1 ada grid pad 61 (GND) di x 100.25–104.75 dan y 91.3–95.8. Via sinyal tidak bisa diletakkan di sana.
- Saat mengedit lewat `pcbnew`, kumpulkan dulu semua track yang mau dihapus dari satu `GetTracks()`, baru panggil `Remove`. Footprint 0201 punya pad paste tanpa nomor (`""`), jadi lewati saat menyalin net.
- Untuk melihat area sempit, pakai `generator/render_layer.py`. Script ini me-render satu layer tembaga ke PNG dengan PIL, termasuk isian zona (Python KiCad tidak punya matplotlib).
- **`viaspot.py` tidak andal (dicek 2026-11-29) dan sudah dihapus; pakai `generator/find_vias.py`.** Catatan penyebabnya tetap berguna:
  - Kolom "zona net yang sama" selalu kosong, walaupun titiknya di pour. Contohnya (93.0, 88.6) yang ada di pour VBAT In2.
  - Di board terbaru, alat ini juga menolak titik yang sebenarnya bebas, misalnya (93.2, 88.6).
  - Penyebabnya mirip jebakan SWIG di atas: hasil `HitTestFilledArea`/`Collide` berubah tergantung urutan pemanggilan dan cache, sehingga perbaikan kecil di dalam satu proses tidak cukup.
  - Kalau perlu memeriksa satu titik secara pasti, uji `GetEffectiveShape(L).Collide()` untuk setiap item di proses bersih, lalu panggil `fill.Area()` dulu sebelum `fill.Collide()`.
  - Tetap cek manual apakah pulau pour di kedua ujung sama: KiCad menghitung pour sebagai "satu polygon" walaupun sambungannya memutar jauh.
- **SWIG KiCad 9:** setelah `fp.Remove(...)` pertama, wrapper container (`Pads()`, `GraphicalItems()`, `Zones()`) di **semua** objek berubah jadi `SwigPyObject` yang tidak bisa diiterasi. Kumpulkan semua daftar dulu, baru lakukan `Remove`. Lihat `fix_solderpads.py`.
- `pcbnew.FootprintSave()` gagal kalau folder `.pretty` masih kosong, karena tipe plugin tidak terdeteksi. Pakai `pcbnew.PCB_IO_KICAD_SEXPR().FootprintSave(lib, fp)`. Footprint dari sisi bawah otomatis dinormalkan ke sisi depan.
- Lubang mounting butuh zona larangan **mekanis** di sisi bawah, bukan hanya clearance listrik. Tiang frame berdiameter 3.2 mm. Cek tabrakan 3D (`3d/render.ps1`, `check_frame_fc`) yang menangkap ini pada J3.
- Courtyard footprint dengan beberapa pad sebaiknya dibuat per pad. Kotak pembungkus bisa menabrak courtyard tetangga walaupun pad-nya sendiri tidak (sempat terjadi pada J3/D12 dan J4/D13).
- Untuk analisis distribusi daya, pakai `generator/power_solve.py <pcb> <prefix> --quick [--net=GND]`. Script ini menghitung drop tegangan, arus per via, dan peta A/mm. Grid-nya 0.05 mm dengan numpy CG; waktu jalannya sekitar 1.5 menit untuk VBAT dan sekitar 6 menit untuk GND. Tulis `--net=GND` tanpa `/`, karena Git Bash mengubah `/GND` jadi path. Untuk mencari tempat via, pakai `generator/find_vias.py`; script ini menghindari semua pad SMD, termasuk pad 61 U1.
- Ada sesi Claude lain yang juga mengubah board (misalnya "Desain 3D drone OpenSCAD" untuk pad solder). **Sebelum menimpa `drone_fc.kicad_pcb`, bandingkan dulu dengan salinan kerja (`cmp`).** Kalau berbeda, terapkan ulang perubahan sebagai daftar eksplisit, seperti di `fix_power.py`.
- Silkscreen: `PCB_TEXT.GetBoundingBox()` jauh lebih longgar dari bentuk hurufnya (teks 0.8 mm tercatat setinggi sekitar 1.46 mm). Untuk cek tabrakan, pakai `TransformTextToPolySet(...).BBox()`. Teks di B.Silkscreen harus `SetMirrored(True)`. Pakai `generator/render_silk.py` untuk melihat hasilnya; sisi B dirender seperti dilihat dari bawah.
- Jangan menamai script sementara dengan nama modul standar Python, misalnya `inspect.py`, karena akan menutupi modul aslinya (`pprint` → `dataclasses` → `inspect`).
- **`pcbnew.LoadBoard` membaca aturan netclass dari `.kicad_pro` yang namanya sama dengan board.** Kalau menguji salinan board, salin juga `.kicad_pro`-nya. Tanpa itu, aturan default yang dipakai (clearance 0.2), isian zona jadi salah, dan `SaveBoard` menulis `.kicad_pro` default di sebelahnya.
- **Ruang bebas prop di model 3D.** Sapuan prop berbentuk silinder r = 15.8 mm (prop 15.5 + 0.3) di Z 6.7–10.28, berpusat di motor (±22.98, ±22.98). Batas depan bebas untuk titik di |X| = x adalah `22.98 − sqrt(R² − (22.98 − x)²)` (fungsi `prop_free_y` di `drone.scad`). Di pita |Y| < 7 seluruh lebar bebas, sedangkan lubang FC (±12.75) berada di bawah piringan prop, jadi apa pun di atas lubang itu harus di bawah Z ≈ 6.2.
- OpenSCAD 2021 keluar dengan kode 1 kalau objek hasil ekspor kosong. Untuk cek tabrakan itu tandanya **OK**; `render.ps1` membaca teks "top level object is empty" di log, bukan kode keluarnya.
- Untuk cek ad-hoc di model 3D, salin `drone.scad`, `fc_pcb.scad`, dan `pcb_data.scad` ke scratchpad, lalu tambah cabang `part` baru di salinannya. Ingat: `use <fc_pcb.scad>` hanya membawa modul dan fungsi, bukan variabel.
- Rantai `if (part == ...)` di `drone.scad` diakhiri `assert` untuk part tak dikenal. Kalau butuh `echo` variabel dari salinan, taruh di **awal** file, karena baris di akhir tidak pernah tereksekusi. `tray.stl` (dicerminkan z) dan `cam_mount.stl` (turun `fc_top`) diekspor di posisi cetak, bukan posisi rakit.
- Di simulator, `np.cross` untuk vektor 3 elemen sangat lambat (sekitar 60% waktu simulasi). Pakai `physics.cross3`.
- **Tornado `StaticFileHandler` menyimpan hash ETag selama proses hidup** (`static_hash_cache`), dan browser juga meng-cache JS tanpa validasi. Akibatnya JS/CSS yang diedit tidak terbaca walau halaman di-reload. `live/server.py` sudah memakai `static_hash_cache=False` dan `Cache-Control: no-cache`. Kalau browser masih memegang salinan lama, panggil `fetch(url, {cache: "reload"})` untuk tiap file lalu muat ulang.
- Viewer 3D: kamera MATLAB `view(3)` ada di kuadran (−x, −y), jadi grid digambar di lantai dan dinding x = +L/2 dan y = +W/2. Proyeksi view(3)/orbit ortografik, sedangkan mode "ikut drone" perspektif.
- Jangan menulis kode Python berisi path Windows (`D:\KiCad\bin`) lewat heredoc bash ke dalam string Python biasa. `\b` berubah jadi backspace dan `\n` jadi baris baru. Pakai tool Edit/Write.

## Generator (`generator/`)
- `design.py`: daftar komponen dan netlist. Ini sumber kebenaran desain.
- `gen_sch.py`: membuat `.kicad_sch` dengan UUID deterministik.
- `gen_pcb.py`: board kosong (outline, stackup, zona) dan `.kicad_pro`. Nama net, net zona, dan pola netclass sudah memakai awalan `/`. Nilai netclass-nya disamakan dengan `.kicad_pro` saat ini (2026-11-28).
- `verify.py`: mengecek konektivitas skematik dari file. Pakai: `python verify.py [path .kicad_sch]` (default `../drone_fc.kicad_sch`).
- `gen_jlc.py`: membuat `produksi/CPL_JLCPCB.csv` (lewat `kicad-cli pcb export pos`), `produksi/BOM_JLCPCB.csv` (dari `design.py`), dan zip Gerber. Script ini juga mengecek bahwa designator di CPL dan BOM sama.
- `gen_bom.py`: menulis `BOM_drone_fc.csv` dari `design.py`, termasuk kolom LCSC dari peta `LCSC`, dan melewati bagian `bom=False`. (`mk_extra.py` yang lama sudah dihapus pada 2026-11-29: path-nya usang dan script itu menulis ulang library simbol.)
- `do_place.py`, `placer.py`, `pcbparse.py`: penempatan berbasis geometri asli.
- `route1.py`: A* router untuk satu net.

Kalau skematik dibuat ulang, buka PCB lalu jalankan Update PCB from Schematic (F8) dengan opsi re-link by reference.

## Simulasi (`sim/`, 2026-11-29)
- **Kerangka:** model 3D X kanan/Y depan/Z atas; badan (firmware) x depan/y kiri/z atas = (Y, −X, Z) model; KiCad → model = (x−100, 100−y). Semua lewat `sim/geom_frames.py`.
- **Remap IMU (`AxisRemap`)** didefinisikan terhadap REGISTER chip. Langkah 2.1 di C sudah menukar x↔y (accelRaw.y = reg X), jadi bawaan firmware = `AxisRemap((1,0,2),(-1,1,1))`. U3 sisi bawah butuh `((1,0,2),(-1,-1,-1))`, artinya hanya tanda Y dan Z di langkah 2.4 yang dibalik (baris lengkap di README, bagian Firmware). `check_imu_orientasi`: remap bawaan divergen, remap analitik stabil.
  - **Asumsi:** konvensi sumbu datasheet MPU-6050 (pin 1 kiri-atas, +X kanan, +Y atas) dipakai sama oleh model sensor dan remap analitik, jadi simulasi tidak bisa mengujinya. PDF datasheet belum berhasil dibuka (URL TDK hanya mengembalikan halaman HTML). Uji meja wajib (README).
- **Hasil (placeholder):**
  - Motor 0716 + prop 31 mm → 11.3 g/motor @3.7 V, T/W ~1.07 dengan sag, drone 31.9 g tidak bisa hover (duty 0.97 > MAX_THRUST 0.916).
  - Cek dinamis memakai `Ctx.dyn_cfg` (dorong ×1.87 → T/W 2.0, eksak karena dorong ∝ kt).
  - Roll/pitch PM ~15°, GM ~8.3 dB @ 8.4 Hz (konstanta waktu motor placeholder ~66 ms dominan). Langkah 20° overshoot 4% tetapi menetap 0.73 s. Benturan pulih 0.86 s. Hembusan dan motor lemah OK.
  - Kompensasi baterai (`ENABLE_THRUST_BAT_COMPENSATED`): PM sekitar 17° (mati: 14–15°), jadi tidak merusak.
    - Firmware membaca VBAT tiap 100 ms dan menahannya (`pm_esplane.c pmTask`, `sim/firmware/pm.py`).
    - Versi awal simulasi memberi tegangan sesaat dan menghasilkan PM 5°. Itu artefak, sudah diperbaiki.
  - Arus baterai = Σ duty·i_motor (sakelar low-side + dioda flyback). Arus hover 2.27 A, sekitar 6.3 menit.
  - `sisa_kendali` dihitung terhadap duty maksimum firmware 234/256 (MAX_THRUST 60000), bukan 100%.
- **Drift estimator:** saat ditahan miring, Mahony menyeret estimasi (akselerometer hanya melihat dorong), sehingga sudut sebenarnya 26° padahal estimasi 20° setelah 2 s. Ini perilaku nyata, bukan bug.
- **Kalau PCB/3D berubah:** `data/geom.json` dan `data/pcb_imu.json` menyimpan hash sumbernya dan dibuat ulang otomatis saat basi, lewat OpenSCAD dan Python KiCad.
- **Data motor ukur:** `sim/data/ukur_motor.csv` → `fit_motor.py` → `data/motor_fit.json` (otomatis dipakai, status "ukur").

## Firmware (belum dikerjakan)
1. `idf.py set-target esp32s3` lalu `menuconfig`: pakai pin map yang sama dengan S2-Drone V1.2, dan pilih tipe motor brushed.
2. Balik tanda sumbu IMU karena U3 ada di sisi bawah: **tanda Y dan Z gyro + akselerometer di langkah 2.4** `sensors_mpu6050_hm5883L_ms5611.c` (hasil simulasi, lihat README).
3. Flash lewat USB-C: tahan BOOT, tekan RESET.

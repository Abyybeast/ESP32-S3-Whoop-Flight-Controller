# Laporan simulasi kestabilan terbang

Dibuat 2026-11-30 00:52 oleh `sim/run_checks.py`.

## Firmware

- ESP-Drone commit `9d5a4f85199ea056f40472b2248e10dcb6988b5c` (`9d5a4f8`), target `CONFIG_TARGET_ESP32_S2_DRONE_V1_2`.
- Gain PID yang dipakai (dibaca dari `ref/esp-drone/pid.h`):

```
PID_ROLL_RATE_KP = 190
PID_ROLL_RATE_KI = 440
PID_ROLL_RATE_KD = 2.6
PID_ROLL_KP = 5.3
PID_ROLL_KI = 2.5
PID_ROLL_KD = 0
PID_PITCH_RATE_KP = 190
PID_PITCH_RATE_KI = 440
PID_PITCH_RATE_KD = 2.6
PID_PITCH_KP = 5.3
PID_PITCH_KI = 2.5
PID_PITCH_KD = 0
PID_YAW_RATE_KP = 120
PID_YAW_RATE_KI = 16.7
PID_YAW_RATE_KD = 0
PID_YAW_KP = 6
PID_YAW_KI = 1
PID_YAW_KD = 0.35
```

> **Penting:** dengan motor placeholder, T/W pada 3.7 V hanya 1.07. Cek dinamis memakai dorong diskalakan **x1.87** (seolah motor memenuhi T/W 2), supaya kestabilan pengendali tetap bisa dinilai. Kekurangan daya dilaporkan oleh `check_hover`.

## Ringkasan

| Cek | Status | Ringkasan |
|---|---|---|
| `check_massa` | **INFO** | massa 31.9 g (tanpa kamera 27.4 g); titik berat x +0.36, y -0.50 mm dari pusat motor, -6.8 mm dari bidang prop |
| `check_hover` | **GAGAL** | duty hover 0.96, T/W 1.07 (3.7 V) / 0.98 (3.5 V), arus 2.27 A, ~6.3 menit; tanpa kamera T/W 1.25 |
| `check_beban_motor` | **OK** | motor terberat M1 +3.7% dari rata-rata, duty 0.96, sisa kendali -0.05 (batas firmware duty 0.914) |
| `check_arah` | **OK** | semua sumbu terkoreksi, arah prop README cocok |
| `check_imu_orientasi` | **OK** | remap analitik stabil; kode sumbu bawaan membuat drone tidak stabil -> ubah baris langkah 2.4: gyro.y, gyro.z, acc.y, acc.z (dengan asumsi sumbu datasheet; uji meja tetap perlu) |
| `check_margin` | **GAGAL** | roll PM 14 deg / GM 8.1 dB @ 8.5 Hz; pitch PM 15 deg; yaw PM 73 deg |
| `check_langkah` | **GAGAL** | roll overshoot 4%, menetap 0.73 s; pitch 5%; yaw 6%; drift estimator roll +5.7 deg |
| `check_hembusan` | **OK** | hembusan 3 m/s: depan miring 2.1 deg, samping 2.1 deg, pulih 0.00 s |
| `check_benturan` | **GAGAL** | lonjakan 500 deg/s: roll miring 24 deg pulih 0.85 s, pitch pulih 0.79 s |
| `check_motor_lemah` | **OK** | motor 90% bergiliran: galat tunak maks 0.18 deg |
| `check_baterai` | **GAGAL** | PM roll 14-15 deg (kompensasi mati), 17-17 deg (nyala); duty hover 0.54 -> 0.66 |
| `check_kepekaan` | **INFO** | PM roll 1-16 deg di semua variasi; terburuk: extra_delay_ms=5 |
| `check_sapuan_gain` | **INFO** | PM terbaik x0.5 (21 deg); divergen pertama tidak ada; prediksi linear cocok 6/6 |
| `check_getaran` | **INFO** | simpangan duty 0.0016 -> 0.0016 (tanpa -> 1 g getaran) |
| `check_lepas_landas` | **INFO** | efek tanah x1.05 dorong saat diam; terangkat, sampai 0.5 m, miring maks 0.7 deg |

## check_massa — INFO

massa 31.9 g (tanpa kamera 27.4 g); titik berat x +0.36, y -0.50 mm dari pusat motor, -6.8 mm dari bidang prop

| Besaran | Nilai |
|---|---|
| massa_g | 31.87 |
| com_x_mm | 0.3633 |
| com_y_mm | -0.4954 |
| com_z_mm | -6.751 |
| Ixx_gcm2 | 110.1 |
| Iyy_gcm2 | 123.1 |
| Izz_gcm2 | 198.7 |
| massa_g_tanpa_kamera | 27.4 |
| com_x_mm_tanpa_kamera | 0.05516 |
| com_y_mm_tanpa_kamera | -0.1809 |
| com_z_mm_tanpa_kamera | -8.844 |
| Ixx_gcm2_tanpa_kamera | 99.4 |
| Iyy_gcm2_tanpa_kamera | 112.7 |
| Izz_gcm2_tanpa_kamera | 196.2 |

- Sumbu badan: x depan, y kiri, z atas. Inersia terhadap titik berat.

## check_hover — GAGAL

duty hover 0.96, T/W 1.07 (3.7 V) / 0.98 (3.5 V), arus 2.27 A, ~6.3 menit; tanpa kamera T/W 1.25

| Besaran | Nilai |
|---|---|
| duty_hover_3v7 | 0.9646 |
| tw_3v7 | 1.07 |
| feasible_3v7 | 0 |
| arus_hover_A | 2.274 |
| waktu_terbang_min | 6.331 |
| dorong_maks_per_motor_g | 8.528 |
| duty_hover_3v5 | 1.038 |
| tw_3v5 | 0.9768 |
| feasible_3v5 | 0 |
| duty_hover_3v7_tanpa_kamera | 0.8451 |
| tw_3v7_tanpa_kamera | 1.245 |
| feasible_3v7_tanpa_kamera | 1 |
| arus_hover_A_tanpa_kamera | 1.812 |
| waktu_terbang_min_tanpa_kamera | 7.947 |
| dorong_maks_per_motor_g_tanpa_kamera | 8.528 |
| duty_hover_3v5_tanpa_kamera | 0.9075 |
| tw_3v5_tanpa_kamera | 1.136 |
| feasible_3v5_tanpa_kamera | 1 |

![hover](hover.png)

- GAGAL: duty hover 0.96 > 0.6; T/W 3.7 V 1.07 < 2.0; T/W 3.5 V 0.98 < 1.6; tidak bisa melayang di 3.7 V (duty > 100%)
- Duty hover = motor terberat. T/W memakai sag baterai saat semua motor 100%.
- Dorong maks per motor 8.5 g (3.7 V) dari parameter motor/prop placeholder; ukur motor lalu jalankan fit_motor.py.

## check_beban_motor — OK

motor terberat M1 +3.7% dari rata-rata, duty 0.96, sisa kendali -0.05 (batas firmware duty 0.914)

| Besaran | Nilai |
|---|---|
| beban_maks | 0.03737 |
| duty_motor_terberat | 0.9646 |
| sisa_kendali | -0.05058 |
| T_M1_g | 8.265 |
| T_M2_g | 8.013 |
| T_M3_g | 7.67 |
| T_M4_g | 7.922 |

- Dari trim hover 3.7 V, konfigurasi dengan kamera.
- Sisa kendali = duty maks firmware (0.914, dari MAX_THRUST 60000) - duty motor terberat; negatif berarti motor itu tidak bisa lagi diberi tambahan dorong.

## check_arah — OK

semua sumbu terkoreksi, arah prop README cocok

| Besaran | Nilai |
|---|---|
| peluruhan_roll | 0.0978 |
| peluruhan_pitch | 0.08808 |
| peluruhan_yaw | 0.0495 |
| yaw_ikut_setpoint | 1.021 |

![arah](arah.png)

- Arah prop README (M1/M3 CCW, M2/M4 CW) cocok dengan mixer ESP-Drone.
- Setpoint yaw rate firmware = -(yaw rate aplikasi) ('legacy rate input is inverted').

## check_imu_orientasi — OK

remap analitik stabil; kode sumbu bawaan membuat drone tidak stabil -> ubah baris langkah 2.4: gyro.y, gyro.z, acc.y, acc.z (dengan asumsi sumbu datasheet; uji meja tetap perlu)

| Besaran | Nilai |
|---|---|
| stabil_analitik | 1 |
| stabil_bawaan | 0 |
| waktu_divergen_bawaan_s | 0.216 |

![imu_orientasi](imu_orientasi.png)

- Remap analitik dari PCB (U3 sisi B): perm (1, 0, 2), tanda (-1, -1, -1) (terhadap register chip).
- Kode bawaan firmware (langkah 2.1 + 2.4): perm (1, 0, 2), tanda (-1, 1, 1) -> TIDAK stabil (terbalik: roll 156, pitch -89 derajat pada t=0.216 s)
- Perubahan yang dibutuhkan di sensors_mpu6050_hm5883L_ms5611.c langkah 2.4 (langkah 2.1 dibiarkan):
-     sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;
-     sensorData.gyro.y = -(gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;
-     sensorData.gyro.z = -(gyroRaw.z - gyroBias.z) * SENSORS_DEG_PER_LSB_CFG;
-     accScaled.x = -(accelRaw.x) * SENSORS_G_PER_LSB_CFG / accScale;
-     accScaled.y = -(accelRaw.y) * SENSORS_G_PER_LSB_CFG / accScale;
-     accScaled.z = -(accelRaw.z) * SENSORS_G_PER_LSB_CFG / accScale;
- PENTING (asumsi): arah sumbu chip diturunkan dari posisi pad U3 di PCB DITAMBAH konvensi sumbu datasheet MPU-6050 (pin 1 kiri-atas, +X ke kanan, +Y ke atas, +Z keluar muka atas, dilihat dari atas). Konvensi datasheet itu belum dicek ulang ke PDF. Model sensor dan remap analitik memakai asumsi yang sama, jadi simulasi hanya membuktikan rantai tanda firmware, bukan konvensi datasheet.
- Uji meja sebelum terbang (tanpa prop, lihat log sudut di aplikasi): sisi kanan diturunkan -> roll +; hidung dinaikkan -> pitch +; diputar berlawanan jarum jam dilihat dari atas -> yaw bertambah.

## check_margin — GAGAL

roll PM 14 deg / GM 8.1 dB @ 8.5 Hz; pitch PM 15 deg; yaw PM 73 deg

| Besaran | Nilai |
|---|---|
| roll_sudut_pm_deg | 14.46 |
| roll_sudut_gm_db | 8.088 |
| roll_sudut_wc_hz | 8.535 |
| pitch_sudut_pm_deg | 15.05 |
| pitch_sudut_gm_db | 9.084 |
| pitch_sudut_wc_hz | 7.936 |
| roll_rate_pm_deg | 19.92 |
| roll_rate_gm_db | 8.987 |
| roll_rate_wc_hz | 8.459 |
| pitch_rate_pm_deg | 21.22 |
| pitch_rate_gm_db | 9.865 |
| pitch_rate_wc_hz | 7.876 |
| yaw_rate_pm_deg | 72.93 |
| yaw_rate_gm_db | 11.43 |
| yaw_rate_wc_hz | 7.385 |

![margin_bode](margin_bode.png)

- roll_sudut: PM 14 deg, GM 8.1 dB
- pitch_sudut: PM 15 deg, GM 9.1 dB
- roll_rate: PM 20 deg, GM 9.0 dB
- pitch_rate: PM 21 deg, GM 9.9 dB
- Ambang: PM >= 45 deg, GM >= 6 dB.
- Loop diputus di masukan mixer (injeksi multisine). 'sudut' = kaskade sudut+rate (mode aplikasi); 'rate' = roll/pitch mode rate. Yaw selalu mode bawaan (sudut yaw dari integrasi setpoint rate).
- Konstanta waktu motor (j_rotor placeholder) paling menentukan fase di sekitar crossover; lihat check_kepekaan.

## check_langkah — GAGAL

roll overshoot 4%, menetap 0.73 s; pitch 5%; yaw 6%; drift estimator roll +5.7 deg

| Besaran | Nilai |
|---|---|
| roll_drift_estimator_deg | 5.668 |
| roll_overshoot | 0.04132 |
| roll_menetap_s | 0.726 |
| roll_jenuh_s | 0 |
| pitch_drift_estimator_deg | 5.667 |
| pitch_overshoot | 0.04618 |
| pitch_menetap_s | 0.702 |
| pitch_jenuh_s | 0 |
| yaw_overshoot | 0.05676 |
| yaw_menetap_s | inf |
| yaw_jenuh_s | 0 |

![langkah](langkah.png)

- roll: overshoot 4%, menetap 0.73 s, jenuh 0 ms
- pitch: overshoot 5%, menetap 0.70 s, jenuh 0 ms
- yaw: overshoot 6%, menetap inf s, jenuh 0 ms
- Drift estimator: saat ditahan miring 20 deg drone berakselerasi ke samping; akselerometer hanya merasakan dorong, sehingga filter Mahony menyeret estimasi. Sudut sebenarnya akhirnya +5.7 deg (roll) dan +5.7 deg (pitch) dari estimasi. Ini perilaku nyata complementary filter, bukan kesalahan pengendali.
- Ambang: overshoot <= 20%, menetap (pita 2%) <= 0.5 s, jenuh <= 50 ms.
- Yaw: aplikasi +180 deg/s = setpoint firmware -180 deg/s (input legacy dibalik).

## check_hembusan — OK

hembusan 3 m/s: depan miring 2.1 deg, samping 2.1 deg, pulih 0.00 s

| Besaran | Nilai |
|---|---|
| depan_miring_maks_deg | 2.132 |
| depan_pulih_s | 0 |
| samping_miring_maks_deg | 2.088 |
| samping_pulih_s | 0 |

![hembusan](hembusan.png)

- Hembusan 1-cos 0.5 s; pulih dihitung dari akhir hembusan, toleransi 2 deg.
- Torsi angin berasal dari drag rotor di hub prop (k_rotor_drag placeholder).

## check_benturan — GAGAL

lonjakan 500 deg/s: roll miring 24 deg pulih 0.85 s, pitch pulih 0.79 s

| Besaran | Nilai |
|---|---|
| roll_miring_maks_deg | 24.05 |
| roll_pulih_s | 0.848 |
| pitch_miring_maks_deg | 25.3 |
| pitch_pulih_s | 0.789 |

![benturan](benturan.png)

- roll: miring 24 deg, pulih 0.85 s
- pitch: miring 25 deg, pulih 0.79 s
- Ambang: pulih <= 0.5 s ke |sudut| < 2 deg, tidak terbalik.

## check_motor_lemah — OK

motor 90% bergiliran: galat tunak maks 0.18 deg

| Besaran | Nilai |
|---|---|
| M1_galat_deg | 0.1786 |
| M1_yaw_dps | 0.07892 |
| M2_galat_deg | 0.1756 |
| M2_yaw_dps | 0.05248 |
| M3_galat_deg | 0.07428 |
| M3_yaw_dps | 0.04847 |
| M4_galat_deg | 0.1429 |
| M4_yaw_dps | 0.05202 |

![motor_lemah](motor_lemah.png)

- Ambang: galat tunak <= 2 deg dan |yaw rate| <= 5 deg/s (rata-rata 1 s terakhir).

## check_baterai — GAGAL

PM roll 14-15 deg (kompensasi mati), 17-17 deg (nyala); duty hover 0.54 -> 0.66

| Besaran | Nilai |
|---|---|
| duty_4.2V_tanpa | 0.5428 |
| pm_4.2V_tanpa | 13.75 |
| overshoot_4.2V_tanpa | 0.04194 |
| drift_4.2V_tanpa | 5.689 |
| duty_4.0V_tanpa | 0.5726 |
| pm_4.0V_tanpa | 13.92 |
| overshoot_4.0V_tanpa | 0.04045 |
| drift_4.0V_tanpa | 5.68 |
| duty_3.8V_tanpa | 0.6061 |
| pm_3.8V_tanpa | 14.17 |
| overshoot_3.8V_tanpa | 0.04132 |
| drift_3.8V_tanpa | 5.668 |
| duty_3.7V_tanpa | 0.6244 |
| pm_3.7V_tanpa | 14.63 |
| overshoot_3.7V_tanpa | 0.04099 |
| drift_3.7V_tanpa | 5.667 |
| duty_3.6V_tanpa | 0.6439 |
| pm_3.6V_tanpa | 14.7 |
| overshoot_3.6V_tanpa | 0.03966 |
| drift_3.6V_tanpa | 5.661 |
| duty_3.5V_tanpa | 0.6648 |
| pm_3.5V_tanpa | 14.72 |
| overshoot_3.5V_tanpa | 0.03985 |
| drift_3.5V_tanpa | 5.657 |
| duty_4.2V_komp | 0.5428 |
| pm_4.2V_komp | 16.63 |
| overshoot_4.2V_komp | 0.03261 |
| drift_4.2V_komp | 5.536 |
| duty_4.0V_komp | 0.5726 |
| pm_4.0V_komp | 16.69 |
| overshoot_4.0V_komp | 0.03433 |
| drift_4.0V_komp | 5.54 |
| duty_3.8V_komp | 0.6061 |
| pm_3.8V_komp | 16.7 |
| overshoot_3.8V_komp | 0.03151 |
| drift_3.8V_komp | 5.537 |
| duty_3.7V_komp | 0.6244 |
| pm_3.7V_komp | 16.62 |
| overshoot_3.7V_komp | 0.03234 |
| drift_3.7V_komp | 5.54 |
| duty_3.6V_komp | 0.6439 |
| pm_3.6V_komp | 16.55 |
| overshoot_3.6V_komp | 0.03201 |
| drift_3.6V_komp | 5.54 |
| duty_3.5V_komp | 0.6648 |
| pm_3.5V_komp | 16.67 |
| overshoot_3.5V_komp | 0.03229 |
| drift_3.5V_komp | 5.537 |

![baterai](baterai.png)

- 4.2V_tanpa: PM 14 deg
- 4.0V_tanpa: PM 14 deg
- 3.8V_tanpa: PM 14 deg
- 3.7V_tanpa: PM 15 deg
- 3.6V_tanpa: PM 15 deg
- 3.5V_tanpa: PM 15 deg
- 4.2V_komp: PM 17 deg
- 4.0V_komp: PM 17 deg
- 3.8V_komp: PM 17 deg
- 3.7V_komp: PM 17 deg
- 3.6V_komp: PM 17 deg
- 3.5V_komp: PM 17 deg
- Kompensasi = ENABLE_THRUST_BAT_COMPENSATED di motors.h (default mati). Kurvanya kurva motor Crazyflie (65536 = 40 g), bukan motor ini.
- Tegangan yang dipakai kompensasi = pmGetBatteryVoltage(): satu sampel tiap 100 ms, ditahan (pm_esplane.c pmTask), seperti di firmware.
- Overshoot dan drift memakai ukuran yang sama dengan check_langkah (sudut estimasi firmware).

## check_kepekaan — INFO

PM roll 1-16 deg di semua variasi; terburuk: extra_delay_ms=5

| Besaran | Nilai |
|---|---|
| acuan_pm_deg | 14.17 |
| acuan_gm_db | 8.096 |
| acuan_tw_3v7 | 2 |
| thrust_scale=0.7_pm_deg | 15.94 |
| thrust_scale=0.7_gm_db | 10.05 |
| thrust_scale=0.7_tw_3v7 | 1.4 |
| thrust_scale=1.3_pm_deg | 13.11 |
| thrust_scale=1.3_gm_db | 6.658 |
| thrust_scale=1.3_tw_3v7 | 2.6 |
| inertia_scale=0.7_pm_deg | 11.8 |
| inertia_scale=0.7_gm_db | 5.006 |
| inertia_scale=0.7_tw_3v7 | 2 |
| inertia_scale=1.3_pm_deg | 15.33 |
| inertia_scale=1.3_gm_db | 10.33 |
| inertia_scale=1.3_tw_3v7 | 2 |
| j_scale=0.5_pm_deg | 16.07 |
| j_scale=0.5_gm_db | 3.853 |
| j_scale=0.5_tw_3v7 | 2 |
| j_scale=2_pm_deg | 6.224 |
| j_scale=2_gm_db | -9.45 |
| j_scale=2_tw_3v7 | 2 |
| extra_delay_ms=2_pm_deg | 8.448 |
| extra_delay_ms=2_gm_db | 4.694 |
| extra_delay_ms=2_tw_3v7 | 2 |
| extra_delay_ms=5_pm_deg | 0.6442 |
| extra_delay_ms=5_gm_db | 0.3295 |
| extra_delay_ms=5_tw_3v7 | 2 |

![kepekaan](kepekaan.png)

- thrust_scale relatif terhadap konfigurasi dinamis; inersia, j_rotor (konstanta waktu motor), dan delay tambahan absolut.
- acuan: PM 14 deg, GM 8.1 dB, T/W 2.00  <- GAGAL
- thrust_scale=0.7: PM 16 deg, GM 10.0 dB, T/W 1.40  <- GAGAL
- thrust_scale=1.3: PM 13 deg, GM 6.7 dB, T/W 2.60  <- GAGAL
- inertia_scale=0.7: PM 12 deg, GM 5.0 dB, T/W 2.00  <- GAGAL
- inertia_scale=1.3: PM 15 deg, GM 10.3 dB, T/W 2.00  <- GAGAL
- j_scale=0.5: PM 16 deg, GM 3.9 dB, T/W 2.00  <- GAGAL
- j_scale=2: PM 6 deg, GM -9.4 dB, T/W 2.00  <- GAGAL
- extra_delay_ms=2: PM 8 deg, GM 4.7 dB, T/W 2.00  <- GAGAL
- extra_delay_ms=5: PM 1 deg, GM 0.3 dB, T/W 2.00  <- GAGAL

## check_sapuan_gain — INFO

PM terbaik x0.5 (21 deg); divergen pertama tidak ada; prediksi linear cocok 6/6

| Besaran | Nilai |
|---|---|
| gain=0.5_pm_deg | 21.15 |
| gain=0.5_gm_db | 14.39 |
| gain=0.5_stabil | 1 |
| gain=0.75_pm_deg | 17.43 |
| gain=0.75_gm_db | 10.78 |
| gain=0.75_stabil | 1 |
| gain=1_pm_deg | 14.17 |
| gain=1_gm_db | 8.096 |
| gain=1_stabil | 1 |
| gain=1.25_pm_deg | 11.42 |
| gain=1.25_gm_db | 5.941 |
| gain=1.25_stabil | 1 |
| gain=1.5_pm_deg | 8.53 |
| gain=1.5_gm_db | 4.045 |
| gain=1.5_stabil | 1 |
| gain=2_pm_deg | 2.436 |
| gain=2_gm_db | 1.01 |
| gain=2_stabil | 1 |
| skala_divergen_pertama | nan |
| prediksi_linear_cocok | 6 |

![sapuan_gain](sapuan_gain.png)

- skala x0.5: PM 21 deg, GM 14.4 dB, simulasi stabil
- skala x0.75: PM 17 deg, GM 10.8 dB, simulasi stabil
- skala x1: PM 14 deg, GM 8.1 dB, simulasi stabil
- skala x1.25: PM 11 deg, GM 5.9 dB, simulasi stabil
- skala x1.5: PM 9 deg, GM 4.0 dB, simulasi stabil
- skala x2: PM 2 deg, GM 1.0 dB, simulasi stabil
- Prediksi linear (GM > 0 dB = stabil) cocok dengan simulasi waktu di 6/6 skala.
- Gain roll/pitch (sudut + rate) diskalakan bersama. Ini bukan tuning otomatis; hanya peta rentang aman.

## check_getaran — INFO

simpangan duty 0.0016 -> 0.0016 (tanpa -> 1 g getaran)

| Besaran | Nilai |
|---|---|
| getaran=0g_std_duty | 0.001589 |
| getaran=0g_std_roll_deg | 0.1144 |
| getaran=0.5g_std_duty | 0.001546 |
| getaran=0.5g_std_roll_deg | 0.1141 |
| getaran=1g_std_duty | 0.001568 |
| getaran=1g_std_roll_deg | 0.1145 |

- getaran 0 g: simpangan duty motor 0.0016, roll 0.114 deg
- getaran 0.5 g: simpangan duty motor 0.0015, roll 0.114 deg
- getaran 1 g: simpangan duty motor 0.0016, roll 0.115 deg
- Amplitudo getaran asli belum diketahui; getaran masuk ke akselerometer, gyro dimodelkan bersih.

## check_lepas_landas — INFO

efek tanah x1.05 dorong saat diam; terangkat, sampai 0.5 m, miring maks 0.7 deg

| Besaran | Nilai |
|---|---|
| faktor_efek_tanah_diam | 1.05 |
| duty_hover_luar | 0.594 |
| duty_hover_di_tanah_perkiraan | 0.5796 |
| terangkat | 1 |
| sampai_0.5m | 1 |
| miring_maks_deg | 0.7384 |

![lepas_landas](lepas_landas.png)

- Lepas landas dari tanah dengan pembantu ketinggian (alat uji) ke 0.5 m.
- Efek tanah: Cheeseman-Bennett, bidang prop setinggi prop_z + 9.2 mm (dasar tray) di atas tanah.

## Parameter belum pasti

Hasil di atas bergantung pada 21 parameter placeholder berikut. Data ukur motor (`data/motor_fit.json`) dipakai: **tidak**.

| Nama | Nilai | Rentang | Satuan | Sumber |
|---|---|---|---|---|
| `m_battery` | 7.5 | 6.5–8.5 | g | LiPo 1S 300 mAh umum |
| `m_motor` | 2.1 | 1.8–2.8 | g | coreless 0716 umum; 0720 ~2.6 g |
| `m_prop` | 0.25 | 0.2–0.35 | g | prop 31 mm 4 bilah |
| `m_fc` | 2.6 | 2–3.5 | g | PCB FR4 1.0 mm ~1.5 g + komponen |
| `m_wires` | 0.6 | 0.3–1 | g | kabel motor, baterai, kamera |
| `m_screws` | 0.4 | 0.2–0.6 | g | 4 sekrup FC |
| `kv` | 19000 | 15000–23000 | rpm/V | listing coreless 0716 untuk whoop |
| `r_motor` | 1 | 0.6–1.6 | ohm | hambatan lilitan |
| `i0` | 0.08 | 0.04–0.15 | A | arus tanpa beban (gesekan) |
| `j_rotor` | 2.2e-08 | 1.1e-08–4.4e-08 | kg m2 | rotor 0.5 g r 2.5 mm + prop 31 mm |
| `r_wire_motor` | 0.03 | 0.02–0.06 | ohm | kabel motor + pad |
| `ct` | 0.12 | 0.084–0.156 | - | koefisien dorong prop kecil (T = ct rho n2 D4) |
| `cq` | 0.012 | 0.008–0.016 | - | koefisien torsi prop kecil (Q = cq rho n2 D5) |
| `duct_factor` | 1 | 0.9–1.2 | - | pengaruh duct pada dorong |
| `r_int` | 0.15 | 0.08–0.3 | ohm | hambatan dalam LiPo kecil |
| `r_path` | 0.07 | 0.05–0.1 | ohm | Q5 DMG2305UX + kabel J1 |
| `i_elec` | 0.15 | 0.1–0.25 | A | ESP32-S3 WiFi + LED + IMU |
| `k_rotor_drag` | 0.1 | 0.05–0.2 | s/m | drag rotor: F = -k T v_horizontal |
| `cda_xy` | 0.0015 | 0.001–0.003 | m2 | Cd*A samping |
| `cda_z` | 0.005 | 0.003–0.008 | m2 | Cd*A atas (duct) |
| `gyro_bias` | 3 | 0–20 | deg/s | datasheet: toleransi awal +-20 |

## Cara mengukur motor (mengganti placeholder)

1. Pasang satu motor + prop **terbalik** di atas timbangan dapur (dorong menekan timbangan), jauh dari dinding.
2. Naikkan duty bertahap (misalnya 0.3, 0.5, 0.7, 0.9, 1.0) pada beberapa tegangan baterai (penuh, setengah, hampir habis).
3. Catat `tegangan,duty,gram` (dan `arus` kalau ada amperemeter) ke `data/ukur_motor.csv`; contoh format di `data/contoh_ukur_motor.csv`.
4. Jalankan `D:\Anaconda\python.exe fit_motor.py data\ukur_motor.csv`, lalu `run_checks.py` lagi. Parameter motor berubah status menjadi `ukur`.

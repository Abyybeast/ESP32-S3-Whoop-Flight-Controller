"""Ambang lulus cek simulasi (usulan Claude, DESAIN.md bagian 8.6). Ubah di sini saja."""

HOVER_DUTY_MAKS = 0.60; TW_MIN_3V7 = 2.0; TW_MIN_3V5 = 1.6; BEBAN_MOTOR_MAKS = 0.10
PM_MIN_DEG = 45.0; GM_MIN_DB = 6.0
LANGKAH_SUDUT_DEG = 20.0; LANGKAH_YAW_DPS = 180.0; OVERSHOOT_MAKS = 0.20; MENETAP_MAKS_S = 0.5; PITA_MENETAP = 0.02; SATURASI_MAKS_S = 0.050
HEMBUSAN_MPS = 3.0; HEMBUSAN_DURASI_S = 0.5; MIRING_MAKS_DEG = 30.0; PULIH_HEMBUSAN_S = 1.0
BENTURAN_DPS = 500.0; PULIH_BENTURAN_S = 0.5; PULIH_TOL_DEG = 2.0
MOTOR_LEMAH = 0.90; GALAT_TUNAK_MAKS_DEG = 2.0
BATERAI_V = [4.2, 4.0, 3.8, 3.7, 3.6, 3.5]
KEPEKAAN = {"thrust_scale": [0.7, 1.3], "inertia_scale": [0.7, 1.3], "j_scale": [0.5, 2.0], "extra_delay_ms": [2, 5]}  # delay: bilangan bulat ms (resolusi tik)
SKALA_GAIN = [0.5, 0.75, 1.0, 1.25, 1.5, 2.0]

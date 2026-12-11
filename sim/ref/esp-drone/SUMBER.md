# Sumber acuan ESP-Drone

- Repo: https://github.com/espressif/esp-drone
- Commit: `9d5a4f85199ea056f40472b2248e10dcb6988b5c` (master, push 2026-10-26)
- Diunduh: 2026-11-29 dari raw.githubusercontent.com
- python-control terpasang: 0.10.2

File ini hanya acuan baca. Terjemahan Python ada di `sim/firmware/`.

| File | Path di repo |
|---|---|
| `attitude_pid_controller.c` | `components/core/crazyflie/modules/src/attitude_pid_controller.c` |
| `commander.c` | `components/core/crazyflie/modules/src/commander.c` |
| `controller_pid.c` | `components/core/crazyflie/modules/src/controller_pid.c` |
| `crtp_commander_rpyt.c` | `components/core/crazyflie/modules/src/crtp_commander_rpyt.c` |
| `estimator.c` | `components/core/crazyflie/modules/src/estimator.c` |
| `estimator_complementary.c` | `components/core/crazyflie/modules/src/estimator_complementary.c` |
| `filter.c` | `components/core/crazyflie/utils/src/filter.c` |
| `motors.c` | `components/drivers/general/motors/motors.c` |
| `pid.c` | `components/core/crazyflie/modules/src/pid.c` |
| `platform_esp32.c` | `components/platform/platform_esp32.c` |
| `power_distribution_stock.c` | `components/core/crazyflie/modules/src/power_distribution_stock.c` |
| `sensfusion6.c` | `components/core/crazyflie/modules/src/sensfusion6.c` |
| `sensors_mpu6050_hm5883L_ms5611.c` | `components/core/crazyflie/hal/src/sensors_mpu6050_hm5883L_ms5611.c` |
| `stabilizer.c` | `components/core/crazyflie/modules/src/stabilizer.c` |
| `attitude_controller.h` | `components/core/crazyflie/modules/interface/attitude_controller.h` |
| `config.h` | `components/config/include/config.h` |
| `filter.h` | `components/core/crazyflie/utils/interface/filter.h` |
| `motors.h` | `components/drivers/general/motors/include/motors.h` |
| `mpu6050.h` | `components/drivers/i2c_devices/mpu6050/include/mpu6050.h` |
| `pid.h` | `components/core/crazyflie/modules/interface/pid.h` |
| `power_distribution.h` | `components/core/crazyflie/modules/interface/power_distribution.h` |
| `sensfusion6.h` | `components/core/crazyflie/modules/interface/sensfusion6.h` |
| `stabilizer_types.h` | `components/core/crazyflie/modules/interface/stabilizer_types.h` |

## Catatan

- `position_controller_pid.c` **tidak** diterjemahkan: di mode sudut (aplikasi HP, x/y/z disable) `actuatorThrust = setpoint.thrust`.

## Catatan placeholder motor (Task 4)

Dengan parameter placeholder (`params.py`): dorong maksimum per motor 11.3 g pada 3.7 V (54 775 rpm, 0.76 A) dan 14.0 g pada 4.2 V (60 960 rpm, 0.93 A). Total ~45 g pada 3.7 V untuk drone ~31.9 g, jadi rasio dorong/berat ~1.4. Angka ini hanya perkiraan; ganti dengan hasil timbangan lewat `fit_motor.py`.

## File tambahan (review akhir)

| File | Path di repo |
|---|---|
| `pm_esplane.c` | `components/core/crazyflie/hal/src/pm_esplane.c` |
| `pm_esplane.h` | `components/core/crazyflie/hal/interface/pm_esplane.h` |
| `adc_esp32.c` | `components/drivers/general/adc/adc_esp32.c` |
| `commander.h` | `components/core/crazyflie/modules/interface/commander.h` |

Tambahan (review akhir, 2026-11-29): tiga file pertama di atas diunduh dari commit yang sama untuk meniru cara firmware membaca tegangan baterai: `pmTask` mengambil satu bacaan ADC (rata-rata multisampel sesaat) setiap 100 ms (`vTaskDelay(M2T(100))`) lalu menahannya; `pmGetBatteryVoltage()` mengembalikan nilai tahanan itu. Diterjemahkan di `sim/firmware/pm.py`.

`commander.h` (simulator terbang, 2026-11-29): nilai `COMMANDER_WDT_TIMEOUT_STABILIZE` = M2T(500) dan `..._SHUTDOWN` = M2T(2000) untuk watchdog di `sim/firmware/commander.py` (terjemahan `commander.c` baris 73–135).

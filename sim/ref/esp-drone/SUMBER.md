# ESP-Drone reference sources

- Repo: https://github.com/espressif/esp-drone
- Commit: `9d5a4f85199ea056f40472b2248e10dcb6988b5c` (master, pushed 2026-10-26)
- Downloaded: 2026-11-29 from raw.githubusercontent.com
- python-control installed: 0.10.2

These files are reading references only. The Python translation is in `sim/firmware/`.

| File | Path in the repo |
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

## Notes

- `position_controller_pid.c` is **not** translated: in angle mode (phone app, x/y/z disabled) `actuatorThrust = setpoint.thrust`.

## Motor placeholder note (Task 4)

With the placeholder parameters (`params.py`): maximum thrust per motor 11.3 g at 3.7 V (54 775 rpm, 0.76 A) and 14.0 g at 4.2 V (60 960 rpm, 0.93 A). Total ~45 g at 3.7 V for a ~31.9 g drone, so a thrust-to-weight ratio of ~1.4. These numbers are estimates only; replace them with scale measurements through `fit_motor.py`.

## Additional files (final review)

| File | Path in the repo |
|---|---|
| `pm_esplane.c` | `components/core/crazyflie/hal/src/pm_esplane.c` |
| `pm_esplane.h` | `components/core/crazyflie/hal/interface/pm_esplane.h` |
| `adc_esp32.c` | `components/drivers/general/adc/adc_esp32.c` |
| `commander.h` | `components/core/crazyflie/modules/interface/commander.h` |

Added (final review, 2026-11-29): the first three files above were downloaded from the same commit to mimic how the firmware reads the battery voltage: `pmTask` takes one ADC reading (an instantaneous multisample average) every 100 ms (`vTaskDelay(M2T(100))`) and holds it; `pmGetBatteryVoltage()` returns that held value. Translated in `sim/firmware/pm.py`.

`commander.h` (flight simulator, 2026-11-29): the values `COMMANDER_WDT_TIMEOUT_STABILIZE` = M2T(500) and `..._SHUTDOWN` = M2T(2000) for the watchdog in `sim/firmware/commander.py` (translation of `commander.c` lines 73–135).

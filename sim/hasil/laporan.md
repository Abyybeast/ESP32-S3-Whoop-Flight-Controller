# Flight stability simulation report

Made 2026-11-30 00:52 by `sim/run_checks.py`. Translated to English from the script's Indonesian output; running `run_checks.py` again writes the report in Indonesian (status words: OK, GAGAL = FAIL, INFO).

## Firmware

- ESP-Drone commit `9d5a4f85199ea056f40472b2248e10dcb6988b5c` (`9d5a4f8`), target `CONFIG_TARGET_ESP32_S2_DRONE_V1_2`.
- PID gains used (read from `ref/esp-drone/pid.h`):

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

> **Important:** with the placeholder motors, T/W at 3.7 V is only 1.07. The dynamic checks use thrust scaled **x1.87** (as if the motors reached T/W 2), so the controller's stability can still be judged. The power shortfall is reported by `check_hover`.

## Summary

| Check | Status | Summary |
|---|---|---|
| `check_massa` (mass) | **INFO** | mass 31.9 g (without camera 27.4 g); centre of mass x +0.36, y -0.50 mm from the motor centre, -6.8 mm from the prop plane |
| `check_hover` | **FAIL** | hover duty 0.96, T/W 1.07 (3.7 V) / 0.98 (3.5 V), current 2.27 A, ~6.3 minutes; without camera T/W 1.25 |
| `check_beban_motor` (motor load) | **OK** | heaviest motor M1 +3.7% above the average, duty 0.96, control margin -0.05 (firmware duty limit 0.914) |
| `check_arah` (directions) | **OK** | all axes corrected, README prop directions match |
| `check_imu_orientasi` (IMU orientation) | **OK** | analytic remap stable; the stock axis code makes the drone unstable -> change the step 2.4 lines: gyro.y, gyro.z, acc.y, acc.z (assuming the datasheet axes; a bench test is still needed) |
| `check_margin` | **FAIL** | roll PM 14 deg / GM 8.1 dB @ 8.5 Hz; pitch PM 15 deg; yaw PM 73 deg |
| `check_langkah` (step) | **FAIL** | roll overshoot 4%, settles in 0.73 s; pitch 5%; yaw 6%; estimator drift roll +5.7 deg |
| `check_hembusan` (gust) | **OK** | 3 m/s gust: front tilt 2.1 deg, side 2.1 deg, recovery 0.00 s |
| `check_benturan` (knock) | **FAIL** | 500 deg/s spike: roll tilts 24 deg, recovers in 0.85 s, pitch recovers in 0.79 s |
| `check_motor_lemah` (weak motor) | **OK** | each motor at 90% in turn: max steady-state error 0.18 deg |
| `check_baterai` (battery) | **FAIL** | roll PM 14-15 deg (compensation off), 17-17 deg (on); hover duty 0.54 -> 0.66 |
| `check_kepekaan` (sensitivity) | **INFO** | roll PM 1-16 deg across all variations; worst: extra_delay_ms=5 |
| `check_sapuan_gain` (gain sweep) | **INFO** | best PM at x0.5 (21 deg); no divergence found; linear prediction matches 6/6 |
| `check_getaran` (vibration) | **INFO** | duty deviation 0.0016 -> 0.0016 (none -> 1 g vibration) |
| `check_lepas_landas` (take-off) | **INFO** | ground effect x1.05 thrust at rest; lifted off, reached 0.5 m, max tilt 0.7 deg |

## check_massa (mass) — INFO

mass 31.9 g (without camera 27.4 g); centre of mass x +0.36, y -0.50 mm from the motor centre, -6.8 mm from the prop plane

| Quantity | Value |
|---|---|
| mass_g | 31.87 |
| com_x_mm | 0.3633 |
| com_y_mm | -0.4954 |
| com_z_mm | -6.751 |
| Ixx_gcm2 | 110.1 |
| Iyy_gcm2 | 123.1 |
| Izz_gcm2 | 198.7 |
| mass_g_without_camera | 27.4 |
| com_x_mm_without_camera | 0.05516 |
| com_y_mm_without_camera | -0.1809 |
| com_z_mm_without_camera | -8.844 |
| Ixx_gcm2_without_camera | 99.4 |
| Iyy_gcm2_without_camera | 112.7 |
| Izz_gcm2_without_camera | 196.2 |

- Body axes: x front, y left, z up. Inertia about the centre of mass.

## check_hover — FAIL

hover duty 0.96, T/W 1.07 (3.7 V) / 0.98 (3.5 V), current 2.27 A, ~6.3 minutes; without camera T/W 1.25

| Quantity | Value |
|---|---|
| hover_duty_3v7 | 0.9646 |
| tw_3v7 | 1.07 |
| feasible_3v7 | 0 |
| hover_current_A | 2.274 |
| flight_time_min | 6.331 |
| max_thrust_per_motor_g | 8.528 |
| hover_duty_3v5 | 1.038 |
| tw_3v5 | 0.9768 |
| feasible_3v5 | 0 |
| hover_duty_3v7_without_camera | 0.8451 |
| tw_3v7_without_camera | 1.245 |
| feasible_3v7_without_camera | 1 |
| hover_current_A_without_camera | 1.812 |
| flight_time_min_without_camera | 7.947 |
| max_thrust_per_motor_g_without_camera | 8.528 |
| hover_duty_3v5_without_camera | 0.9075 |
| tw_3v5_without_camera | 1.136 |
| feasible_3v5_without_camera | 1 |

![hover](hover.png)

- FAIL: hover duty 0.96 > 0.6; T/W at 3.7 V 1.07 < 2.0; T/W at 3.5 V 0.98 < 1.6; cannot hover at 3.7 V (duty > 100%)
- Hover duty = the heaviest-loaded motor. T/W uses the battery sag with all motors at 100%.
- Max thrust per motor 8.5 g (3.7 V) from the placeholder motor/prop parameters; measure the motor, then run fit_motor.py.

## check_beban_motor (motor load) — OK

heaviest motor M1 +3.7% above the average, duty 0.96, control margin -0.05 (firmware duty limit 0.914)

| Quantity | Value |
|---|---|
| max_load | 0.03737 |
| heaviest_motor_duty | 0.9646 |
| control_margin | -0.05058 |
| T_M1_g | 8.265 |
| T_M2_g | 8.013 |
| T_M3_g | 7.67 |
| T_M4_g | 7.922 |

- From the 3.7 V hover trim, configuration with the camera.
- Control margin = the firmware's max duty (0.914, from MAX_THRUST 60000) - the heaviest motor's duty; negative means that motor cannot be given any more thrust.

## check_arah (directions) — OK

all axes corrected, README prop directions match

| Quantity | Value |
|---|---|
| decay_roll | 0.0978 |
| decay_pitch | 0.08808 |
| decay_yaw | 0.0495 |
| yaw_follows_setpoint | 1.021 |

![arah](arah.png)

- The README prop directions (M1/M3 CCW, M2/M4 CW) match the ESP-Drone mixer.
- Firmware yaw rate setpoint = -(app yaw rate) ('legacy rate input is inverted').

## check_imu_orientasi (IMU orientation) — OK

analytic remap stable; the stock axis code makes the drone unstable -> change the step 2.4 lines: gyro.y, gyro.z, acc.y, acc.z (assuming the datasheet axes; a bench test is still needed)

| Quantity | Value |
|---|---|
| analytic_stable | 1 |
| stock_stable | 0 |
| stock_divergence_time_s | 0.216 |

![imu_orientasi](imu_orientasi.png)

- Analytic remap from the PCB (U3 on side B): perm (1, 0, 2), signs (-1, -1, -1) (relative to the chip registers).
- Firmware stock code (steps 2.1 + 2.4): perm (1, 0, 2), signs (-1, 1, 1) -> NOT stable (flipped: roll 156, pitch -89 degrees at t=0.216 s)
- Change needed in sensors_mpu6050_hm5883L_ms5611.c step 2.4 (step 2.1 stays):
-     sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;
-     sensorData.gyro.y = -(gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;
-     sensorData.gyro.z = -(gyroRaw.z - gyroBias.z) * SENSORS_DEG_PER_LSB_CFG;
-     accScaled.x = -(accelRaw.x) * SENSORS_G_PER_LSB_CFG / accScale;
-     accScaled.y = -(accelRaw.y) * SENSORS_G_PER_LSB_CFG / accScale;
-     accScaled.z = -(accelRaw.z) * SENSORS_G_PER_LSB_CFG / accScale;
- IMPORTANT (assumption): the chip axis directions are derived from the position of U3's pads on the PCB PLUS the MPU-6050 datasheet axis convention (pin 1 top-left, +X right, +Y up, +Z out of the top face, seen from above). That datasheet convention has not been rechecked against the PDF. The sensor model and the analytic remap use the same assumption, so the simulation only proves the firmware's sign chain, not the datasheet convention.
- Bench test before flying (no props, watch the angle log in the app): lower the right side -> roll +; raise the nose -> pitch +; turn counter-clockwise seen from above -> yaw increases.

## check_margin — FAIL

roll PM 14 deg / GM 8.1 dB @ 8.5 Hz; pitch PM 15 deg; yaw PM 73 deg

| Quantity | Value |
|---|---|
| roll_angle_pm_deg | 14.46 |
| roll_angle_gm_db | 8.088 |
| roll_angle_wc_hz | 8.535 |
| pitch_angle_pm_deg | 15.05 |
| pitch_angle_gm_db | 9.084 |
| pitch_angle_wc_hz | 7.936 |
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

- roll_angle: PM 14 deg, GM 8.1 dB
- pitch_angle: PM 15 deg, GM 9.1 dB
- roll_rate: PM 20 deg, GM 9.0 dB
- pitch_rate: PM 21 deg, GM 9.9 dB
- Threshold: PM >= 45 deg, GM >= 6 dB.
- The loop is broken at the mixer input (multisine injection). 'angle' = angle+rate cascade (app mode); 'rate' = roll/pitch rate mode. Yaw is always in its stock mode (yaw angle from integrating the rate setpoint).
- The motor time constant (placeholder j_rotor) decides the phase around crossover most; see check_kepekaan.

## check_langkah (step) — FAIL

roll overshoot 4%, settles in 0.73 s; pitch 5%; yaw 6%; estimator drift roll +5.7 deg

| Quantity | Value |
|---|---|
| roll_estimator_drift_deg | 5.668 |
| roll_overshoot | 0.04132 |
| roll_settling_s | 0.726 |
| roll_saturated_s | 0 |
| pitch_estimator_drift_deg | 5.667 |
| pitch_overshoot | 0.04618 |
| pitch_settling_s | 0.702 |
| pitch_saturated_s | 0 |
| yaw_overshoot | 0.05676 |
| yaw_settling_s | inf |
| yaw_saturated_s | 0 |

![langkah](langkah.png)

- roll: overshoot 4%, settles in 0.73 s, saturated 0 ms
- pitch: overshoot 5%, settles in 0.70 s, saturated 0 ms
- yaw: overshoot 6%, settles in inf s, saturated 0 ms
- Estimator drift: held at a 20 deg tilt, the drone accelerates sideways; the accelerometer only feels thrust, so the Mahony filter drags the estimate. The true angle ends up +5.7 deg (roll) and +5.7 deg (pitch) from the estimate. This is real complementary-filter behaviour, not a controller fault.
- Threshold: overshoot <= 20%, settling (2% band) <= 0.5 s, saturation <= 50 ms.
- Yaw: app +180 deg/s = firmware setpoint -180 deg/s (legacy input inverted).

## check_hembusan (gust) — OK

3 m/s gust: front tilt 2.1 deg, side 2.1 deg, recovery 0.00 s

| Quantity | Value |
|---|---|
| front_max_tilt_deg | 2.132 |
| front_recovery_s | 0 |
| side_max_tilt_deg | 2.088 |
| side_recovery_s | 0 |

![hembusan](hembusan.png)

- 1-cos gust over 0.5 s; recovery counted from the end of the gust, 2 deg tolerance.
- The wind torque comes from rotor drag at the prop hubs (placeholder k_rotor_drag).

## check_benturan (knock) — FAIL

500 deg/s spike: roll tilts 24 deg, recovers in 0.85 s, pitch recovers in 0.79 s

| Quantity | Value |
|---|---|
| roll_max_tilt_deg | 24.05 |
| roll_recovery_s | 0.848 |
| pitch_max_tilt_deg | 25.3 |
| pitch_recovery_s | 0.789 |

![benturan](benturan.png)

- roll: tilts 24 deg, recovers in 0.85 s
- pitch: tilts 25 deg, recovers in 0.79 s
- Threshold: recovery <= 0.5 s to |angle| < 2 deg, no flip.

## check_motor_lemah (weak motor) — OK

each motor at 90% in turn: max steady-state error 0.18 deg

| Quantity | Value |
|---|---|
| M1_error_deg | 0.1786 |
| M1_yaw_dps | 0.07892 |
| M2_error_deg | 0.1756 |
| M2_yaw_dps | 0.05248 |
| M3_error_deg | 0.07428 |
| M3_yaw_dps | 0.04847 |
| M4_error_deg | 0.1429 |
| M4_yaw_dps | 0.05202 |

![motor_lemah](motor_lemah.png)

- Threshold: steady-state error <= 2 deg and |yaw rate| <= 5 deg/s (mean over the last 1 s).

## check_baterai (battery) — FAIL

roll PM 14-15 deg (compensation off), 17-17 deg (on); hover duty 0.54 -> 0.66

| Quantity | Value |
|---|---|
| duty_4.2V_off | 0.5428 |
| pm_4.2V_off | 13.75 |
| overshoot_4.2V_off | 0.04194 |
| drift_4.2V_off | 5.689 |
| duty_4.0V_off | 0.5726 |
| pm_4.0V_off | 13.92 |
| overshoot_4.0V_off | 0.04045 |
| drift_4.0V_off | 5.68 |
| duty_3.8V_off | 0.6061 |
| pm_3.8V_off | 14.17 |
| overshoot_3.8V_off | 0.04132 |
| drift_3.8V_off | 5.668 |
| duty_3.7V_off | 0.6244 |
| pm_3.7V_off | 14.63 |
| overshoot_3.7V_off | 0.04099 |
| drift_3.7V_off | 5.667 |
| duty_3.6V_off | 0.6439 |
| pm_3.6V_off | 14.7 |
| overshoot_3.6V_off | 0.03966 |
| drift_3.6V_off | 5.661 |
| duty_3.5V_off | 0.6648 |
| pm_3.5V_off | 14.72 |
| overshoot_3.5V_off | 0.03985 |
| drift_3.5V_off | 5.657 |
| duty_4.2V_comp | 0.5428 |
| pm_4.2V_comp | 16.63 |
| overshoot_4.2V_comp | 0.03261 |
| drift_4.2V_comp | 5.536 |
| duty_4.0V_comp | 0.5726 |
| pm_4.0V_comp | 16.69 |
| overshoot_4.0V_comp | 0.03433 |
| drift_4.0V_comp | 5.54 |
| duty_3.8V_comp | 0.6061 |
| pm_3.8V_comp | 16.7 |
| overshoot_3.8V_comp | 0.03151 |
| drift_3.8V_comp | 5.537 |
| duty_3.7V_comp | 0.6244 |
| pm_3.7V_comp | 16.62 |
| overshoot_3.7V_comp | 0.03234 |
| drift_3.7V_comp | 5.54 |
| duty_3.6V_comp | 0.6439 |
| pm_3.6V_comp | 16.55 |
| overshoot_3.6V_comp | 0.03201 |
| drift_3.6V_comp | 5.54 |
| duty_3.5V_comp | 0.6648 |
| pm_3.5V_comp | 16.67 |
| overshoot_3.5V_comp | 0.03229 |
| drift_3.5V_comp | 5.537 |

![baterai](baterai.png)

- 4.2V_off: PM 14 deg
- 4.0V_off: PM 14 deg
- 3.8V_off: PM 14 deg
- 3.7V_off: PM 15 deg
- 3.6V_off: PM 15 deg
- 3.5V_off: PM 15 deg
- 4.2V_comp: PM 17 deg
- 4.0V_comp: PM 17 deg
- 3.8V_comp: PM 17 deg
- 3.7V_comp: PM 17 deg
- 3.6V_comp: PM 17 deg
- 3.5V_comp: PM 17 deg
- Compensation = ENABLE_THRUST_BAT_COMPENSATED in motors.h (off by default). Its curve is the Crazyflie motor curve (65536 = 40 g), not this motor's.
- The voltage used by the compensation = pmGetBatteryVoltage(): one sample every 100 ms, held (pm_esplane.c pmTask), as in the firmware.
- Overshoot and drift use the same measures as check_langkah (the firmware's estimated angle).

## check_kepekaan (sensitivity) — INFO

roll PM 1-16 deg across all variations; worst: extra_delay_ms=5

| Quantity | Value |
|---|---|
| reference_pm_deg | 14.17 |
| reference_gm_db | 8.096 |
| reference_tw_3v7 | 2 |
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

- thrust_scale is relative to the dynamic configuration; inertia, j_rotor (motor time constant) and extra delay are absolute.
- reference: PM 14 deg, GM 8.1 dB, T/W 2.00  <- FAIL
- thrust_scale=0.7: PM 16 deg, GM 10.0 dB, T/W 1.40  <- FAIL
- thrust_scale=1.3: PM 13 deg, GM 6.7 dB, T/W 2.60  <- FAIL
- inertia_scale=0.7: PM 12 deg, GM 5.0 dB, T/W 2.00  <- FAIL
- inertia_scale=1.3: PM 15 deg, GM 10.3 dB, T/W 2.00  <- FAIL
- j_scale=0.5: PM 16 deg, GM 3.9 dB, T/W 2.00  <- FAIL
- j_scale=2: PM 6 deg, GM -9.4 dB, T/W 2.00  <- FAIL
- extra_delay_ms=2: PM 8 deg, GM 4.7 dB, T/W 2.00  <- FAIL
- extra_delay_ms=5: PM 1 deg, GM 0.3 dB, T/W 2.00  <- FAIL

## check_sapuan_gain (gain sweep) — INFO

best PM at x0.5 (21 deg); no divergence found; linear prediction matches 6/6

| Quantity | Value |
|---|---|
| gain=0.5_pm_deg | 21.15 |
| gain=0.5_gm_db | 14.39 |
| gain=0.5_stable | 1 |
| gain=0.75_pm_deg | 17.43 |
| gain=0.75_gm_db | 10.78 |
| gain=0.75_stable | 1 |
| gain=1_pm_deg | 14.17 |
| gain=1_gm_db | 8.096 |
| gain=1_stable | 1 |
| gain=1.25_pm_deg | 11.42 |
| gain=1.25_gm_db | 5.941 |
| gain=1.25_stable | 1 |
| gain=1.5_pm_deg | 8.53 |
| gain=1.5_gm_db | 4.045 |
| gain=1.5_stable | 1 |
| gain=2_pm_deg | 2.436 |
| gain=2_gm_db | 1.01 |
| gain=2_stable | 1 |
| first_divergent_scale | nan |
| linear_prediction_matches | 6 |

![sapuan_gain](sapuan_gain.png)

- scale x0.5: PM 21 deg, GM 14.4 dB, simulation stable
- scale x0.75: PM 17 deg, GM 10.8 dB, simulation stable
- scale x1: PM 14 deg, GM 8.1 dB, simulation stable
- scale x1.25: PM 11 deg, GM 5.9 dB, simulation stable
- scale x1.5: PM 9 deg, GM 4.0 dB, simulation stable
- scale x2: PM 2 deg, GM 1.0 dB, simulation stable
- The linear prediction (GM > 0 dB = stable) matches the time simulation at 6/6 scales.
- Roll/pitch gains (angle + rate) are scaled together. This is not automatic tuning; only a map of the safe range.

## check_getaran (vibration) — INFO

duty deviation 0.0016 -> 0.0016 (none -> 1 g vibration)

| Quantity | Value |
|---|---|
| vibration=0g_std_duty | 0.001589 |
| vibration=0g_std_roll_deg | 0.1144 |
| vibration=0.5g_std_duty | 0.001546 |
| vibration=0.5g_std_roll_deg | 0.1141 |
| vibration=1g_std_duty | 0.001568 |
| vibration=1g_std_roll_deg | 0.1145 |

- vibration 0 g: motor duty deviation 0.0016, roll 0.114 deg
- vibration 0.5 g: motor duty deviation 0.0015, roll 0.114 deg
- vibration 1 g: motor duty deviation 0.0016, roll 0.115 deg
- The real vibration amplitude is not known yet; vibration enters the accelerometer, the gyro is modelled clean.

## check_lepas_landas (take-off) — INFO

ground effect x1.05 thrust at rest; lifted off, reached 0.5 m, max tilt 0.7 deg

| Quantity | Value |
|---|---|
| ground_effect_factor_at_rest | 1.05 |
| hover_duty_out_of_ground_effect | 0.594 |
| hover_duty_on_ground_estimate | 0.5796 |
| lifted_off | 1 |
| reached_0.5m | 1 |
| max_tilt_deg | 0.7384 |

![lepas_landas](lepas_landas.png)

- Take-off from the ground with the altitude helper (test rig) to 0.5 m.
- Ground effect: Cheeseman-Bennett, prop plane at prop_z + 9.2 mm (tray bottom) above the ground.

## Uncertain parameters

The results above depend on the following 21 placeholder parameters. Measured motor data (`data/motor_fit.json`) used: **no**.

| Name | Value | Range | Unit | Source |
|---|---|---|---|---|
| `m_battery` | 7.5 | 6.5–8.5 | g | typical 1S 300 mAh LiPo |
| `m_motor` | 2.1 | 1.8–2.8 | g | typical 0716 coreless; 0720 ~2.6 g |
| `m_prop` | 0.25 | 0.2–0.35 | g | 31 mm 4-blade prop |
| `m_fc` | 2.6 | 2–3.5 | g | 1.0 mm FR4 PCB ~1.5 g + parts |
| `m_wires` | 0.6 | 0.3–1 | g | motor, battery and camera wires |
| `m_screws` | 0.4 | 0.2–0.6 | g | 4 FC screws |
| `kv` | 19000 | 15000–23000 | rpm/V | 0716 coreless whoop listing |
| `r_motor` | 1 | 0.6–1.6 | ohm | winding resistance |
| `i0` | 0.08 | 0.04–0.15 | A | no-load current (friction) |
| `j_rotor` | 2.2e-08 | 1.1e-08–4.4e-08 | kg m2 | 0.5 g rotor r 2.5 mm + 31 mm prop |
| `r_wire_motor` | 0.03 | 0.02–0.06 | ohm | motor wire + pad |
| `ct` | 0.12 | 0.084–0.156 | - | small-prop thrust coefficient (T = ct rho n2 D4) |
| `cq` | 0.012 | 0.008–0.016 | - | small-prop torque coefficient (Q = cq rho n2 D5) |
| `duct_factor` | 1 | 0.9–1.2 | - | effect of the duct on thrust |
| `r_int` | 0.15 | 0.08–0.3 | ohm | small LiPo internal resistance |
| `r_path` | 0.07 | 0.05–0.1 | ohm | Q5 DMG2305UX + J1 lead |
| `i_elec` | 0.15 | 0.1–0.25 | A | ESP32-S3 WiFi + LEDs + IMU |
| `k_rotor_drag` | 0.1 | 0.05–0.2 | s/m | rotor drag: F = -k T v_horizontal |
| `cda_xy` | 0.0015 | 0.001–0.003 | m2 | side Cd*A |
| `cda_z` | 0.005 | 0.003–0.008 | m2 | top Cd*A (ducts) |
| `gyro_bias` | 3 | 0–20 | deg/s | datasheet: initial tolerance +-20 |

## How to measure a motor (replacing the placeholders)

1. Mount one motor + prop **upside down** on a kitchen scale (thrust presses on the scale), away from walls.
2. Raise the duty in steps (for example 0.3, 0.5, 0.7, 0.9, 1.0) at several battery voltages (full, half, nearly empty).
3. Log `tegangan,duty,gram` (voltage, duty, grams; and `arus`, current, if you have an ammeter) to `data/ukur_motor.csv`; the format example is in `data/contoh_ukur_motor.csv`.
4. Run `D:\Anaconda\python.exe fit_motor.py data\ukur_motor.csv`, then `run_checks.py` again. The motor parameters change status to `ukur` (measured).

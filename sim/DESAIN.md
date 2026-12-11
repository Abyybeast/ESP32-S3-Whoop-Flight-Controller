# Design: flight stability simulation (Python)

Status: **approved by the user** (2026-11-29).

## 1. Purpose and reasons

The user wants to know **before the drone is built and flown** whether this 65 mm whoop is stable
with the ESP-Drone firmware, and under which conditions it starts to struggle. The simulation must be
free, carry no risk of damaging hardware, and be repeatable as often as needed, for example each time
the weight, the motors or the PID gains change.

What makes this simulation useful is **fidelity to the real drone**: geometry and mass from this
project, and **the controller logic from the ESP-Drone code itself**, not a generic PID. The result
must answer concrete questions as an OK/FAIL check list, like `3d/render.ps1`.

## 2. Goals

The simulation answers the following for this drone:

1. **Hover and power:** throttle (PWM duty) in hover, thrust-to-weight ratio, current, and estimated
   flight time on a 1S 300 mAh battery, with and without the camera.
2. **Centre of mass:** the shift of the centre of mass caused by the camera (3.6 g) and its mount at
   the front top, the load imbalance between motors, and the control margin left on the hardest-working
   motor.
3. **Controller stability:**
   - Phase margin and gain margin of the rate loop and the angle loop (roll, pitch, yaw), plus their
     bandwidth.
   - Step response: overshoot, settling time and oscillation.
4. **Disturbances:** gusts, knocks (angular rate spikes), and one motor 10% weaker, for each motor in
   turn.
5. **Battery:** behaviour from 4.2 V down to 3.5 V. The firmware's voltage compensation is **off by
   default** (`ENABLE_THRUST_BAT_COMPENSATED` is commented out in `motors.h`). Compare the results with
   compensation turned on.
6. **Sensors and directions:**
   - IMU noise, delay and filters as in the firmware.
   - **Orientation of the MPU-6050 on the bottom side of the PCB.** The firmware negates gyro.x and
     acc.x for the S2-Drone board. The simulation must show whether the stock axis code flips the drone
     at once, and which axis remap is correct for U3.
   - Sign consistency along the whole chain: IMU → estimator → PID → mixer → prop rotation. Prop
     directions are taken from the README (M1/M3 CCW, M2/M4 CW).
7. **Sensitivity:** how much the conclusions change if the uncertain parameters are off. The parameters:
   motor thrust ±30%, inertia ±30%, motor time constant ×0.5–×2, and 0–5 ms of extra delay. Plus a sweep
   of the PID gain scale 0.5–2× to see how far the gains are from the stability limit.
8. **Calibration from measurements:** if the user later weighs motor thrust (kitchen scale, duty vs
   grams at several voltages), one script refits the motor parameters from that CSV.

## 3. Non-goals (for this version)

- Flying the drone interactively (keyboard/gamepad) or a pretty 3D view. 2D plots are enough.
- FPV images, latency or WiFi dropouts from the phone.
- CFD or detailed duct aerodynamics. The duct is a thrust factor with an uncertainty range.
- Position hold or altitude hold. The board has no flow sensor, barometer or ToF, so the drone flies in
  angle mode with manual throttle.
- A Kalman estimator. The default is the complementary one (sensfusion6, Mahony), since there is no deck.
- Automatic PID tuning. The gain sweep shows the safe range but does not pick new gains.
- Compiling the original ESP-Drone C code. There is no compiler on this PC (see section 9).
- Random Monte Carlo. Per-parameter sensitivity sweeps first.

## 4. Anti-goals (failures even if it "runs")

- **Using a generic PID** or made-up gains instead of ESP-Drone's logic and gains. The results would
  mislead for the real drone.
- **Hiding uncertainty.** An "OK" report resting on estimated thrust numbers without saying so. Every
  report must list which parameters are still placeholders.
- **Changing design files** (`drone_fc.kicad_pcb`, `3d/*.scad`, STL). The simulation only reads.
- A simulation too slow to repeat. Target: all checks < 5 minutes on this PC.

## 5. Constraints

- Windows 11. **Anaconda Python 3.11 at `D:\Anaconda\python.exe`** (numpy, scipy and matplotlib are
  there). One extra package: `pip install control` (python-control, pure Python). KiCad's Python
  (`D:\KiCad\bin\python.exe`) is only used to export PCB data, because it has no matplotlib.
- No MATLAB, WSL/Linux or C compiler.
- Language of documents, comments and reports: Indonesian (at the time; the repository's documents
  are now in English).
- **The firmware source is pinned to ESP-Drone commit `9d5a4f85199ea056f40472b2248e10dcb6988b5c`**
  (master, 2026-10-26).
  - The 13 relevant source files (±128 KB) were read in the scratchpad. Once this design is approved,
    they are copied to `sim/ref/esp-drone/` as read-only references.
  - Plus a few files needed for the translation, downloaded from the same commit
    (raw.githubusercontent.com, < 300 KB in total): `stabilizer_types.h` (loop rates),
    `filter.c/.h` (lpf2p), `sensfusion6.h`, `estimator_complementary.c` (how the estimator uses
    sensfusion6 and its angle signs), `crtp_commander_rpyt.c` (how phone app commands become
    setpoints, including the yaw sign), and `attitude_controller.h`. If the translation needs other
    files, take them from the same commit and record them in `sim/ref/esp-drone/SUMBER.md`.
  - A full clone (±47 MB) is only needed later, for the firmware work (TODO 10).

## 6. Approaches considered

| | Approach | Pros | Cons |
|---|---|---|---|
| **A (chosen)** | A Python simulator for this drone, with the ESP-Drone controller translated line by line | Runs on the Anaconda already installed; gains and logic from the firmware that will be used; brushed motors + battery modelled from voltage; easy to turn into a check list | Simplified aerodynamics; the translation can drift from the C (mitigated by per-module tests and line references) |
| B | gym-pybullet-drones (Crazyflie model, parameters replaced) | Ready-made, has 3D, ground effect, downwash | A different Python imitation of the controller; RPM-based motors, not PWM/voltage; PyBullet on Windows needs conda-forge |
| C | CrazySim (original Crazyflie firmware SITL + Gazebo) | Real C code | Needs WSL2 + Ubuntu + Gazebo (several GB); the code is Crazyflie, not the ESP-Drone fork |
| — | PX4/ArduPilot + Gazebo | Big ecosystem | Tests other firmware; PX4 does not run on the ESP32, the ArduPilot ESP32 port is still experimental; needs Linux |
| — | MATLAB Simscape | Strong control-analysis tools | Paid and not installed; the controller would have to be rebuilt in Simulink |

**Chosen by the user: A** (2026-11-29).

## 7. What is known from the ESP-Drone source (commit above)

Build target: `CONFIG_TARGET_ESP32_S2_DRONE_V1_2` (config.h allows the ESP32-S3).

- **PID gains for this target** (`pid.h`):

  | Loop | Kp | Ki | Kd | Integral limit |
  |---|---|---|---|---|
  | Roll/pitch rate | 190 | 440 | 2.6 | 33.3 |
  | Yaw rate | 120 | 16.7 | 0 | 166.7 |
  | Roll/pitch angle | 5.3 | 2.5 | 0 | 20 |
  | Yaw angle | 6.0 | 1.0 | 0.35 | 360 |

- **Loop structure:**
  - Cascaded controller (`controller_pid.c`): the angle loop produces the desired rate, then the rate
    loop produces the roll/pitch/yaw commands.
  - The rate loop uses `gyro.x, -gyro.y, gyro.z`, so the pitch sign is flipped.
  - Thrust is divided by a tilt compensation.
  - Loop rates come from `RATE_MAIN_LOOP`, `ATTITUDE_RATE` and `POSITION_RATE`. Their definitions are
    in `stabilizer_types.h`; the builder takes the values from there (probably 1000/500/100 Hz).
- **Mixer** (`power_distribution_stock.c`, `QUAD_FORMATION_X`): `r = roll/2`, `p = pitch/2`.
  - m1 = T − r + p + y
  - m2 = T − r − p − y
  - m3 = T + r − p + y
  - m4 = T + r + p − y

  The results are clamped to uint16, with an idle thrust of 0.
- **Motors** (`motors.c/.h`):
  - 8-bit LEDC PWM at 15 kHz. The duty is proportional to the 16-bit command, then truncated to 8 bits.
  - With battery compensation on, the command is read as grams (65536 ↔ 40 g), converted to volts with
    the curve `-0.0006239·t² + 0.088·t` (the Crazyflie motor curve), then divided by the battery voltage.
- **Sensors** (`sensors_mpu6050_hm5883L_ms5611.c`):
  - Gyro ±2000 °/s and accelerometer ±16 g.
  - MPU-6050 DLPF 42 Hz for this target.
  - `lpf2p` filters at 1000 Hz: gyro 80 Hz, accelerometer 30 Hz.
  - Gyro bias from 1024 samples at rest.
  - **gyro.x and acc.x are negated** for every target except ESPlane V1.
- **Estimator:** `sensfusion6.c` Mahony, twoKp = 0.8, twoKi = 0.002.

## 8. Design

### 8.1 Output

One command runs every check:

```
D:\Anaconda\python.exe sim\run_checks.py            # all checks
D:\Anaconda\python.exe sim\run_checks.py hover gust # a subset
```

Output:
- A console summary: one line per check with status OK/GAGAL (fail)/INFO and its main number.
- `sim/hasil/laporan.md`: table of checks, thresholds, numbers, and PNG plots in `sim/hasil/`.
- A "Parameter belum pasti" (uncertain parameters) section in the report, listing the placeholder
  parameters with their sources.

### 8.2 Physics model

- **6-degree-of-freedom rigid body** with quaternions. Mass, centre of mass and inertia tensor are
  computed from:
  - The STLs `3d/stl/frame.stl`, `tray.stl` and `cam_mount.stl`, scaled to the recorded weights
    (5.7 / 1.2 / 0.9 g).
  - Lumped masses for the FC, U1, motors, props, battery (a 12×45×7 box at the tray position), camera
    (a box at the position from `drone.scad`), and wires.

  Positions come from `drone.scad` and `pcb_data.scad`. Masses not yet weighed get a range.
  - **First check whether the STLs in `3d/stl/` are exported in assembly or print position.** Compare
    their bounding boxes with `drone.scad`. If they are in print position, export assembly-position STLs
    through OpenSCAD (`D:\OpenSCAD\openscad.com`) from a **copy** of `drone.scad` into `sim/data/`. The
    files in `3d/` are not changed.
- **Default configuration = the full drone with the camera and its mount**, i.e. what will be built.
  `check_massa` and `check_hover` also run without the camera for comparison.
- **Brushed motor, per motor:**
  - Duty × V_battery → V_motor.
  - Current: `i = (V − Ke·ω)/R`, plus the Rds_on of the AO3400A and the wires.
  - `J·dω/dt = Kt·i − kq·ω² − friction`.
  - Thrust: `T = kt·ω² · duct_factor`.
  - Yaw torque reaction from `kq·ω²` and `J·dω/dt`.
- **1S battery:** LiPo OCV(SoC) + internal resistance, with SoC falling according to the total current.
  The voltage sags when the motors draw large currents.
- **Simple aerodynamics:**
  - Rotor drag linear in speed.
  - Quadratic body drag.
  - Cheeseman–Bennett ground effect for take-off.
- **Wind:** constant, 1−cos gusts, and filtered random turbulence.
- **Reference frames:**
  - Simulation body = the Crazyflie convention (x front, y left, z up), because that is what the
    firmware uses.
  - 3D model: X right, Y front, Z up.
  - KiCad PCB: x right, y down the drawing = toward the rear of the drone, centre (100, 100).

  Conversions between frames are written out explicitly and tested.
- **Motor order:** M1 front-right (J2), M2 rear-right (J3), M3 rear-left (J4), M4 front-left (J5).
  Rotation directions as in the README.

### 8.3 Sensor model

- MPU-6050 at U3's real position and orientation, i.e. the bottom side with its rotation. The data is
  exported from the PCB by a small script with KiCad's Python into `sim/data/pcb_imu.json`.
- Its output is the **raw reading in the chip frame**, including the acceleration caused by U3's
  distance from the centre of mass.
- Noise density and bias from the datasheet, quantisation by range, the 42 Hz DLPF with its delay.
- Optional motor vibration: a sine at the rotor frequency with a parameter amplitude, because its real
  size is not known yet.

### 8.4 Firmware translation (`sim/firmware/`)

- One Python file per C file:
  - `pid.c`
  - `attitude_pid_controller.c`
  - `controller_pid.c`
  - `power_distribution_stock.c`
  - `motors.c` (the ratio and PWM part)
  - `sensfusion6.c` and `estimator_complementary.c`
  - sensor processing from `sensors_mpu6050...c` (bias, axis remap, lpf2p)
  - `filter.c` (lpf2p)
  - `crtp_commander_rpyt.c` (the part that converts commands into angle-mode setpoints)
- Each function carries a reference to the file and line numbers at the pinned commit.
- **Gains and constants are read from `sim/ref/esp-drone/*.h`** by a small `#define` parser, not
  copied. The parser fails hard if a name is not found. That way, if the firmware gains change later,
  only the reference file needs replacing.
- The IMU axis remap is a parameter. "Firmware default" is one of the options tested.
- Run at the firmware's loop rates, with the same `RATE_DO_EXECUTE` scheduling.
- **Test pilot:** a setpoint script (roll/pitch/yaw-rate/thrust) like commands from the phone app. For
  checks that need hovering, a simple "altitude helper" plays the pilot's thumb. The helper is clearly
  labelled as part of the test rig, not the firmware.

### 8.5 Linear analysis (`sim/linear.py`)

- Numerical linearisation of the full model (physics + firmware + filters, discrete time at the loop
  rate) at the hover point.
- The loop is broken at the mixer input per axis, then gain margin, phase margin, crossover frequency
  and Bode plots are computed. Done with python-control in discrete time, so the sampling delay is
  included.
- Results are matched against the time simulation: a small step response must agree with the linear
  prediction.

### 8.6 Check list and initial thresholds

The thresholds below are **proposed by Claude** and can be changed in one configuration file.

| Check | What it tests | Pass threshold |
|---|---|---|
| `check_massa` (mass) | Total mass, centre of mass, inertia | INFO; centre of mass printed relative to the motor centre |
| `check_hover` | Hover duty, thrust/weight, current, flight time | Hover duty ≤ 60% at 3.7 V; thrust/weight ≥ 2.0 at 3.7 V and ≥ 1.6 at 3.5 V |
| `check_beban_motor` (motor load) | Motor load imbalance from the centre of mass | Heaviest motor ≤ 10% above the average |
| `check_arah` (directions) | Signs along the whole chain: a + disturbance on each axis is corrected. The prop rotation the yaw mixer **needs** is compared with the direction in the README/`drone.scad` (the README itself asks for it to be checked against the ESP-Drone documentation) | All axes corrected. If the README prop direction does not match the mixer: FAIL, and the report names the correct direction per motor |
| `check_imu_orientasi` (IMU orientation) | Firmware default axis remap vs the correct remap for U3 on the bottom side | The correct remap passes; the result of the default remap is reported, and the code change needed is written out |
| `check_margin` | Rate and angle loop margins, for roll, pitch and yaw | Phase margin ≥ 45°, gain margin ≥ 6 dB |
| `check_langkah` (step) | 20° angle step (roll/pitch), 180 °/s yaw rate | Overshoot ≤ 20%, 2% settling ≤ 0.5 s, motor saturation ≤ 50 ms |
| `check_hembusan` (gust) | 3 m/s 1−cos gust over 0.5 s, from the front and the side | Max tilt ≤ 30°, recovery ≤ 1 s |
| `check_benturan` (knock) | 500 °/s angular rate spike on roll and pitch | Recovery ≤ 0.5 s without flipping |
| `check_motor_lemah` (weak motor) | Each motor in turn 10% weaker | Stays stable, steady-state angle error ≤ 2°, yaw held |
| `check_baterai` (battery) | Sweep 4.2 → 3.5 V, compensation off vs on | Stable over the whole range; margin per voltage reported |
| `check_kepekaan` (sensitivity) | Thrust, inertia, motor time constant, delay | INFO: margin table; flag the combinations that fail |
| `check_sapuan_gain` (gain sweep) | PID gain scale 0.5–2× | INFO: stability limit and its distance from the default gains |
| `check_getaran` (vibration, optional) | Motor vibration → motor command noise | INFO |
| `check_lepas_landas` (take-off, optional) | Ground effect during take-off | INFO |

### 8.7 Motor calibration (`sim/fit_motor.py`)

- Input: a CSV of the user's scale measurements with columns `tegangan, duty, gram` (voltage, duty,
  grams) and `arus` (current) if available.
- The script fits R, Ke/Kt, kt and kq, then writes `sim/data/motor_fit.json`.
- `run_checks.py` uses that file if it exists. The report says whether the motor parameters come from
  measurements or are still placeholders.
- How to measure is written briefly in the report: motor + prop mounted upside down on a scale, then the
  duty raised step by step.

### 8.8 Folder layout (proposed)

```
sim/
  DESAIN.md            this document
  run_checks.py        runs the checks, writes the report
  params.py            physical parameters: value, range, source, status (ukur/datasheet/placeholder)
  config_cek.py        check thresholds
  mass_props.py        mass, centre of mass, inertia from STL + lumped masses
  physics.py           rigid body, motors, battery, aero, wind
  sensors.py           MPU-6050 model
  firmware/            ESP-Drone translation + #define parser
  linear.py            linearisation and margins
  checks.py            check definitions
  fit_motor.py         motor calibration from CSV
  export_pcb.py        (KiCad Python) position/orientation of U3, U1, J2-J5 to data/pcb_imu.json
  ref/esp-drone/       13 C/H reference files, commit 9d5a4f8 (read only)
  data/                exported and calibration JSON
  hasil/               laporan.md (report) and PNG plots
  tests/               unit tests (frame conversions, firmware modules, basic physics)
```

### 8.9 Initial parameters (placeholders, all with a range)

| Parameter | Initial value | Notes |
|---|---|---|
| Total mass | ±30–35 g | Computed by `mass_props.py` from the breakdown; camera included |
| Motor | 7×16 mm coreless (0716) | CLAUDE.md says 0702/0802, the 3D model 0716/0720. Placeholder until the motor is confirmed |
| Max thrust per motor | Derived from estimated motor/prop data, with a ±30% range | The most decisive number; replaced by the `fit_motor.py` result |
| Battery | 1S 300 mAh, internal resistance ~0.15 Ω (range 0.08–0.3) | Placeholder |
| Duct factor | 1.0 (range 0.9–1.2) | Placeholder |
| IMU noise | From the MPU-6050 datasheet | Datasheet |

## 9. Decisions taken by Claude (the user can correct them)

- The location of the `sim/` project and its folder layout.
- Anaconda Python as the interpreter, plus `python-control`.
- The pass thresholds in section 8.6.
- The default configuration with the camera.
- Gains read from the firmware headers, not copied.
- Only the needed source files downloaded (not a full clone).
- No automatic tuning, interactive flight mode or 3D view in this version.
- Placeholder 0716 motor until the real motor is confirmed.

## 10. Left to the builder

- The integration method (for example RK4 with sub-steps inside one 1 kHz tick) and the internal code
  structure.
- The exact shape of turbulence and gusts, as long as it fits section 8.6.
- How the numerical linearisation is done, as long as it is verified against the time simulation.
- Plot style and report layout.
- The test framework (pytest or unittest).
- Detailed placeholder values, as long as every number has a source and a range in `params.py`.

## 11. Possible follow-ups (outside this version)

- Install a compiler (for example MinGW through conda) and compile the original ESP-Drone C files as a
  DLL, to match the Python translation against the C.
- Monte Carlo, WiFi latency and a 3D view.
- Once the drone is built: compare real flight logs (ESP-Drone can send logs) with the simulation.

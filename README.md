# ESP32-S3 Whoop Flight Controller: Brushed 1S (Rev A)

Flight controller for a 65 mm mini drone with brushed motors (0702/0802/0716), a 1S LiPo battery, and control over WiFi.

## Contents

| File | Contents |
|---|---|
| `drone_fc.kicad_pro` | KiCad project, including the net classes and the JLCPCB 4-layer design rules |
| `drone_fc.kicad_sch` | Full schematic: 70 parts, 49 nets |
| `drone_fc.kicad_pcb` | 29×29 mm board with 4 layers (1.0 mm stackup, ENIG), 25.5 mm mounting holes, antenna keepout, and GND/VBAT pours |
| `drone.kicad_sym` + `sym-lib-table` | Project symbol library |
| `drone.pretty` + `fp-lib-table` | Project footprint library (solder pads J1–J5 and J10) |
| `BOM_drone_fc.csv` | Bill of materials. The LCSC part numbers are filled in and checked |
| `produksi/` | JLCPCB order files: `drone_fc_gerber_jlcpcb.zip`, `BOM_JLCPCB.csv`, `CPL_JLCPCB.csv`. See *Ordering from JLCPCB* |
| `generator/` | Python scripts that produce the files above, for changing the design in code |
| `riwayat_perbaikan/` | The `fix_*.py` scripts once used to repair the board. All of them are applied; they are kept only as a record |
| `drone_fc-backups/` | Copies of the board and schematic before each fix (`*.sebelum-*`, "before") |
| `3d/` | Full 3D model of the drone in OpenSCAD and the frame STL for printing. See *3D model of the drone* |
| `sim/` | Flight stability simulation (Python): drone physics plus a translation of the ESP-Drone firmware. See *Stability simulation*. `sim/live/` is a simulator you can fly from the browser; see *Flight simulator*. `sim/field/` is a hands-on field test; see `sim/field/README.md` |
| `linkedin/` | Promotional images and videos of the project |

## Circuit summary

| Block | Parts | Notes |
|---|---|---|
| MCU | ESP32-S3-MINI-1-N8 | PCB antenna at the front edge of the board. The version without PSRAM, so every IO is free to use |
| IMU | MPU-6050 on I2C0 (IO11 SDA, IO10 SCL, INT on IO12) | Address 0x68 |
| 3.3 V | TPS63001 buck-boost, fixed 3.3 V output | Up to 800 mA in boost mode (VIN > 2.4 V). FB tied directly to VOUT, so no divider resistors. VINA (supply of the control section) through an RC filter R29 100 Ω + C18 100 nF, as in TI's typical application. The `Texas_DRC0010J` footprint is in the KiCad library |
| Power path | USB → B5819W → VSYS; battery → PMOS DMG2305UX (ideal diode) → VSYS | With USB plugged in, the battery is not charged from USB. The motors are powered from the battery only |
| Motors | 4× AO3400A low-side + 47 Ω gate + 10k pulldown + B5819W flyback | Motor wires are soldered to pads J2–J5 on the bottom side (pad 1 "+" = VBAT) |
| Battery | VBAT/2 (100k/100k) to IO2 | |
| USB | USB-C (CC 5.1k) + ESD USBLC6-2SC6 to IO19/IO20 | Native USB of the ESP32-S3, no USB-UART chip |
| Other | R/G/B LEDs (IO8/IO9/IO7; resistors 1k/330/330 Ω), RESET and BOOT buttons, buzzer pads (IO39/IO38), UART0, 1.27 mm expansion header | Expansion header: I2C1 IO40/41, SPI IO34–37, EXT IO1. Fits a PMW3901 + VL53L1X deck |

The GPIO pins follow ESP-Drone's **ESP32-S2-Drone V1.2**, so its firmware configuration is already close.

Motor order follows ESP-Drone/Crazyflie:
- M1 front-right (J2)
- M2 rear-right (J3)
- M3 rear-left (J4)
- M4 front-left (J5)

## Steps in KiCad (version 9)

The board is placed, routed and passes DRC: 0 errors, 0 unconnected items, and the schematic matches the PCB. Before ordering:

1. **Open** `drone_fc.kicad_pro`. The project symbol library (`drone.kicad_sym`) and footprint library (`drone.pretty`) are registered in `sym-lib-table` and `fp-lib-table`.
2. **Look at the board and the 3D viewer** (Alt+3) once. Every change was made by script, so the board has never been checked visually in the GUI.
3. **Refill the zones** (press B), then **Inspect → Design Rules Checker**. Expected: 0 errors and 0 unconnected. The five silkscreen warnings are expected: the silk lines of the USB-C connector and the ESP32 antenna cross the board edge because both stick out on purpose, and one silk line of D5 is clipped by the mask automatically.
4. The U1 footprint is `RF_Module:ESP32-S2-MINI-1` because KiCad 9 has no ESP32-S3-MINI-1 yet. Its pads and pin numbers were matched against the S3-MINI-1 v1.7 datasheet and are the same.
5. If the schematic is regenerated with `generator/`, run **Tools → Update PCB from Schematic (F8)** with the re-link by reference option.

## Routing guide

**Stackup**
- F.Cu: signals and GND pour
- In1.Cu: solid GND. Do not cut it
- In2.Cu: VBAT pour, as the motor current path
- B.Cu: signals and GND pour

**Motor current (about 6 A in total)**
- Connect the VBAT pad of J1 to In2 with at least 6 vias of 0.6/0.3, and the GND pad to In1 with the same number of vias.
- Make the M*_NEG tracks from the connector to the MOSFET drain and the diode anode at least 0.5 mm wide (net class *Motor*) and as short as possible.
- Connect the source of each MOSFET to GND with at least 3 vias.
- Place capacitors C1 and C2 as close to J1 as possible.

**Buck-boost**
- C4/C5 tight at the VIN–GND pins of U2.
- L1 against the L1/L2 pins with short, wide tracks.
- C6/C7 tight at VOUT.
- FB connected to VOUT from the C6/C7 point, with the track kept away from L1.
- The bottom pad (EP) of U2 connected to GND with several vias.
- GND vias around U2.

**IMU**
- No tracks or vias on F.Cu directly above U3.
- Capacitors C12–C16 tight at their pins.
- Short I2C tracks.
- Motor tracks (M*_NEG) kept away from the IMU area.

**Antenna**
- The keepout area must be empty on every layer, pours included.
- Also try to keep metal (frame, battery) away from directly under the antenna.

**USB**
- D+ and D- routed side by side as a diff pair (nets USB_D_P/N).
- U4 placed near the connector.

**Track widths**
- Signals: 0.15 mm
- +3V3: 0.3 mm
- Standard via: 0.45/0.2 mm, within JLCPCB's 4-layer capability

## Firmware: ESP-Drone

1. Clone `github.com/espressif/esp-drone`, then `idf.py set-target esp32s3`.
2. In `menuconfig`, pick the same pin map as ESP32-S2-Drone V1.2, and the motor type that matches your motors.
3. **Fix the IMU orientation.** On this board U3 is on the **bottom side**, so the sensor is upside down. The change below is derived from the position of U3's pads on the PCB plus the MPU-6050 datasheet axis convention (pin 1 top-left, +X right, +Y up). That datasheet convention has not been rechecked against the PDF. The simulation (`sim/`, check `check_imu_orientasi`) confirms the firmware's sign chain under that assumption: ESP-Drone's stock axis code makes the drone unstable at once, and this change is stable. What to change: **the signs of Y and Z** (gyro and accelerometer) in `components/core/crazyflie/hal/src/sensors_mpu6050_hm5883L_ms5611.c`, step 2.4. Step 2.1 (buffer read order) stays as it is. Replacement lines for the non-ESPLANE branch:
   ```c
   sensorData.gyro.x = -(gyroRaw.x - gyroBias.x) * SENSORS_DEG_PER_LSB_CFG;   // same as the original
   sensorData.gyro.y = -(gyroRaw.y - gyroBias.y) * SENSORS_DEG_PER_LSB_CFG;   // had no minus sign before
   sensorData.gyro.z = -(gyroRaw.z - gyroBias.z) * SENSORS_DEG_PER_LSB_CFG;   // had no minus sign before
   accScaled.x = -(accelRaw.x) * SENSORS_G_PER_LSB_CFG / accScale;            // same as the original
   accScaled.y = -(accelRaw.y) * SENSORS_G_PER_LSB_CFG / accScale;            // had no minus sign before
   accScaled.z = -(accelRaw.z) * SENSORS_G_PER_LSB_CFG / accScale;            // had no minus sign before
   ```
   **Bench test before flying, required** (no props, watch the angle log in the app):
   - Lower the right side → roll increases.
   - Raise the nose → pitch increases.
   - Turn counter-clockwise seen from above → yaw increases.

   If any of them is reversed, the datasheet convention differs from the assumption. Flip the sign of that axis and run the simulation again.
4. Flash over USB-C. Hold BOOT, press RESET, then release BOOT. Both buttons are on the top side at the right edge. **Top button (labelled "RST") = RESET, bottom button = BOOT.** The BOOT label did not fit on the silkscreen.
5. Fly with the ESP-Drone phone app. Connect the phone to the WiFi network the drone broadcasts.

## FPV camera

The board has camera power pads **J10 "CAM"** on the top side, front-left, near the front-left mounting hole. The "+" pad is tied to VBAT and the "−" pad to GND.

**Suggested camera:** an analog 5.8 GHz 25 mW AIO camera for 1S whoops, i.e. camera and video transmitter in one unit, with just 2 wires. For example the BETAFPV H01 (2.9–5.5 V, 3.6 g) or the Caddx Beetle V1 (2.5–5.5 V, about 3 g). This kind is easy to find, light, and runs directly from the 1S battery voltage.
- **Mounting:** solder the camera's red wire to "+" and the black wire to "−". The camera sits in a 3D-printed mount above the ESP32 module, between the two front props, facing forward with a 20° tilt. See "FPV camera mount" in the 3D model section.
- **Video does not go through the ESP32.** Video is watched through goggles or a 5.8 GHz receiver, while control stays on 2.4 GHz WiFi from the phone. The bands differ, so they do not interfere.
- **If brushed-motor noise shows up as lines in the video,** fit a 100–220 µF 6.3 V electrolytic capacitor (or a ferrite bead) at the camera end of the cable.
- **Power:** an AIO camera draws about 150–300 mA from the battery, far below one motor's current. J10 connects to the same VBAT via as the M4 motor path.
- **The camera mount exists** (`3d/stl/cam_mount.stl`, printed separately from the frame, 2026-11-29).

## 3D model of the drone (OpenSCAD)

| File in `3d/` | Contents |
|---|---|
| `drone.scad` | Main model: 65 mm whoop frame, battery tray, motors, props, battery, wires, FC, and the FPV camera with its mount. The view is chosen with the `part` variable |
| `fc_pcb.scad` | FC PCB model, built from `pcb_data.scad` |
| `pcb_data.scad` | Outline, holes and bodies of the 70 parts from `drone_fc.kicad_pcb`. Made by `generator/gen_scad.py`; do not edit by hand |
| `render.ps1` | Rebuilds the PCB data, images, STLs and collision checks |
| `stl/frame.stl`, `stl/tray.stl`, `stl/cam_mount.stl` | Ready to print, already in print orientation |
| `render/*.png` | Images from the front, bottom, top, side, exploded, and camera close-ups (`kamera.png`, `kamera_samping.png`) |

After changing the PCB, run `powershell -ExecutionPolicy Bypass -File 3d\render.ps1`. All seven collision checks must show "OK":
- `check_prop_fc`, `check_frame_fc`, `check_prop_frame`, `check_battery`: frame, FC, props and battery.
- `check_prop_camera`: prop sweep × camera, mount, camera wire, and the front screw heads.
- `check_camera_fc`: camera and mount × FC (including headers J7–J9 if fitted), frame, and the USB-C plug path.
- `check_camera_antenna`: camera, mount and wire × the space above the ESP32 antenna area (from 1 mm behind the start of the antenna area) and in front of the antenna tip.

**Main dimensions**
- Wheelbase 65 mm, 31 mm 4-blade props, ducts 33 mm inner diameter with 0.8 mm walls.
- Frame 82 × 82 × 11.1 mm. It weighs about 5.7 g in PLA, plus about 1.2 g for the tray and about 0.9 g for the camera mount (the AIO camera itself is about 3.6 g).
- The FC sits on 4 posts 2.8 mm high. M1.4 self-tapping screws go in from the top into 1.1 mm pilot holes. The battery tray is screwed from below into the same posts.
- Motor pods for 7 mm coreless motors, with a 6.9 mm bore (press fit) and a clamp slot.

**Why it is laid out this way**
- The 25.5 mm mounting holes are only 14.5 mm from the motor axes, while the prop radius is 15.5 mm. So the FC has to sit below the prop plane, and the inner duct walls are cut away around the FC.
- The prop blades pass 0.8 mm above the ESP32 module (2.4 mm tall).
- J1–J5 are solder pads on the bottom side (option C). The FC height is now set by the SOD-123 diodes D12/D13 above the rear bar. The frame has no material under the five pads, so the wires can leave freely.
- The path for the USB-C plug from the left is left open.

**Options to lower the FC (computed 2026-11-28; option C is applied to the PCB)**

The FC height used to be set by the connectors on the bottom side. All four collision checks pass for every option below (see `render/perbandingan_konektor.png`).

| Option | J1 battery | J2–J5 motors | FC above the base | Frame height | Frame (PLA) |
|---|---|---|---|---|---|
| A, old design | vertical PH | vertical PicoBlade 53398 | 9.5 mm | 17.8 mm | 7.9 g |
| B | side-entry PH S2B-PH-SM4-TB | side-entry PicoBlade 53261 | 7.0 mm | 15.3 mm | 7.1 g |
| B2 | soldered pigtail | side-entry PicoBlade 53261 | 4.9 mm | 13.2 mm | 6.5 g |
| **C, used** | soldered pigtail | soldered motor wires | 2.8 mm | 11.1 mm | 5.7 g |

Notes:
- The side-entry PH height (5.5 mm) is from the JLCPCB listing, not from the JST drawing. The PicoBlade 53261 height (3.4 mm) is from the KiCad model.
- The 53261 body is deeper than the 53398, and its plug leaves sideways. This is not modelled.
- For option C, `fc_z` is set by the SOD-123 diodes D12/D13 above the rear bar.

**Printing**
- `frame.stl`: base on the bed, no supports. Use a 0.4 mm nozzle, 0.12–0.16 mm layers, 2 perimeters. PETG or PLA+ takes crashes better than plain PLA.
- `tray.stl` is already flipped. The battery retaining lips are angled at 45°, so no supports either.
- `cam_mount.stl` is printed as assembled, feet on the bed, no supports:
  - the walls and feet sit directly on the bed;
  - the camera base bar is a bridge of about 16 mm between the walls;
  - the arches over the buttons and R6 are bridges of ≤ 3.5 mm;
  - overhanging faces are at most 20° from vertical.

  Use PETG or TPU 95A. With TPU, `cam_fit` can go down to 0 so the camera is clamped.

**FPV camera mount (2026-11-29)**

The mount is printed separately from the frame. Its feet are clamped by the 2 front FC screws, and its two side walls stand on the PCB to the left and right of the ESP32 module.

*Why the camera sits above the ESP32 module:*
- At the front motor line (Y = +23), the gap between the sweeps of the two front props is only 14.4 mm, and the gap between the front ducts only 9.8 mm. The 14.8 mm wide AIO camera does not fit through the prop plane there.
- Wide enough room between the props only exists further back, above the FC. So the camera sits on the ESP32 module's shield, **behind the antenna area**.
- The camera is centred over the module (X = +2.5 mm, slightly right of the centre line). That lets both walls come down to the PCB beside the module, and the mount prints without supports. The 2.5 mm offset is not noticeable in the FPV image or in the centre of mass.

*Position and clearances (default values):*
- **20° tilt**, nose up. Change it with `cam_tilt` and reprint the mount; the camera height follows automatically.
- The bottom edge of the camera's front face is at Y +10.5, Z 12.1 mm above the frame base. The top of the camera is at Z 23.8 mm, so the drone is about 34 mm tall from the motor bottoms to the camera top (without the VTX antenna).
- **ESP32 antenna:** the antenna area starts at Y +14.25. The camera body is 3.75 mm behind that line, the frontmost lens point 1.9 mm behind it, and the camera base about 6 mm above the module surface. No camera, wire or mount is above or in front of the antenna (`check_camera_antenna`).
- **Props:** in the prop plane the mount is ≥ 0.8 mm from the blade tip circle (0.5 mm outside the prop sweep cylinder, which already includes a 0.3 mm margin). The feet and the front screw heads are below the prop disc: screw heads at Z 5.0–5.9 mm, blade underside at Z 7.0 mm.
- **Parts:** the right wall arches over the RST/BOOT buttons (SW1/SW2) and R6. Both buttons can still be pressed from above on the outside of the right wall, with a toothpick or a small screwdriver.
- The status LEDs D1–D3 are covered from above by the back of the camera, but still visible from behind and from the sides.
- The USB-C plug is not blocked.

*Camera parameters in `drone.scad` (section "Kamera FPV AIO + dudukan"):*
- `cam_w`, `cam_h`, `cam_d`: body width, height and length.
- `cam_lens_d`, `cam_lens_l`: lens diameter and how far the lens sticks out.
- `cam_tilt`: camera angle.
- `cam_y`: fore-aft camera position. Do not move it too far forward; `check_camera_antenna` fails if the camera enters the antenna space.
- `cam_fit`: gap between camera and mount.
- `camera = false` hides the camera in the assembly.

*Assembly:*
1. Solder the camera's red wire to pad "+" of J10 and the black wire to "−" (top side, front-left) **before** fitting the mount.
2. Place the mount on the FC. Both walls stand on the PCB left and right of the ESP32 module, and the foot rings sit over the 2 front FC holes.
3. Fit the 2 front FC screws through the foot rings. The M1.4 self-tapping screws for the front holes need to be 1.2 mm longer than the rear ones, which are unchanged.
4. Push the camera in square to its base (tilted 20°). The rear edge of the camera rests against the rear stop, and the front edge is held by the front lip.
5. Route the power wire: out through the notch in the rear stop, left behind the left wall, forward along the outside of the left wall (above the USB-C plug), then down to J10.
6. Secure the camera with a 2.5 mm cable tie or a rubber band through the holes in both walls. The strap passes under the camera base (above the ESP32 shield) and around the top of the camera.
7. Point the VTX antenna up and back, away from the rear props.

**Still estimates (check before printing)**
- Motor size. 0702/0802 are brushless motor names. For brushed coreless motors the sizes are 0716, 0720 or 0820. Set them with `motor_d` and `motor_len`.
- Default battery size 12 × 45 × 7 mm. Set it with `batt`.
- The ESP32-S3-MINI-1 length is correct since 2026-11-29: per datasheet v1.7 the module is 15.4 × 20.5 × 2.4 mm, while the KiCad Fab outline is only 20.0 mm. `generator/gen_scad.py` extends the U1 body by 0.5 mm toward the antenna (`ANTENNA_EXTEND`), and the antenna area in the model is 5.05 mm as in the datasheet. Every collision check uses the 20.5 mm length.
- AIO camera size. `cam_w` 14.8 and `cam_h` 12.5 mm are from the BETAFPV H01/H02 listing, but the body length `cam_d` of 14 mm is only an estimate. Measure the camera you buy, change the parameters, and run `render.ps1`.
- In option C the motors are the lowest point (below the battery), so the motors also act as legs.
- Prop rotation in the model follows the Crazyflie convention: M1 and M3 CCW (blue), M2 and M4 CW (orange). Check it against the ESP-Drone documentation before fitting the props.

## Stability simulation

The `sim/` folder holds a Python simulator for this drone. It contains 6-degree-of-freedom physics (voltage-driven brushed motors, a 1S battery with sag, drag, ground effect, wind), a model of the MPU-6050 at U3's real position and orientation, and a **line-by-line translation of the ESP-Drone controller** (commit `9d5a4f8`, gains read directly from the firmware headers). The design and the plan are in `sim/DESAIN.md` and `sim/RENCANA.md`.

**Running it** (from `sim/`, about 2.5 minutes). The geometry data (`data/geom.json`, `data/pcb_imu.json`) is rebuilt automatically when the 3D model or the PCB changes:

```powershell
D:\Anaconda\python.exe run_checks.py
```

The output is `sim/hasil/laporan.md` with PNG plots: 15 checks with status OK/GAGAL (fail)/INFO. You can also run a subset, for example `run_checks.py hover margin`. Simulator tests: `D:\Anaconda\python.exe -m pytest` (add `-m "slow or not slow"` for the long tests). The committed report is an English translation of the 2026-11-30 run; `run_checks.py` itself writes the report in Indonesian.

**Current results depend on estimated numbers.** Motor data (0716, 31 mm prop), battery and drag are still placeholders, and all of them are listed in the report's "Uncertain parameters" section ("Parameter belum pasti" in a fresh run). Findings that do not depend on those numbers:
- ESP-Drone's stock IMU axis code does not suit U3 on the bottom side (see *Firmware*, step 3). This assumes the datasheet axis convention, so the bench test is still needed.
- The prop rotation in the *3D model* section (M1/M3 CCW, M2/M4 CW) matches the ESP-Drone mixer.
- The yaw-rate input from the app is sign-inverted by the firmware ("legacy rate input is inverted").

Findings that depend on the placeholders:
- With the estimated motors, the 31.9 g drone (with camera) has a T/W of only about 1.1 and cannot hover stably. The dynamic checks are then run as if the thrust were sufficient (T/W 2), and the report states this scaling.
- The phase margin of the roll/pitch loop is only about 15°, mainly because of the estimated motor time constant (about 66 ms).
- Battery voltage compensation (`ENABLE_THRUST_BAT_COMPENSATED`) does not hurt stability: PM about 17° (off: 14–15°). The firmware reads the voltage every 100 ms, and the simulation does the same.

**Replacing the placeholders with measured data.** Mount a motor + prop upside down on a kitchen scale, and log `voltage,duty,grams[,current]` to `sim/data/ukur_motor.csv` (the format is in `contoh_ukur_motor.csv`). If you measure current, put the ammeter in the **battery lead**, not in the motor wire. Then run:

```powershell
D:\Anaconda\python.exe fit_motor.py data\ukur_motor.csv
```

Then run `run_checks.py` again.

**If the PCB or the 3D model changes,** nothing has to be done by hand. Both data files store the hash of their sources, so when `drone_fc.kicad_pcb` or `3d/*.scad` changes, the file is rebuilt automatically through KiCad's Python or OpenSCAD. If that fails, the message names the command to run.

## Flight simulator

`sim/live/` runs the same engine as the stability checks (6-DOF RK4 plant at 1 kHz and the ESP-Drone firmware translation), but in real time and flyable from the browser. It looks like a MATLAB figure window: 3D axes, three subplots (attitude, altitude, motor duty), an FPV camera image, and a status line at the bottom. All interface text is in English.

Run it from `sim/`, then open http://localhost:8765:

```powershell
D:\Anaconda\python.exe live\server.py
```

At start-up the server prints the address for a phone on the same WiFi (`http://<pc-ip>:8765/hp`). The server uses the tornado that ships with Anaconda and the three.js r147 stored in `sim/live/static/vendor/`, so no internet is needed.

**Controls.** Keyboard: W/S pitch, A/D roll, ←/→ yaw, ↑/↓ raise and lower the throttle gradually (0.5 per second), Space sets the throttle to 0, and R resets. A mode 2 gamepad is picked up automatically. On the phone, the left stick sets throttle (it stays where you leave it) and yaw, and the right stick sets pitch and roll.

The motors only spin after the throttle has been at 0 once. This is ESP-Drone's thrust lock, and Space releases it. If input stops, the firmware watchdog levels the attitude after 0.5 s and stops the motors after 2 s, the same as when the phone drops off the drone's WiFi.

**Left panel:**
- *Disturbances*: a 3 m/s gust for 0.5 s, a +500 °/s knock on the roll or pitch axis, constant wind, and turbulence.
- *Model*: motor thrust (scaled to T/W 2.0, or the original placeholder that cannot hover), one motor weak at 90%, a fixed 3.8 V battery or a draining one (300 mAh), battery compensation, and the IMU remap (matching the PCB, or ESP-Drone's stock one).
- *Training*: *Altitude assist* holds z in the simulator. This is not in the firmware, so do not use it to judge stability.

**On the 3D axes:**
- The transparent blue drone ("ghost") shows the attitude according to the firmware's Mahony estimator.
- Green arrows are each motor's thrust. An arrow turns red when the duty saturates at 234/256.
- Blue props spin CCW and orange props CW.
- The blue line is the trail of the last 15 seconds.

There are three camera modes:
- *chase*: the camera follows the drone from behind.
- *view(3)*: orthographic, az −37.5°, el 30°, the same as MATLAB's default.
- *orbit*: drag with the mouse.

The room is 6 × 6 × 3 m with three practice gates, and the gate score appears in the status line. The drone counts as crashed when it hits a wall, the ceiling or a gate, or when roll/pitch exceeds 120°. Press R to reset; the gyro is recalibrated.

**Recording, export and demos.** Click *● Record* and then *Export HTML* to get a single HTML file that replays the flight without a server or internet (about 1.5 MB for 5 s of recording). A copy is kept in `sim/live/rekaman/`. The *Demo* menu has five scenarios: takeoff, hover, 20° roll step, gust, and stock IMU remap. They are computed on the server, played in the viewer, and can be exported the same way.

**Limits.** Motor, battery and drag data are still placeholders (see *Stability simulation*), so it does not yet fly like the real drone. If the PC cannot keep up with real time, the status line shows for example "real-time ×0.85". The simulation then slows down rather than skipping ticks.

**Tests:** `D:\Anaconda\python.exe -m pytest -m "slow or not slow"` for Python, and `node --test "live/tests_js/*.test.js"` for the pure JS functions (frame conversion, input, interpolation, axis ticks).

### One-file version, no Python (`sim/web/drone_sim.html`)

This file is the same simulator in a single HTML file (1.5 MB). Open it with a double-click in any browser, with no Python, server or internet. The physics, the MPU-6050 model and the ESP-Drone firmware are translated to JavaScript (`sim/web/drone_model.js`) and run inside the page, about 100× faster than real time.

The translation is checked against the Python simulator. The test `tests/test_web_kontrak.py` feeds both engines the same commands tick by tick, then compares position, true attitude, the firmware's estimated attitude, duty and voltage. The largest differences are 9e-15 m and 3e-12°; motor duties are identical. The scenarios:
- hovering with roll, yaw and impulse steps;
- taking off from the ground with the thrust lock and watchdog;
- the stock IMU remap with battery compensation and a draining battery.

`sim/web/tests/check_drone.mjs` adds analytic checks: free fall, hover trim (thrust = weight), steady motor speed, thrust lock, altitude assist, and wall collisions.

Controls and panels are the same as the server version, with a few differences:
- **P** pauses, because Space is used for throttle 0.
- Every physical parameter can be changed directly in the panel: motors, props, battery, aero, IMU, and the mass of each part. Values that are still estimates are marked `*`, and each value's source appears when you hover over its row.
- **Export CSV** saves the 100 Hz log since the last reset.
- There is no phone remote, demo or replay yet. Use `live/server.py` for those.

If the PCB, the 3D model, `params.py` or the firmware changes, rebuild from `sim/`:

```powershell
D:\Anaconda\python.exe web\build.py
```

## Ordering from JLCPCB

All files are in `produksi/` and were made from the latest board (DRC 0 errors, 0 unconnected, 0 schematic parity issues).

| File | For |
|---|---|
| `drone_fc_gerber_jlcpcb.zip` | Upload on the PCB order page. It holds 11 Gerber layers (4 copper, paste, mask, silk, Edge.Cuts) and the Excellon drill files. PTH and NPTH drill files are separate, in mm |
| `BOM_JLCPCB.csv` | Upload for PCBA. Columns Comment, Designator, Footprint, LCSC Part #. 30 rows, 61 parts |
| `CPL_JLCPCB.csv` | Upload for PCBA. Columns Designator, Mid X, Mid Y, Rotation, Layer. 19 parts on the top side, 40 on the bottom |

The folder is rebuilt with these commands (in `powershell` or Git Bash):
```
D:\KiCad\bin\kicad-cli.exe pcb export gerbers --output produksi/gerber/ --layers "F.Cu,In1.Cu,In2.Cu,B.Cu,F.Paste,B.Paste,F.Silkscreen,B.Silkscreen,F.Mask,B.Mask,Edge.Cuts" --no-x2 --no-netlist --subtract-soldermask drone_fc.kicad_pcb
D:\KiCad\bin\kicad-cli.exe pcb export drill --output produksi/gerber/ --format excellon --excellon-units mm --excellon-zeros-format decimal --excellon-separate-th --generate-map --map-format gerberx2 drone_fc.kicad_pcb
cd generator; D:\KiCad\bin\python.exe gen_jlc.py
```
`gen_jlc.py` makes the JLC CPL and BOM, builds the zip, and checks that the designators in the CPL and the BOM match exactly.

**Options on the PCB order page**
- **Layers: 4.** Thickness 1.0 mm, ENIG surface finish, 1 oz outer copper, 0.5 oz inner copper (JLC default).
- **Vias:** 73 vias use a 0.2 mm drill (0.45/0.2), the rest 0.3 mm. Check whether the 0.2 mm drill costs extra. Via covering: tented.
- **Board size 29 × 29 mm.** For PCBA, JLC may add edge rails or a panel because the board is small; follow their advice.
- **Order number on the silkscreen:** silkscreen space is very tight, so choose *Remove order number* (paid) or let JLC place it.

**PCBA options**
- **Use two-sided Standard PCBA**, because there are parts on the top **and** the bottom. Economic PCBA is single-sided only.
- **J1–J5 and J7–J10 are not assembled.** They are pads for soldering the battery, motor, buzzer, UART and camera power wires, plus the optional expansion header. All of them are already left out of the BOM and CPL.
- **Check orientation in JLC's placement preview**, especially for polarised parts and parts with a pin 1:
  - SOD-123 diodes D5 and D11–D14 (cathode band);
  - LEDs D1–D3;
  - U1 (ESP32), U2 (TPS63001), U3 (MPU-6050) and U4;
  - MOSFETs Q1–Q5;
  - USB-C J6.

  KiCad footprint rotations sometimes differ from JLC's library, and the 40 parts on the bottom side need an extra check. If any part is skewed or reversed, fix its rotation in JLC's preview.
- The ESP32-S3-MINI-1-N8 (C2913206) is an Extended part, MSL3, and needs X-ray. The 0201 part (C12) and some others may also be Extended, which costs extra per part type.

## Verification status

- **The U1 footprint matches.** U1 uses KiCad's `ESP32-S2-MINI-1` footprint, and its land pattern and pin numbers 1–65 were matched against the ESP32-S3-MINI-1 v1.7 datasheet: identical.
- **Size and holes:** 29×29 mm board with 25.5 mm holes, and the frame in `3d/` is made for this board. The prop and frame collision checks pass.
- **LCSC part numbers** are filled in and checked against the LCSC product pages (2026-11-29). Stock and prices still need checking at order time.
- **The board has not been opened in the KiCad GUI since the last change.** Every change was made by script and checked with `kicad-cli` (DRC and parity). Open it once in KiCad and look at the 3D viewer before ordering.

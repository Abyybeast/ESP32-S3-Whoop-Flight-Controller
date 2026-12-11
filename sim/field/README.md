# Field test (sim/field)

A hands-on field test of this drone, made with the `project-field-test` skill: you fly the ESP32-S3 whoop yourself
in a room with gates, and it flies the way the project files say it will. There are no parameter panels. The
physics and firmware are `sim/web/drone_model.js`: the 6-DOF plant, the MPU-6050 at U3's position, and the
ESP-Drone 9d5a4f8 control loop, contract-tested against the Python simulator. The 3D scene is
`sim/live/static/js/scene.js` with the CAD meshes.

## Files

| File | What it is |
|---|---|
| `gate.js` | Preflight gate: reads the project data and writes findings (ok / marginal / fail / not checked) with evidence |
| `app_field.js`, `page_field.html` | The page: menu, HUD, debrief, keyboard, touch, and the phone controller |
| `build.py` | Builds `field_test.html` (one file, about 1.5 MB), `scene.json` (courses) and `preflight.json` |
| `serve_field.py` | Local HTTPS server and controller relay, so the phone tilt sensor works (standard library only) |
| `check_field.mjs` | Headless checks: gate against `laporan.md`, mutations, thrust lock, watchdog, courses |

Rebuild after the simulator data changes (`sim/web/export_data.py`):

```
cd D:\drone\sim\field
D:\Anaconda\python.exe build.py
node check_field.mjs
```

## What the gate says now (motor, prop and battery data are placeholders)

| Variant | Result |
|---|---|
| A, as designed (31.9 g with the FPV camera) | P1 marginal. It lifts off on a fresh battery, but hover needs about 88 % throttle at 4.2 V. Below about 3.85 V open-circuit (about 57 % charge) even full throttle cannot hold height. F2 marginal: phase margin 14 deg, so expect some wobble. |
| B, without the camera (27.4 g) | Flies down to about 3.48 V open-circuit |
| C, stock ESP-Drone IMU axes | F1 fail: flips on take-off. This is the change from README step 2.4 that the firmware still needs. |

Not checked: the measured motor and prop thrust, the battery C-rating and brownout, frame vibration, the crash
impact limit, and WiFi latency. The measurement that would change the result most is motor + prop thrust on a
scale (`sim/data/ukur_motor.csv`, then `fit_motor.py`, then `export_data.py`, then `build.py`).

## Controls

**Control help** (menu). *Height hold* is on by default. The throttle sets a target height from 0 to 2.5 m,
and a small controller in the page (`AltHelper` from `sim/web/drone_model.js`) works out the thrust. This is a
training aid only. The real board has no barometer or ToF sensor, so ESP-Drone cannot do it. The motors,
battery and firmware stay the same: with variant A on a low battery the thrust hits the 0.914 duty cap and the
drone still sinks. Choose *None* to fly as on the real drone, holding height with the throttle yourself.

| Action | Keyboard | Touch on the screen | Phone |
|---|---|---|---|
| Take off, land | T, L | Take off, Land | Take off, Land |
| Height (or throttle) | U / J, PageUp / PageDown, wheel | Up / Down, two-finger drag up or down | Left lever, or left stick |
| Move | Arrows: 10 deg, Shift 21 deg | One-finger drag | Hold the box and tilt forward, Slide buttons, or the right stick |
| Turn | Q / E, Insert / Delete | Turn L / R, two-finger drag sideways | Tilt sideways (Cockpit), or left stick sideways |
| Stop, restart, view | Esc or Space, R, C, V (FPV) | STOP, Menu, Camera | STOP |

The firmware starts the motors only after the throttle has been at 0 once (ESP-Drone thrust lock); Take off
handles that. If commands stop, it levels the drone after 0.5 s and stops the motors after 2 s, the same as
when the phone loses WiFi.

## Phone as controller (tilt, like the DJI motion controller)

Inside Claude the published page can pair a phone through the artifact's room link, but iOS gives an embedded
page no tilt sensor, so steering there is by finger. For real tilt, serve the page from the laptop:

1. `D:\Anaconda\python.exe serve_field.py` prints the addresses. The first run makes a self-signed certificate in
   `cert/`; Windows Firewall asks once (allow Private networks).
2. Laptop: open `https://localhost:8443`, accept the warning, click **Pair a phone to this screen**.
3. iPhone on the same WiFi: open the `phone:` address the server printed (for example `https://192.168.1.23:8443`)
   in Safari, accept the warning, tap **Use this device as the controller**, enter the code, tap **Connect**, allow
   Motion & Orientation. Campus WiFi often blocks device-to-device traffic; then connect the laptop to the iPhone's
   Personal Hotspot and restart the server.
4. Pick a layout (landscape works best):
   - **Cockpit** (like the DJI motion controller): hold **HOLD TO FLY** and tilt the phone. Tilt forward to fly
     forward, tilt sideways to turn; the drone banks a little into the turn. **Slide** buttons move it sideways.
     Zero is the phone's attitude when you touch the box. Sensitivity high gives full command at 10 deg of tilt,
     normal at 18 deg (2 deg deadzone, light expo, smoothed). *Tilt: slides* makes sideways tilt slide instead
     of turn. The lever on the left is height (with height hold) or throttle. The middle shows an attitude
     indicator, heading, altitude, vertical speed and battery from the laptop.
   - **Sticks** (normal Mode 2 remote): left stick up/down is height or throttle (stays), sideways turns
     (springs back); right stick flies forward/back and sideways (springs back).
   Tilt is read in the screen's frame, so it works the same in landscape either way round and in portrait.

On the laptop, **Camera** cycles chase, **FPV** (full screen, the drone's own camera), MATLAB view(3) and orbit.

When the link drops the screen stops sending packets and the firmware watchdog takes over. Press any key or
button on the laptop to fly from there.

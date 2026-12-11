# Design: interactive flight simulator (3D, real time)

Status: **approved by the user** (2026-11-29).
Builds on `sim/` (see `sim/DESAIN.md`); approach **A** was chosen by the user.

## 1. Purpose and reasons

The user wants **three things at once** from one simulator:

1. **Practice flying** this drone before the physical drone exists.
2. **See the physics at work** clearly: motor thrust, wind, attitude, battery, and what the firmware
   sees.
3. **A demo or presentation** that can be replayed and shared.

Its value comes from the same thing as `sim/`: what you fly is **this drone with the same ESP-Drone
firmware** (the physics, the MPU-6050 model and the firmware translation already covered by 114
tests). This simulator adds a 3D view, live control and recording. There is no new physics.

## 2. Goals

- **Real-time flight (1:1)**, with 0.25×/0.5× slow motion and pause.
- **Controls like the ESP-Drone app:** angle mode (roll/pitch = angle, yaw = rate, manual thrust), sent
  to the firmware through the same `CommanderRpyt`.
  - Input sources: keyboard, gamepad (browser Gamepad API), and a **phone** (a touch page with two
    joysticks, opened over the home WiFi).
- **Commander watchdog like the firmware:** after 500 ms without input the drone is levelled, after
  2000 ms the motors stop, and the thrust stays locked until a thrust of 0 arrives.
- **3D view:**
  - The drone from the real STLs (frame, tray, camera mount) plus simple shapes for the FC, the motors,
    props spinning with the rotor speed, the battery and the camera.
  - An indoor room with a grid floor, walls and a few practice gates.
  - Cameras: follow the drone (chase), fixed, or free orbit, plus an FPV window from the real camera's
    position and tilt.
- **Physics visuals:**
  - A thrust arrow per motor (length proportional to thrust, colour by spin direction).
  - A wind arrow.
  - A transparent "ghost drone" showing the **firmware's estimated** attitude against the true one, so
    Mahony drift is visible.
  - HUD: battery voltage (true and as the firmware sees it), current, duty per motor, current T/W,
    control margin, and mode.
  - Scrolling plots: true vs estimated roll/pitch, and motor duty.
- **Physics triggers during flight:**
  - Gust (choose the direction), knock, and constant wind/turbulence.
  - One weak motor.
  - The firmware's stock IMU remap (the drone goes unstable at once).
  - Battery compensation on/off, and a draining battery vs a fixed voltage.
  - Motor choice: thrust scaled to T/W 2.0, or the original placeholder motor.
  - Altitude assist. This is a **training aid, not firmware**, and is clearly labelled.
- **Collisions:** touching a wall, gate or the ceiling, or flipping over, counts as a crash. The motors
  stop, the drone falls to the floor, and a reset button appears.
- **Record and replay:**
  - Every flight can be recorded.
  - A recording can be exported as **one standalone HTML file** with no Python and no internet, with a
    timeline, slow motion, a free camera and the same overlays.
- **Ready-to-play demos:** take-off, hover, 20° roll step, gust, and wrong IMU. They are all run by the
  same engine (faster than real time), then watched as a replay and exportable.

## 3. Non-goals

- Changing the physics, the firmware or the thresholds in `sim/`.
- Realistic FPV video (analog noise, lens distortion). The FPV view is a plain 3D render with the
  camera's FOV.
- Multiplayer, VR, sound, or a server reachable from the internet.
- Automatic PID tuning.
- Replacing commercial FPV simulators for acrobatic practice.

## 4. Anti-goals

- **Physics or firmware copied into JavaScript.** The browser only draws and sends input. Replay only
  plays recorded state; there is no physics in JS.
- **Feeling smooth but not being the drone that passed the checks.** Every simulation step goes through
  the same path as `run_checks.py`.
- **Hiding placeholders.** The HUD always shows whether the motors are scaled (×1.87, T/W 2.0) or the
  original placeholder, and that altitude assist is not firmware.
- **Breaking `sim/`.** All 114 tests stay green, and `run_checks.py` gives the same results.

## 5. Constraints

- Windows 11, Anaconda Python 3.11 (`D:\Anaconda\python.exe`).
- **tornado 6.3.3 is installed** (HTTP and WebSocket server), so no `pip install` is needed.
- Node 24 is present. It is used only for unit tests of pure JS functions (`node --test`), not for a
  build.
- **three.js is downloaded once** (pinned version, from cdnjs or jsDelivr; about 1–2 MB including
  `STLLoader` and `OrbitControls`) into `sim/live/static/vendor/`. That way the viewer works without
  internet, also from a phone over the LAN. **This download needs the user's approval** (included in
  the approval of this design).
- ESP-Drone's `commander.h` (the `COMMANDER_WDT_TIMEOUT_*` values) is taken from the same commit
  `9d5a4f8` and recorded in `ref/esp-drone/SUMBER.md`, per the rule in `DESAIN.md`.
- **Phone access:** the server listens on the LAN (default port 8765). Windows Firewall asks for
  permission the first time, and **the user must approve it themselves**. Without it, access from the PC
  (localhost) still works.
- **Time budget:**
  - One simulation tick takes about 0.35 ms per 1 ms of real time, so there is about 3× headroom for
    real time.
  - The simulation runs in its own thread on a `perf_counter` schedule, in 4 ms batches.
  - State is sent to the browser 60 times per second.
- **Language:** UI, comments and documents in Indonesian (at the time; the UI is in English and the
  repository's documents are now in English).

## 6. Approaches considered

| | Approach | Pros | Cons |
|---|---|---|---|
| **A (chosen)** | Real-time Python `sim/` engine + three.js viewer in the browser over WebSocket; replays exported as standalone HTML | One tested source of physics/firmware; good visuals; gamepad and phone through the browser; no new installs (tornado is there) | Only works while the PC and server are on; Windows timer jitter must be handled (tick batches + `perf_counter` clock) |
| B | Physics + firmware translated to JS, all in the browser | One file, smooth, easy to share | A second copy that can silently drift from the tested version; the most work |
| C | Python desktop 3D window (pygame/PyVista) | All Python | Needs installs; weaker visuals and gamepad/phone support; hard to share |

## 7. Design

### 7.1 Architecture

```
browser (PC or phone)                    Python server (sim/live/server.py, tornado)
  viewer.html  --WebSocket /ws-->  input (sticks, triggers, settings)
               <--state 60 Hz---  1 kHz simulation thread: SimSession (sim/simulate.py)
  hp.html      --WebSocket /ws-->      IMU -> Firmware (ESP-Drone) -> Plant
  replay.html  (standalone, no server)   + recorder -> sim/live/rekaman/*.json -> HTML export
```

- **`SimSession`** (new in `simulate.py`): `build` + pre-roll + `step(cmd, inject, events)` per tick.
  Its result is one tick's state (position, quaternion, true and estimated attitude, rotor ω, thrust,
  duty, true and firmware v_bus, battery current, wind, crash status).
  - The old `run()` is rewritten on top of `SimSession`, and **must give identical results** (tested).
  - **A 1.5 s calibration pre-roll** (drone at rest on the floor, thrust command 0) runs at the start of
    every session and every reset, the same as `run()`. It takes about 0.5 s of wall clock; the HUD
    shows "kalibrasi gyro…" (gyro calibration).
- **Server:**
  - HTTP for static files, the STLs from `3d/stl/`, and the replay export endpoint.
  - WebSocket for input and state.
  - One active simulation. Many clients may watch, and the last input wins.
  - The active input source is shown on the HUD.
- **JSON protocol:**
  - Client → server:
    - `input` (roll, pitch, yaw, throttle in −1..1/0..1, source)
    - `event` (`hembusan` (gust) + direction, `benturan` (knock) + axis, `reset`)
    - `setelan` (settings: wind, turbulence, weak motor, remap, compensation, battery mode, motor scale,
      altitude assist, speed, pause)
    - `rekam` (record: start/stop)
    - `demo` (name)
  - Server → client: `init` (geometry, motor positions, camera pose, placeholder banner), `state`
    (60 Hz), and `pesan` (messages: crash, watchdog, recording saved).

### 7.2 Controls (input → firmware command)

- **Mapping** like the app:
  - Right stick → roll/pitch angle (max `MAX_SUDUT` = 30°).
  - Left stick horizontal → yaw rate (max 200°/s).
  - Left stick vertical → thrust 0..60000 (linear, does not spring back to centre).
  - Adjustable expo.
  - These maxima are proposals (similar to the Crazyflie client), changeable, and flagged on the HUD.
- **Signs must be tested** (by simulation, not assumed):
  - Stick forward → the drone moves toward the body's front.
  - Stick right → moves right.
  - Yaw right → turns clockwise seen from above.

  Firmware convention: pitch + = nose up, and the app's yaw is inverted by the commander. The sign
  mapping is set from these tests.
- **Keyboard:** W/S/A/D for pitch/roll, ←/→ for yaw, ↑/↓ for throttle up/down in steps, Space for
  thrust 0 (also releases the thrust lock), R for reset.
- **Gamepad:** mode 2, with a deadzone.
- **Phone (`/hp`):** two touch joysticks like the ESP-Drone app (left throttle/yaw, right roll/pitch).
  The phone page sends input; a 3D view on the phone is optional.
- **Packets and watchdog:**
  - The client sends input at about 50 Hz while active. The firmware only receives **a packet when
    there is new input**, like the app's UDP packets.
  - Between packets the firmware uses the last setpoint and runs the `commanderGetSetpoint` rules:
    - past `COMMANDER_WDT_TIMEOUT_STABILIZE`: levelled, and the priority becomes disable, so the next
      packet locks the thrust (`crtpCommanderRpytDecodeSetpoint`);
    - past `COMMANDER_WDT_TIMEOUT_SHUTDOWN`: zero setpoint.
  - The timeout values are read from `commander.h`; if absent, 500/2000 ms.
  - **Watchdog time is counted in simulation ticks**, not wall clock, so slow motion and pause do not
    trigger it.
  - The `run()`/`run_checks.py` path keeps sending a packet every tick, so its behaviour does not change
    (tested through identical results).

### 7.3 World and collisions

- **Room** 6 × 6 × 3 m, floor z = 0, and 3 gates of 0.6 × 0.6 m with posts. The drone starts at rest
  in the middle of the floor, on the ground, motors off.
- **Collisions:** the drone's bounding sphere (radius about 0.06 m, from the 82 mm frame) is checked
  against the walls, the ceiling, and the gate posts/bars. Contact counts as a crash (motors stopped
  through thrust 0), the drone is left to fall to the floor using the plant's existing ground, then
  reset. Flipping > 120° also counts as a crash, following the divergence limit in `simulate.py`.
- **Passing a gate** is counted and shown as a practice score.

### 7.4 View

- **Frames:** the sim world (z up, m) is mapped to three.js (y up) with one function
  `dunia_ke_three` (world to three), tested with `node --test`. STL meshes in model mm are mapped with
  the same transform as `mass_props.assembled_meshes` (tray mirrored, camera mount + `fc_top`).
- **Props:** transparent discs spinning with the rotor ω (with a blur effect when fast), CCW/CW colours
  as in the README.
- **FPV:** a virtual camera at the real camera's position and tilt (`geom.json`), FOV 120° (placeholder,
  changeable).
- **Ghost drone:** a transparent copy at the same position with the firmware's estimated attitude.

### 7.5 Record, replay, demo

- **Recording:** 60 Hz frames (t, position, quaternion, estimated attitude, rotor ω, thrust, duty,
  v_bus ×2, current, wind, events, status) to `sim/live/rekaman/<time>.json`. Maximum length 5 minutes
  per recording; after that the recording stops automatically with a message.
- **The "Export replay" button** in the viewer calls a server endpoint. The HTML file is saved in
  `sim/live/rekaman/` and also offered as a browser download.
- **Export:** one `.html` file with three.js inlined, simplified meshes (vertex arrays), and the frames.
  Target size < 10 MB for 60 s.
  - The replay viewer uses the **same** display code as the live viewer (shared modules); only its state
    source differs.
- **Demos:** the existing `Scenario` scenarios (and a few new ones) run faster than real time through
  `SimSession`, then are saved as recordings.

### 7.6 Honesty of the display

A HUD banner is always visible:
- "Motor: placeholder diskalakan ×1.87 (T/W 2.0)" (placeholder scaled) or "Motor: placeholder asli,
  tidak bisa melayang" (original placeholder, cannot hover).
- "Bantuan ketinggian: ALAT LATIHAN, bukan firmware" (altitude assist: TRAINING AID, not firmware) when
  on.
- "Sumbu IMU: asumsi datasheet" (IMU axes: datasheet assumption).

Recordings and replays carry the banner too.

### 7.7 Testing

- **Python (pytest, in `sim/tests/`):**
  - `SimSession` identical to the old `run()` for several scenarios (exactly the same final state).
  - Commander watchdog: 500 ms levelled, 2000 ms off, thrust lock.
  - Control signs: stick forward/right/yaw right gives the correct motion.
  - Collisions with walls/gates/flipping.
  - Gate counter.
  - Server protocol (`tornado.testing`): `init` sent, input applied, state flowing, events applied.
  - Recording → export gives a standalone HTML that contains the frames and references no external URL.
  - Real-time pace: 5 s of simulation does not fall more than 5% behind the wall clock.
- **JS (`node --test`, pure modules):** stick mapping (deadzone, expo), `dunia_ke_three`, and replay
  timeline interpolation.
- **Visual:** checked with the app's built-in browser (screenshots of the live viewer and the replay)
  before hand-over.

### 7.8 Folder layout (proposed)

```
sim/live/
  server.py            tornado: HTTP + WebSocket + simulation thread
  sesi.py              real-time loop on SimSession, input, watchdog, world, recording
  dunia.py             room, gates, collisions, score
  ekspor.py            recording -> standalone HTML
  demo.py              demo scenarios -> recordings
  static/
    viewer.html, hp.html
    js/ (scene.js, input.js, hud.js, graf.js, util.js)   ES modules
    vendor/three/      three.js + STLLoader + OrbitControls (pinned version)
  rekaman/             JSON recordings and exported HTML
  tests_js/            node --test tests
```

Usage: `D:\Anaconda\python.exe sim\live\server.py`, then open `http://localhost:8765` on the PC or
`http://<PC-IP>:8765/hp` on the phone.

## 8. Decisions taken by Claude (the user can correct them)

- Motors **scaled to T/W 2.0** by default (as in the dynamic checks), with a switch to the original
  placeholder.
- Altitude assist **off by default** (practice must match the real drone).
- Control limits: 30° and 200°/s, thrust 0–60000.
- A 6 × 6 × 3 m room with 3 gates.
- FPV FOV 120°.
- Port 8765.
- three.js vendored locally, not fetched from a CDN each time.
- One simulation for many viewers.
- Standalone replay as one HTML file.

## 9. Left to the builder

- HUD layout, colours and style.
- Gate positions and room details (textures, lighting).
- Mesh simplification for export.
- Details of the prop blur effect.
- Internal structure of the JS modules (as long as the pure functions stay tested).
- The three.js version (a stable, long-released version, pinned exactly).

## 10. Possible follow-ups

- Listening to the real ESP-Drone app's UDP packets (needs a hotspot with the drone's IP, 192.168.43.42).
- An analog-style FPV view.
- Comparing real flight logs with the replay.

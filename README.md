# Animatronic head: vision tracker, Simulink CAD twin, real hardware

```
webcam / photo ──► vision_tracker.py ──UDP 5005──► FaceDigitalTwin.slx ──USB──► Arduino Uno + PCA9685 ──► 10 servos
                                                       │
                                                       └─► Mechanics Explorer: CAD twin of fully-assembled-head.step
```

The twin and the head are driven by **the same servo commands**. `HwMap` computes the
degrees sent to the board, `HwTx` sends them, and `ServoModel` (a copy of the firmware's
50 Hz motion filter) moves the CAD joints. The screen therefore moves the way the
servos do.

## Phone + ESP32 (no laptop)

The Flutter app `mobile/robot_head_app` tracks your face on the phone and drives the head through
an ESP32 bridge (`firmware/esp32_bridge`), with two-way audio. Architecture, full wiring, bring-up
and the Egypt parts list: [docs/phone_system.md](docs/phone_system.md). To watch the CAD twin
at the same time: `.\run_project.bat -Com none -NoTracker` and enter the laptop IP in the app.

## Run

```
.\run_project.bat                 # Uno on COM5 (twin only, with a warning, if COM5 is absent)
.\run_project.bat -Com auto       # the only COM port
.\run_project.bat -Com none       # twin only, the head is not driven
```

* Simulink `Preset` block: `-1` = live UDP, `0..4` = neutral/happy/surprised/angry/sad.
* `EStop = 1`: every channel goes back to neutral. `HW Enable = 0`: stops sending to the head.
* Stopping the simulation centres every servo and closes the port.
* Only one program may own the COM port: do not run `serial_bridge.py` or
  `facial_digital_twin.m` at the same time.

## Files

| File | Purpose |
|---|---|
| `face_config.m` | Every shared number: presets, filter, hardware mapping, firmware motion, twin joint directions and limits. Run `build_face_model` after editing it. |
| `build_face_model.m` | Builds `FaceDigitalTwin.slx` (v4) |
| `face_hw.m` | Serial link to the Uno (`<M,ch,deg>`), called by the model |
| `firmware/robot_head_controller/` | Uno + PCA9685 firmware (FW2: `<A,...>` 50 Hz frames; flashed with arduino-cli) |
| `face_udp.m` | Newest-packet UDP receiver used by the model (no backlog, reports packet age) |
| `face_pace.m` | Real-time pacing without catch-up bursts (keeps Mechanics Explorer live) |
| `cad/fully-assembled-head.step` | Source CAD (Hayley Bloch, CC BY-SA 4.0). Too large for this repo: get it from the original author; `cad/parts` and `cad/bodies` are included |
| `cad/step_to_parts.py`, `cad/build_bodies.py` | STEP → one STL per part → one STL per moving body (`cad/bodies`) |
| `test_twin.m` | Offline test: all presets, mock serial, joint directions |
| `test_live.m` | Real-time UDP test: `test_live` (test sender) or `test_live('tracker')` (webcam) |
| `test_hardware.m` | `test_hardware('COM5')`: firmware handshake, then presets 0..4 on the real head |
| `render_twin_pose.m` | Pictures of the Simscape twin in any pose (`docs/twin_*.png`) |

## Twin kinematics (from the CAD, mm, face toward −Y, robot's right = −X)

| Channel | Joint(s) | Pivot |
|---|---|---|
| NeckPan / NeckTilt | Z at (−0.3, 23) / X at y 26, z −53 | 2-axis neck |
| Jaw | X at y −50, z −28 | jaw hinge |
| EyePan / EyeTilt | Z then X through each eyeball centre (±31, −97, 30) | both eyes together |
| R-Lid / L-Lid | X through the eyeball centre | |
| R-Brow / L-Brow | parallelogram: crank at (y −55.6, z 78.6), coupler at (y −95.6), idler at (y −64.6, z 59.5) | brow keeps its angle |
| Lip | gear-driven gripper: gears at (∓10.5, −55), parallel arms at (∓4.5, −75.5) | mouth corners keep their angle |

Each servo is assumed to drive its part 1:1 (`TW.GAIN`). `TW.LIM` keeps the twin inside
the range the parts can physically reach. Pushrods and eye linkages are drawn fixed.

## Calibration: make the head match the twin

The CAD pose is the twin's neutral, so each servo's centre must put its part in that
pose. Use the Arduino Serial Monitor (115200 baud) with the firmware commands:

1. `<C,ch,us>`: move channel `ch` to the pulse `us` (700..2300) until the part sits as in
   `docs/twin_neutral.png`.
2. `<I,ch,1>`: if a part moves the opposite way to the twin, invert that channel. Or flip
   the sign in `face_config.m` → `HW.SIGN`, then rebuild.
3. `<W>`: save to EEPROM. `<P>` prints the calibration.

## Tests

```
matlab -batch "test_twin"     % offline: presets, serial frames == twin input, joint directions
matlab -batch "test_live"     % real-time UDP -> model -> serial (mock), needs Python 3.12
matlab -batch "test_live('tracker',20)"   % same with the real vision tracker on the webcam
py -3.12 vision_tracker.py --headless --duration 15 --port 5999   % tracker benchmark
```
In MATLAB (with the Uno on COM5 and servo power on): `test_hardware('COM5')`.

## Responsiveness (measured)

| Stage | Before | Now |
|---|---|---|
| Tracker | 15 packets/s, 30 ms per frame | 30 packets/s, about 17 ms per frame |
| Tracker filter (One-Euro) | ~67 ms behind a fast move | ~33 ms; a 2° dead-band keeps a still face steady |
| UDP into Simulink | DSP block, one queued packet per step (backlog could grow) | `face_udp.m` always takes the newest packet; packet age median 12 ms (block "Packet age ms") |
| Simulink smoothing | 4–10 Hz | 12–18 Hz |
| Serial | 25 Hz, 10 `<M>` commands in whole degrees | 50 Hz, one `<A,...>` frame in 0.1° (FW2 firmware) |
| Firmware follower | 25–45 rad/s, 135°/s cap | 60–110 rad/s, 450°/s cap |
| Mechanics Explorer on screen | 0.3 s growing to ~1 s behind (Explorer replays at 1x, Simulink pacing caught up in bursts) | 65–110 ms to first motion, steady (`face_pace.m` never catches up) |
| 3D view | ~100k triangles | ~33k (big bodies simplified) |
| Move → servos at 90% | ~280 ms | ~80 ms (chain simulation) |

The twin's `ServoModel` uses the same firmware numbers (`face_config.m` → `FW`), so the screen and
the head stay in step. If the head ever twitches, lower `FW.RESPONSE` (and set the same values in
the firmware), or raise `DEADBAND` in `vision_tracker.py`.

## Running: one script per case

Run `setup_once.bat` once (firewall rule + MATLAB on the fast graphics card).

| Script | Camera | Audio | Real head |
|---|---|---|---|
| `run_laptop.bat` | laptop | - | no |
| `run_laptop_hw.bat` | laptop | - | Uno on USB (COM5) |
| `run_phone.bat` | phone | phone <-> laptop | no |
| `run_phone_hw.bat` | phone | phone <-> laptop | Uno on USB (COM5) |
| `run_phone_esp32.bat` | phone | phone <-> ESP32 | ESP32 |

To stop: Stop in Simulink, then close MATLAB and the bridge window.
In the two `run_phone*` cases `phone_bridge.py` stands in for the ESP32: leave **Laptop twin IP**
empty, the app finds the laptop as the robot head and its E-STOP stops the twin and the Uno.

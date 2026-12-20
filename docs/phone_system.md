# Robot Head: phone + ESP32 system

The phone app replaces the laptop vision tracker. It tracks your face on the phone and sends
the head's 10 channel values to an ESP32 over Wi-Fi. The ESP32 passes them to the Arduino Uno
over a serial link, and the Uno drives the 10 servos through the PCA9685. The ESP32 also
carries audio both ways: phone → robot speaker, and robot microphone → phone.

```
 Phone (Flutter app)                      ESP32 DevKit (esp32_bridge.ino)           Arduino Uno (FW2, unchanged)
 camera → MediaPipe on the phone ──UDP 5005──► timeout + smoothing + servo map ──UART──► <A,...> 50 Hz ──I2C──► PCA9685 ──► 10 servos
 mic ─────────────────────────────UDP 5010──► jitter buffer ──I2S──► MAX98357A ──► speaker
 speaker ◄────────────────────────UDP 5011─── INMP441 ──I2S──┘
 status bar ◄─────────────────────UDP 5006─── telemetry (4 Hz) + replies to HELLO
 (optional) laptop: FaceDigitalTwin.slx gets the same UDP 5005 packets → the CAD twin moves too
```

| Folder | What |
|---|---|
| `mobile/robot_head_app/` | Flutter app (Android tracking in `android/app/src/main/kotlin/.../FaceTracker.kt`, logic in `lib/`) |
| `firmware/esp32_bridge/esp32_bridge.ino` | ESP32 bridge: Wi-Fi, servo mapping, audio |
| `firmware/robot_head_controller/` | Uno firmware FW2. **No change**: the ESP32 sends the same `<A,...>` frames Simulink sends |

## 1. Where the face tracking runs: on the phone

**Recommendation: run the tracking on the phone, and send only the 10 channel values.** The
laptop Simulink twin can listen to the same packets if you want it.

| | On the phone (chosen) | Stream video to a laptop/server | Hybrid |
|---|---|---|---|
| Data on Wi-Fi | ~70 bytes × 30/s ≈ **2 kB/s** | 640×480 JPEG at 30 fps ≈ 1–1.5 MB/s (8–12 Mbit/s) | as on the phone |
| Latency added | model only (MediaPipe on the phone GPU) | JPEG encode + Wi-Fi + decode + model + reply, usually 50–150 ms more and with jitter | — |
| Works without a laptop | yes | no: the goal was to remove the laptop | yes |
| ESP32 load | trivial | an ESP32 cannot route that video reliably while it also does audio | trivial |
| Phone heat / battery | runs the model: warm after a long session | encodes video: also warm, plus the radio stays busy | — |

Why it fits this head:
- The phone runs **the same model file as the laptop** (`face_landmarker.task`, MediaPipe
  FaceLandmarker with the 52 expression blendshapes and the head pose). The app's
  `lib/face_mapping.dart` is a line-by-line port of `vision_tracker.py`. A test checks it gives
  the same angles to 1e-9 on 25 random faces (`test/mapping_test.dart`), so the head moves the
  way it does now.
- Google ML Kit was rejected: it gives no blendshapes, no eye gaze and no brow measurements,
  so brows, gaze and lids would need new and weaker heuristics.
- To keep the phone cool: frames are 640×480, the camera keeps only the newest frame (no queue),
  and the GPU runs the model (falls back to CPU automatically).

**Hybrid option already built in:** in the app's settings, enter the laptop's IP. The phone then
also sends every packet to Simulink and the CAD twin follows (see §6).

### App structure

```
lib/main.dart          UI + Controller (modes: Live / Presets / Manual, E-STOP, talk, listen)
lib/face_source.dart   Native tracker channel + camera preview widget
lib/face_mapping.dart  Blendshapes → 10 channels (port of vision_tracker.py): calibration,
                       head-turn hold, One-Euro filter, emotion detection
lib/protocol.dart      Ports, packet formats, presets, SAFE RANGES (first clamp)
lib/robot_link.dart    UDP control out, heartbeat + telemetry, auto-discovery beacon
lib/audio_link.dart    Phone mic → robot speaker, robot mic → phone speaker
android/.../FaceTracker.kt  CameraX (front, 640×480, newest frame) → MediaPipe LIVE_STREAM
```

What the status bar shows:

| Chip | Meaning |
|---|---|
| Robot `12 ms` / Searching / Robot lost | telemetry received in the last 2 s; round-trip time of the heartbeat |
| Uno OK / Uno no reply | the Uno answered `<P>` in the last 90 s (asked at boot and while idle) |
| Tracking 30 fps / Calibrating 60% / Head turned / No face | face tracker state |
| Out 30/s · in 30/s | packets the phone sends / packets the ESP32 receives |

Behaviour that keeps the head safe:
- **No face for 2 s:** the head glides to neutral.
- **Packets stop arriving at the ESP32 for 0.6 s** (Wi-Fi drops, app closed): the ESP32 eases
  every servo to neutral.
- **E-STOP:** latched on the ESP32, and the app repeats it every 0.5 s. The head holds neutral
  until you press RELEASE.

## 2. Protocol

| Port | Direction | Format |
|---|---|---|
| 5005 | phone → ESP32 (and laptop) | `seq,t_epoch_s,a0,…,a9,emo\n`: the laptop tracker's packet, unchanged. Channel values: neutral 180 (ch 0–8) / 90 (ch 9) |
| 5006 | phone → ESP32 | `HELLO <ms>` (every 0.5 s), `ESTOP 1\|0`, `MIC 1\|0`, `VOL 0..100`, `GAIN 0..4` |
| 5006 | ESP32 → phone | JSON telemetry, 4 Hz plus a reply to each HELLO: `{"uno":s,"rx":pps,"age":ms,"estop":0,"mic":0,"vol":80,"spk":ms,"echo":ms,"up":s}` |
| 5007 | ESP32 broadcast | `ROBOTHEAD <ip>` every second: the app finds the head on any network |
| 5010 | phone → ESP32 | audio: uint16 seq LE + uint16 0 + 320 × PCM16 LE (16 kHz mono, 20 ms) |
| 5011 | ESP32 → phone | same audio format, robot microphone |
| UART 115200 | ESP32 → Uno | `<A,d0,…,d9>\n` every 20 ms: tenths of a degree from the calibrated centre (FW2) |

**Three limits, so no servo can be driven into its mechanical stop:**
1. The app clamps every channel to `safeMin/safeMax` (`lib/protocol.dart`). These are computed from `MAX_DEG`, so
   sliders and presets cannot ask for more than the servo may do.
2. The ESP32 clamps each servo to `MAX_DEG` (±45° brows, eyes and neck; ±75° jaw; ±80° lids;
   ±65° mouth), the same numbers as `face_config.m`.
3. The Uno clamps each pulse to its calibrated `lo/hi` in EEPROM (set with `<L,ch,lo,hi>` and
   save with `<W>`). **This is the real mechanical limit.** Set it once per servo, with the head
   assembled and the horn moved by hand to where it stops.

The servo mapping in `esp32_bridge.ino` (SIGN, POS_SCALE, MAX_DEG, eyelid gains, neck swap) is
copied from `face_config.m`. If you retune one, copy the change to the other.

## 3. Roles of the boards

- **Uno: servos only**, unchanged. It keeps the PCA9685 on I2C and the smooth 50 Hz servo motion
  (FW2) you tuned, and it does the last safety clamp.
- **ESP32: Wi-Fi + audio + mapping.** It has the radio and two I2S buses (one for the
  speaker, one for the mic). The Uno has neither, and could not stream 16 kHz audio.
- The link between them is the Uno's hardware serial port (D0/D1), at 115200 baud, through a
  level shifter.
  - SoftwareSerial is not reliable at 115200.
  - Moving the PCA9685 onto the ESP32 would remove the Uno, but then the motion firmware and
    its calibration would need porting and retuning.

> **USB vs ESP32:** the Uno's USB chip also uses D0/D1. In phone mode, **unplug the Uno's USB**.
> To upload new firmware to the Uno, or to drive it from Simulink over USB again,
> **remove the wire on Uno D0** first.

## 4. Wiring, pin to pin

ESP32 board: **ESP32-WROOM-32 "DevKit V1"** (30 or 38 pins: the GPIO numbers are printed next to
the pins on both). Unused pins are deliberately avoided:
- strapping pins 0, 2*, 5, 12, 15 (*2 drives only the on-board LED)
- flash pins 6–11

### 4.1 Power (two supplies, one ground point)

The servos (3× MG996R stall at ~2.5 A each, 7× MG90S ~0.7 A) get their **own** supply. Their
current spikes then cannot reset the ESP32/Uno, or put buzzing into the audio.

| From | → | To | Wire / note |
|---|---|---|---|
| PSU-S 5 V 10 A **+V** | → | PCA9685 **V+** screw terminal (+) | 18 AWG (1 mm²), short |
| PSU-S 5 V 10 A **−V / COM** | → | PCA9685 **GND** screw terminal (−) | 18 AWG |
| 2200 µF 16 V electrolytic **+** | → | PCA9685 V+ terminal (+) | right at the terminal; **−** leg → (−) terminal |
| PSU-L 5 V 3 A **+** | → | **Uno 5V** pin | this is the logic 5 V rail ("L5V") |
| PSU-L 5 V 3 A **−** | → | **Uno GND** pin | |
| Uno 5V | → | ESP32 **VIN** (5V) | |
| Uno GND | → | ESP32 **GND** | |
| Uno 5V | → | MAX98357A **VIN** | |
| Uno GND | → | MAX98357A **GND** | |
| 470 µF 16 V + 100 nF | ↔ | across ESP32 VIN–GND | at the ESP32 pins |
| 100 µF 16 V + 100 nF | ↔ | across MAX98357A VIN–GND | at the amp pins |
| 100 nF | ↔ | across INMP441 VDD–GND | at the mic |

Ground: the PCA9685 board connects its logic GND to its servo GND, so the Uno-GND → PCA9685-GND
wire (§4.2) is the **single** joint between the two supplies. Do not add a second wire between
PSU-S − and PSU-L −: two paths make a ground loop, which is heard as buzz from the speaker.

Do not connect PSU-S to the Uno, and never power the servos from the Uno's 5V pin.

### 4.2 Uno ↔ PCA9685 ↔ servos (as wired now)

| From | → | To |
|---|---|---|
| Uno **A4 (SDA)** | → | PCA9685 **SDA** |
| Uno **A5 (SCL)** | → | PCA9685 **SCL** |
| Uno **5V** | → | PCA9685 **VCC** (chip logic, not servo power) |
| Uno **GND** | → | PCA9685 **GND** (logic header) |
| PCA9685 **OE** | → | leave unconnected (pulled low on the board = outputs on) |

| PCA9685 channel | Servo | Type |
|---|---|---|
| CH0 | Right eyebrow | MG90S |
| CH1 | Left eyebrow | MG90S |
| CH2 | Jaw | MG996R |
| CH3 | Eye pan | MG90S |
| CH4 | Eye tilt | MG90S |
| CH5 | Right eyelid | MG90S |
| CH6 | Left eyelid | MG90S |
| CH7 | Mouth corners | MG90S |
| CH8 | Neck servo (currently receives tilt: `SWAP_NECK`) | MG996R |
| CH9 | Neck servo (currently receives pan) | MG996R |

Servo plug: brown/black → **GND** row, red → **V+** row, orange/yellow → **PWM** row.
Keep the neck servos on CH8/CH9 as they are now; the swap is handled in software.

### 4.3 ESP32 ↔ Uno serial (through a 4-channel BSS138 level shifter)

The Uno's TX outputs 5 V, which would damage the ESP32's 3.3 V input.

| From | → | To |
|---|---|---|
| Uno **5V** | → | level shifter **HV** |
| ESP32 **3V3** | → | level shifter **LV** |
| Uno **GND** | → | level shifter **GND** (HV side) |
| ESP32 **GND** | → | level shifter **GND** (LV side) |
| Uno **D1 (TX)** | → | level shifter **HV1** |
| level shifter **LV1** | → | ESP32 **GPIO16** (RX2) |
| ESP32 **GPIO17** (TX2) | → | level shifter **LV2** |
| level shifter **HV2** | → | Uno **D0 (RX)** |

**Fallback if no level shifter is in stock** (resistor divider, one direction each):

| From | → | To |
|---|---|---|
| Uno **D1 (TX)** | → | **1 kΩ** → junction J |
| junction J | → | ESP32 **GPIO16** |
| junction J | → | **2 kΩ** (or 2 × 1 kΩ in series) → **GND** (J sits at 5 V × 2/3 = 3.3 V) |
| ESP32 **GPIO17** | → | Uno **D0** directly (3.3 V is above the Uno's 3.0 V "high" threshold; it works, but with little margin) |

### 4.4 ESP32 → MAX98357A amplifier → speaker

| From | → | To |
|---|---|---|
| ESP32 **GPIO26** | → | MAX98357A **BCLK** |
| ESP32 **GPIO25** | → | MAX98357A **LRC** |
| ESP32 **GPIO22** | → | MAX98357A **DIN** |
| MAX98357A **GAIN** | → | leave unconnected (9 dB) |
| MAX98357A **SD** | → | leave unconnected (on, left+right mixed: right for mono) |
| MAX98357A **+** (speaker out) | → | speaker **+** |
| MAX98357A **−** (speaker out) | → | speaker **−** |

The amp output is bridged: **never connect either speaker wire to GND.** Speaker: 4–8 Ω, 2–3 W.

### 4.5 INMP441 microphone → ESP32

| From | → | To |
|---|---|---|
| INMP441 **VDD** | → | ESP32 **3V3** (never 5 V) |
| INMP441 **GND** | → | ESP32 **GND** |
| INMP441 **SCK** | → | ESP32 **GPIO14** |
| INMP441 **WS** | → | ESP32 **GPIO27** |
| INMP441 **SD** | → | ESP32 **GPIO33** |
| INMP441 **L/R** | → | **GND** (left channel, as the firmware expects) |

Keep the mic wires under ~15 cm, away from servo cables and the speaker. Point the mic hole
outward, not toward the speaker.

## 5. Bring-up

1. **ESP32 firmware.** In the Arduino IDE: Boards Manager → install "esp32 by Espressif" (3.x).
   Board "ESP32 Dev Module". Open `firmware/esp32_bridge/esp32_bridge.ino` → Upload. Or from a
   terminal:
   ```
   arduino-cli compile --fqbn esp32:esp32:esp32 firmware/esp32_bridge
   arduino-cli upload  --fqbn esp32:esp32:esp32 -p COMx firmware/esp32_bridge
   ```
   The Serial Monitor (115200) prints `Robot head at 192.168.4.1`. Change `AP_PASS` before you
   rely on it. To use your home router instead, set `STA_SSID/STA_PASS`; the app finds the head
   through the beacon.
2. **Power test without servos plugged in:** measure 5.0 V at PCA9685 V+, Uno 5V and ESP32 VIN.
3. **Serial link:** wire §4.3, unplug the Uno's USB, and power on. Within ~2 s the app's
   "Uno OK" chip turns green, once the phone is connected (step 4).
4. **App:** the phone joins Wi-Fi `RobotHead` (password `robothead123`) → open **Robot Head**.
   The "Robot … ms" chip turns green. Look at the camera with a relaxed face for 1.5 s
   (calibration). Then move: the head follows.
   - If raising your right brow moves the robot's left brow, turn on **Settings → Swap left/right**.
   - **Calibrate neutral face** redoes the calibration at any time.
5. **Servo limits:** with the head assembled, use **Manual** mode and push each slider to its end
   slowly. If a part touches its stop before the slider ends, set that channel's EEPROM limit over
   USB (Simulink/serial monitor): `<L,ch,lo,hi>` then `<W>`. Pulses are in µs; centre 1500,
   11.1 µs per degree.
6. **Audio:** hold **Hold to talk** → your voice plays from the robot. Press **Listen** → the
   phone plays the robot's mic.
   - It is half duplex while you hold Talk, so there is no feedback.
   - Volume and mic gain are in Settings.

### Building the app

The Android toolchain is needed: install **Android Studio** → SDK, run
`flutter doctor --android-licenses`, plug the phone in with USB debugging on, then:
```
cd mobile/robot_head_app
flutter run --release
```
`flutter test` runs the mapping/protocol tests. `py -3.12 mobile/robot_head_app/tool/make_fixture.py`
(from the RP folder) regenerates the reference after `vision_tracker.py` is retuned.

**iOS:** the app builds and every feature works except live face tracking. The native tracker
(`FaceTracker.kt`) exists for Android only. The iOS version would be the same in Swift with the
`MediaPipeTasksVision` pod.

## 6. Phone + laptop twin together

1. Connect the laptop to the same Wi-Fi as the phone (the `RobotHead` access point works). Note
   the laptop's IP (`ipconfig`, e.g. 192.168.4.3).
2. Start only the twin: `.\run_project.bat -Com none -NoTracker`. Allow MATLAB through the
   Windows firewall for UDP 5005 when Windows asks.
3. In the app: **Settings → Laptop twin IP** = that address. The ESP32 drives the head, and the
   twin moves from the same packets.

## 7. Parts list (Egypt)

The stock at **Free Electronics** and **RAM Electronics** changes week to week, and neither shop's
catalogue showed up in a web search, so **check each item on the shop's site or by phone before
going**. Search them with the exact terms below. If an item is sold out, the fallback column
works with the same wiring or with the small change stated. Other Egyptian sellers that list
these parts:
- **Future Electronics** ([store.fut-electronics.com](https://store.fut-electronics.com/products/max98357-i2s-3w-class-d-amplifier-audio-decoder-module) listed the MAX98357 at LE 90)
- **Makers Electronics** ([makerselectronics.com](https://makerselectronics.com/product/max98357a-i2s-amplifier-module/), listed but out of stock when checked)
- **Ubuy Egypt**, which sells imported multi-packs of the [INMP441](https://www.ubuy.com.eg/en/product/M75V94NLS-10pcs-inmp441-omnidirectional-microphone-module-mems-high-precision-low-power-24-bit-data-i2s-interface-digital-output-high-sensitivity-i2s-interface) and the [MAX98357](https://www.ubuy.com.eg/en/product/MDP2TK9YG-3pcs-max98357-i2s-class-d-audio-amplifier-module-support-esp32), with slower delivery.

| # | Part | Qty | Search for | Notes | If sold out |
|---|---|---|---|---|---|
| 1 | ESP32 board | 1 | `ESP32 DevKit V1`, `ESP32-WROOM-32 development board`, `ESP32 30 pin` | You may already have it. Classic ESP32 = 2 I2S buses + Wi-Fi | `NodeMCU-32S` / `ESP32 38 pin` (same GPIO numbers). An **ESP32-S3** board also works; change the pin numbers at the top of the sketch. Avoid ESP32-C3/S2 for this (one I2S bus only) |
| 2 | I2S MEMS microphone | 1 | `INMP441`, `INMP441 I2S microphone module` | Digital: no noise pickup on the wires, 3.3 V | `SPH0645 I2S microphone` (same wiring and code; adjust the mic gain in the app's Settings). An analog `MAX9814 microphone module` would need firmware changes; avoid "sound sensor" modules (KY-037/038), which give only loudness |
| 3 | I2S amplifier | 1 | `MAX98357A`, `MAX98357 I2S 3W class D amplifier` | Digital in, 3 W into 4 Ω, needs no DAC | `PCM5102A I2S DAC module` (BCK→GPIO26, LRCK→GPIO25, DIN→GPIO22, SCK→GND) + `PAM8403 amplifier module` (5 V) — no code change |
| 4 | Speaker | 1 | `speaker 4 ohm 3W 40mm`, `speaker 8 ohm 2W` | 40–50 mm fits in the head | any 4–8 Ω, 1–3 W speaker |
| 5 | Logic level converter | 1 | `logic level converter 4 channel bidirectional`, `BSS138 level shifter` | for the Uno ↔ ESP32 serial link | `TXS0108E 8 channel level shifter`, or the resistor divider in §4.3 (`resistor 1k`, `resistor 2k` / `2.2k`) |
| 6 | Servo power supply | 1 | `power supply 5V 10A`, `SMPS 5V 10A` (metal case) | 3× MG996R + 7× MG90S | `5V 20A` SMPS, or `12V 10A` + `XL4016 buck converter 8A` set to 5.5 V |
| 7 | Logic power supply | 1 | `adapter 5V 3A` + `DC jack female` | separate from the servos | `LM2596 buck converter` / `MP1584 buck` fed from a 9–12 V adapter, set to 5.0 V |
| 8 | Capacitors | 1 each + 3 | `capacitor 2200uF 16V`, `470uF 16V`, `100uF 16V`, `ceramic capacitor 104` (100 nF) ×3 | bulk + decoupling | `1000uF 16V` ×2 in parallel instead of 2200 µF; 10–25 V ratings all fine |
| 9 | Wire + terminals | — | `silicone wire 18 AWG`, `jumper wires female female`, `screw terminal 2 pin` | 18 AWG for servo power | `wire 1mm`/`1.5mm` copper |
| 10 | PCA9685 (have) | — | `PCA9685 16 channel servo driver` | spare | — |

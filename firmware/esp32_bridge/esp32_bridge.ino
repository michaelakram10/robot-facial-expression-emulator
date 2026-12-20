/*
 * esp32_bridge.ino - Wi-Fi + audio bridge for the robot head (ESP32-WROOM-32 DevKit).
 *
 *   phone (Flutter app) --Wi-Fi UDP--> ESP32 --UART2 115200--> Arduino Uno (FW2) --I2C--> PCA9685
 *   phone mic  --UDP 5010--> ESP32 --I2S0--> MAX98357A --> speaker
 *   INMP441 mic --I2S1--> ESP32 --UDP 5011--> phone speaker
 *
 * The phone sends the SAME packet the laptop tracker sends to Simulink, on UDP 5005:
 *   seq,t_epoch_s,a0,...,a9,emo\n     logical channels, neutral 180 (ch 0-8) / 90 (ch 9)
 * This sketch does what the Simulink blocks Condition + HwMap do (values copied from
 * face_config.m: keep both in step), then sends one FW2 frame per 20 ms to the Uno:
 *   <A,d0,...,d9>\n                   tenths of a degree from the calibrated centre
 * The Uno clamps every channel again to its EEPROM lo/hi pulse limits.
 *
 * Commands, UDP 5006 (text), and the telemetry reply (JSON) go to the same port:
 *   HELLO <ms>    heartbeat from the app (sets the phone address; <ms> is echoed for RTT)
 *   ESTOP 1|0     latch / release emergency stop (head goes to neutral and stays there)
 *   MIC 1|0       stream the robot microphone to the phone
 *   VOL 0..100    speaker volume          GAIN 0..4   microphone gain (x2 steps)
 * Telemetry "uno" = seconds since the Uno last answered <P> (-1 = never). <P> is sent at
 * boot and every 10 s while no face packets arrive, because answering it stalls the Uno.
 * Beacon: "ROBOTHEAD <ip>" broadcast on UDP 5007 every second (the app finds the head).
 *
 * Audio packets (both ways): 4-byte header (uint16 seq LE, uint16 0) + 320 samples
 * PCM16 LE mono 16 kHz = 20 ms.
 *
 * Board: "ESP32 Dev Module" (Arduino core 3.x).  Pins: see docs/phone_system.md.
 */
#include <WiFi.h>
#include <WiFiUdp.h>
#include <ESP_I2S.h>

// ------------------------------------------------------------------ network
#define AP_SSID   "RobotHead"
#define AP_PASS   "robothead123"          // at least 8 characters
#define STA_SSID  ""                      // set to join a home router instead of the access point
#define STA_PASS  ""

const uint16_t PORT_CTRL = 5005, PORT_CMD = 5006, PORT_BEACON = 5007;
const uint16_t PORT_SPK = 5010, PORT_MIC = 5011;

// ------------------------------------------------------------------ pins (ESP32 DevKit V1)
const int PIN_UNO_RX  = 16;   // UART2 RX  <- level shifter <- Uno D1 (TX)
const int PIN_UNO_TX  = 17;   // UART2 TX  -> level shifter -> Uno D0 (RX)
const int PIN_AMP_BCLK = 26;  // MAX98357A BCLK
const int PIN_AMP_LRC  = 25;  // MAX98357A LRC
const int PIN_AMP_DIN  = 22;  // MAX98357A DIN
const int PIN_MIC_SCK  = 14;  // INMP441 SCK
const int PIN_MIC_WS   = 27;  // INMP441 WS
const int PIN_MIC_SD   = 33;  // INMP441 SD
const int PIN_LED      = 2;   // on-board LED: on = phone connected

// ------------------------------------------------------------------ mapping (face_config.m)
const int N = 10;
const float NEUTRAL[N]   = {180, 180, 180, 180, 180, 180, 180, 180, 180, 90};
const float CH_MAX[N]    = {360, 360, 360, 360, 360, 360, 360, 360, 360, 180};
const float FC[N]        = {15, 15, 15, 15, 15, 18, 18, 15, 12, 12};      // Hz
const float SIGN[N]      = {-1.5, 1.5, -1, 1, 1, -1, 1, 1.6, -1, 1};
const float POS_SCALE[N] = {1, 1, 2.5, 1.2, 1.2, 2, 2, 2.0, 0.7, 0.7};
const float MAX_DEG[N]   = {45, 45, 75, 45, 45, 80, 80, 65, 45, 45};       // safe travel
const float LID_NEG = 1.6, LID_POS = 0.5;
const float NECK_PAN_DIR = -1, NECK_TILT_DIR = -1;
const bool  SWAP_NECK = true;
// The built phone app sends the neck axes exchanged (it measures head pose on the
// sideways camera image). Same correction and signs as face_udp.m: keep in step.
// Set PHONE_NECK_FIX to false once the app is fixed and rebuilt.
const bool  PHONE_NECK_FIX = true;
const float PHONE_PAN_SIGN = 1, PHONE_TILT_SIGN = 1;
const uint32_t TIMEOUT_MS = 600;          // no packet for this long -> ease back to neutral
const uint32_t TICK_MS = 20;              // 50 Hz, one firmware servo frame

// ------------------------------------------------------------------ audio
const int RATE = 16000, FRAME = 320;      // 20 ms
const int RING = 8192;                    // samples (512 ms) speaker buffer
const int START_FILL = 3 * FRAME;         // 60 ms jitter buffer before playing
const int MAX_FILL = 10 * FRAME;          // above 200 ms: drop the oldest (keeps latency low)

WiFiUDP udpCtrl, udpCmd, udpBeacon, udpSpk, udpMic;
I2SClass i2sAmp, i2sMic;

volatile bool micOn = false, estop = false;
volatile int volume = 80, micGain = 2;
IPAddress phoneIp;
volatile bool havePhone = false;
uint32_t lastPhoneMs = 0, lastPktMs = 0, lastUnoMs = 0, echoMs = 0;
float target[N], filt[N];
uint32_t pktCount = 0, pktWindowStart = 0; float pktRate = 0;
int16_t ring[RING]; volatile int rHead = 0, rTail = 0;   // speaker ring (one task)

// ================================================================== helpers
void setPhone(IPAddress ip) {
  phoneIp = ip; havePhone = true; lastPhoneMs = millis();
}

void hwMap(const float *cmd, int *d10) {
  float off[N], deg[N];
  for (int i = 0; i < N; i++) off[i] = cmd[i] - NEUTRAL[i];
  for (int i = 5; i <= 6; i++) off[i] *= (off[i] < 0) ? LID_NEG : LID_POS;
  off[8] *= NECK_PAN_DIR;
  off[9] *= NECK_TILT_DIR;
  for (int i = 0; i < N; i++) {
    float v = roundf(off[i] * SIGN[i] * POS_SCALE[i] * 10.0f) / 10.0f;
    deg[i] = constrain(v, -MAX_DEG[i], MAX_DEG[i]);
  }
  if (SWAP_NECK) { float t = deg[8]; deg[8] = deg[9]; deg[9] = t; }
  for (int i = 0; i < N; i++) d10[i] = (int)lroundf(deg[i] * 10.0f);
}

bool parseCtrl(char *s, float *out) {      // seq,t,a0..a9,emo
  char *tok = strtok(s, ",");
  int k = 0; float v[13];
  while (tok && k < 13) { v[k++] = atof(tok); tok = strtok(nullptr, ","); }
  if (k < 12) return false;
  for (int i = 0; i < N; i++) {
    float a = v[2 + i];
    if (!(a == a)) return false;            // NaN
    out[i] = constrain(a, 0.0f, CH_MAX[i]);
  }
  if (PHONE_NECK_FIX) {      // app gains: yaw 1.2, pitch 1.5
    float pan = out[8] - NEUTRAL[8], tilt = out[9] - NEUTRAL[9];
    out[8] = NEUTRAL[8] + constrain(PHONE_PAN_SIGN  *  1.2f / 1.5f * tilt, -45.0f, 45.0f);
    out[9] = NEUTRAL[9] + constrain(PHONE_TILT_SIGN * -1.5f / 1.2f * pan,  -40.0f, 40.0f);
  }
  return true;
}

// ================================================================== control (loop task)
void readControl() {
  char buf[200];
  int len;
  while ((len = udpCtrl.parsePacket()) > 0) {
    int n = udpCtrl.read(buf, sizeof(buf) - 1);
    if (n <= 0) continue;
    buf[n] = 0;
    float v[N];
    if (parseCtrl(buf, v)) {
      memcpy(target, v, sizeof v);
      lastPktMs = millis(); pktCount++;
      setPhone(udpCtrl.remoteIP());
    }
  }
}

void sendTelemetry() {
  if (!havePhone) return;
  char js[220];
  int n = snprintf(js, sizeof js,
    "{\"uno\":%ld,\"rx\":%.1f,\"age\":%ld,\"rssi\":%d,\"estop\":%d,\"mic\":%d,\"vol\":%d,"
    "\"spk\":%d,\"echo\":%lu,\"up\":%lu}",
    lastUnoMs ? (long)((millis() - lastUnoMs) / 1000) : -1L, pktRate,
    lastPktMs ? (long)(millis() - lastPktMs) : -1L,
    WiFi.getMode() == WIFI_MODE_AP ? 0 : WiFi.RSSI(),
    estop ? 1 : 0, micOn ? 1 : 0, volume,
    ((rHead - rTail + RING) % RING) * 1000 / RATE, (unsigned long)echoMs, millis() / 1000);
  udpCmd.beginPacket(phoneIp, PORT_CMD);
  udpCmd.write((const uint8_t *)js, n);
  udpCmd.endPacket();
}

void readCommands() {
  char buf[64];
  int len;
  while ((len = udpCmd.parsePacket()) > 0) {
    int n = udpCmd.read(buf, sizeof(buf) - 1);
    if (n <= 0) continue;
    buf[n] = 0;
    setPhone(udpCmd.remoteIP());
    char *arg = strchr(buf, ' ');
    long a = arg ? atol(arg + 1) : 0;
    if (!strncmp(buf, "HELLO", 5))      { echoMs = (uint32_t)a; sendTelemetry(); }
    else if (!strncmp(buf, "ESTOP", 5)) { estop = a != 0; sendTelemetry(); }
    else if (!strncmp(buf, "MIC", 3))   { micOn = a != 0; }
    else if (!strncmp(buf, "VOL", 3))   { volume = constrain(a, 0, 100); }
    else if (!strncmp(buf, "GAIN", 4))  { micGain = constrain(a, 0, 4); }
  }
}

void readUno() {                           // any "FW2" line = the Uno is alive
  static char line[96]; static int n = 0;
  while (Serial2.available()) {
    char c = Serial2.read();
    if (c == '\n' || n >= (int)sizeof(line) - 1) {
      line[n] = 0;
      if (strstr(line, "FW2")) lastUnoMs = millis();
      n = 0;
    } else if (c != '\r') line[n++] = c;
  }
}

void servoTick() {
  const float dt = TICK_MS / 1000.0f;
  bool live = !estop && lastPktMs && (millis() - lastPktMs) < TIMEOUT_MS;
  for (int i = 0; i < N; i++) {
    float tgt = live ? target[i] : NEUTRAL[i];
    float a = 1.0f - expf(-2.0f * PI * FC[i] * dt);
    filt[i] += a * (tgt - filt[i]);
  }
  int d10[N];
  hwMap(filt, d10);
  char frame[96];
  int k = snprintf(frame, sizeof frame, "<A");
  for (int i = 0; i < N; i++) k += snprintf(frame + k, sizeof frame - k, ",%d", d10[i]);
  snprintf(frame + k, sizeof frame - k, ">\n");
  Serial2.print(frame);
}

// ================================================================== audio tasks
void speakerTask(void *) {
  static uint8_t pkt[4 + 2 * FRAME];
  static int16_t out[FRAME];
  bool playing = false;
  uint16_t lastSeq = 0; bool haveSeq = false;
  for (;;) {
    int len;
    while ((len = udpSpk.parsePacket()) > 0) {
      int n = udpSpk.read(pkt, sizeof pkt);
      if (n < 6) continue;
      uint16_t seq = pkt[0] | (pkt[1] << 8);
      if (haveSeq && (int16_t)(seq - lastSeq) <= 0) continue;   // late / duplicate
      lastSeq = seq; haveSeq = true;
      int ns = (n - 4) / 2;
      const int16_t *s = (const int16_t *)(pkt + 4);
      for (int i = 0; i < ns; i++) {
        ring[rHead] = s[i];
        rHead = (rHead + 1) % RING;
        if (rHead == rTail) rTail = (rTail + 1) % RING;        // overflow: drop oldest
      }
      int fill = (rHead - rTail + RING) % RING;
      if (fill > MAX_FILL) rTail = (rHead - START_FILL + RING) % RING;  // latency cap
    }
    int fill = (rHead - rTail + RING) % RING;
    if (!playing && fill >= START_FILL) playing = true;
    if (playing && fill < FRAME) playing = false;                 // underrun: refill
    int vol = volume;
    for (int i = 0; i < FRAME; i++) {
      if (playing) { out[i] = (int16_t)((int32_t)ring[rTail] * vol / 100); rTail = (rTail + 1) % RING; }
      else out[i] = 0;
    }
    i2sAmp.write((uint8_t *)out, sizeof out);                     // blocks: paces at 16 kHz
  }
}

void micTask(void *) {
  static int32_t raw[FRAME];
  static uint8_t pkt[4 + 2 * FRAME];
  uint16_t seq = 0;
  float xPrev = 0, yPrev = 0;                                    // DC blocker
  for (;;) {
    size_t got = i2sMic.readBytes((char *)raw, sizeof raw);     // blocks ~20 ms
    if (got < sizeof raw || !micOn || !havePhone) continue;
    int16_t *s = (int16_t *)(pkt + 4);
    int shift = 16 - micGain;                                    // 24-bit sample in 32-bit slot
    for (int i = 0; i < FRAME; i++) {
      float x = (float)(raw[i] >> shift);
      float y = x - xPrev + 0.995f * yPrev;
      xPrev = x; yPrev = y;
      s[i] = (int16_t)constrain((int32_t)y, -32768, 32767);
    }
    pkt[0] = seq & 0xFF; pkt[1] = seq >> 8; pkt[2] = pkt[3] = 0; seq++;
    udpMic.beginPacket(phoneIp, PORT_MIC);
    udpMic.write(pkt, sizeof pkt);
    udpMic.endPacket();
  }
}

// ================================================================== setup / loop
void setup() {
  Serial.begin(115200);
  pinMode(PIN_LED, OUTPUT);
  Serial2.begin(115200, SERIAL_8N1, PIN_UNO_RX, PIN_UNO_TX);
  for (int i = 0; i < N; i++) target[i] = filt[i] = NEUTRAL[i];

  if (strlen(STA_SSID)) {
    WiFi.mode(WIFI_STA);
    WiFi.begin(STA_SSID, STA_PASS);
    Serial.print("Joining "); Serial.println(STA_SSID);
    for (int i = 0; i < 40 && WiFi.status() != WL_CONNECTED; i++) delay(250);
  }
  if (WiFi.status() != WL_CONNECTED) {
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASS, 6);
  }
  WiFi.setSleep(false);                    // no power save: lowest latency
  Serial.print("Robot head at "); Serial.println(WiFi.getMode() == WIFI_MODE_AP ? WiFi.softAPIP() : WiFi.localIP());

  udpCtrl.begin(PORT_CTRL);
  udpCmd.begin(PORT_CMD);
  udpSpk.begin(PORT_SPK);
  udpMic.begin(PORT_MIC + 100);            // local port for sending only
  udpBeacon.begin(PORT_BEACON + 100);

  i2sAmp.setPins(PIN_AMP_BCLK, PIN_AMP_LRC, PIN_AMP_DIN);
  if (!i2sAmp.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO))
    Serial.println("Speaker I2S failed");
  i2sMic.setPins(PIN_MIC_SCK, PIN_MIC_WS, -1, PIN_MIC_SD);
  if (!i2sMic.begin(I2S_MODE_STD, RATE, I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_MONO, I2S_STD_SLOT_LEFT))
    Serial.println("Microphone I2S failed");

  xTaskCreatePinnedToCore(speakerTask, "spk", 4096, nullptr, 5, nullptr, 0);
  xTaskCreatePinnedToCore(micTask, "mic", 4096, nullptr, 4, nullptr, 0);

  delay(1500);                             // the Uno finishes booting
  Serial2.print("<P>\n");
}

void loop() {
  static uint32_t nextTick = millis(), nextTel = 0, nextBeacon = 0, nextPing = 0;
  readControl();
  readCommands();
  readUno();
  uint32_t now = millis();

  if ((int32_t)(now - nextTick) >= 0) {
    servoTick();
    nextTick += TICK_MS;
    if ((int32_t)(now - nextTick) > (int32_t)TICK_MS) nextTick = now + TICK_MS;  // no catch-up
  }
  if (now - pktWindowStart >= 1000) {
    pktRate = pktCount * 1000.0f / (now - pktWindowStart);
    pktCount = 0; pktWindowStart = now;
  }
  if ((int32_t)(now - nextTel) >= 0)    { sendTelemetry(); nextTel = now + 250; }
  // <P> makes the Uno print ~600 bytes (blocks its loop ~50 ms): ask only while the head is idle
  bool idle = !lastPktMs || now - lastPktMs > 2000;
  if (idle && (int32_t)(now - nextPing) >= 0) { Serial2.print("<P>\n"); nextPing = now + 10000; }
  if ((int32_t)(now - nextBeacon) >= 0) {
    IPAddress me = WiFi.getMode() == WIFI_MODE_AP ? WiFi.softAPIP() : WiFi.localIP();
    IPAddress bc = WiFi.getMode() == WIFI_MODE_AP ? IPAddress(192, 168, 4, 255) : WiFi.broadcastIP();
    char msg[40];
    int n = snprintf(msg, sizeof msg, "ROBOTHEAD %s", me.toString().c_str());
    udpBeacon.beginPacket(bc, PORT_BEACON);
    udpBeacon.write((const uint8_t *)msg, n);
    udpBeacon.endPacket();
    nextBeacon = now + 1000;
  }
  if (havePhone && now - lastPhoneMs > 3000) { havePhone = false; micOn = false; }
  digitalWrite(PIN_LED, havePhone ? HIGH : LOW);
  delay(1);
}

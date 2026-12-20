/*
 * face_servos_full_bridge.ino - Arduino Uno + PCA9685 (0x40, 50 Hz)
 * Works with facial_digital_twin.m (or bridge.py) at 115200 baud, newline line ending.
 *
 * FW2 (FaceDigitalTwin v4): fast streaming frame, one per 20 ms from Simulink
 *   <A,d0,...,d9>    all 10 channels, deg from center in TENTHS (e.g. -125 = -12.5 deg)
 *
 * Commands:
 *   <G>              move/stop ALL channels to calibrated origin/center pulse
 *   <M,ch,deg>       move positional channel to deg from center
 *   <R,ch,spd>       set continuous channel speed (-100..100, 0=stop)
 *   <C,ch,us>        set center/stop pulse (700..2300 us) and move/hold there
 *   <L,ch,lo,hi>     set min/max pulse limits for a channel (500..2500 us)
 *   <I,ch,0|1>       invert direction
 *   <V,step>         max pulse change per 20 ms tick (1..200, default 100)
 *   <T,on,deg,ms>    sweep: on=1/0, deg=0..60, ms=500..60000
 *   <X,name>         expression: neutral happy sad angry surprised
 *   <B>              blink
 *   <O,ch>           release channel (no pulse, servo goes limp)
 *   <W>              save calibration + last positions to EEPROM
 *   <D>              reset calibration + last positions to defaults (not saved until <W>)
 *   <P>              print calibration & mode
 *
 * Quick Right Eyebrow (CH0) keys outside <...>:
 *   1                timed pulse UP
 *   0                timed pulse DOWN
 */
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <EEPROM.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>

#define NUM              10
#define US_PER_DEG       11.1f
#define MAGIC            0xFAC6
#define BROW_PULSE_MS    120
#define BROW_PULSE_SPD   25
#define TICK_MS          20      // one servo frame at 50 Hz
#define OSC_HZ           27000000.0f
#define SAVE_IDLE_MS     5000    // save positions only after 5 s of no new target

Adafruit_PWMServoDriver pwm(0x40);

enum {
  R_BROW,     // CH0: Right Eyebrow (positional)
  L_BROW,     // CH1: Left Eyebrow (positional)
  JAW,        // CH2: Jaw (positional)
  EYE_PAN,    // CH3: Eye Pan
  EYE_TILT,   // CH4: Eye Tilt
  R_LID,      // CH5: Right Eyelid
  L_LID,      // CH6: Left Eyelid
  MOUTH,      // CH7: Mouth corner / lip
  NECK_PAN,   // CH8: Neck Pan (positional)
  NECK_TILT   // CH9: Neck Tilt (positional)
};

const char* const NAMES[NUM] = {
  "R_Eyebrow", "L_Eyebrow", "Jaw", "Eye_Pan", "Eye_Tilt",
  "R_Eyelid", "L_Eyelid", "Mouth_corner", "Neck_Pan", "Neck_Tilt"
};

// 1 = positional (<M,ch,deg>), 0 = continuous (<R,ch,spd>)
// If channels 3..7 move a little and STOP on <M,ch,10>, change their 0s to 1s
// and set CFG.HOLD_CH = [] in facial_digital_twin.m
const uint8_t IS_POSITIONAL[NUM] = {
  1, 1, 1, 0, 0, 0, 0, 0, 1, 1
};

struct Cfg {
  int16_t center;   // Origin/center pulse (us) for positional; stop pulse (us) for continuous
  int16_t lo;
  int16_t hi;
  int8_t  inv;
};

Cfg           cfg[NUM];
int16_t       lastUs[NUM];
float         curUs[NUM];
int           tgtUs[NUM];
bool          released[NUM];
int           stepUs = 100;       // speed limit, us per tick (100 = 450 deg/s)

// Response speed per channel (rad/s): higher = faster, lower = softer
//                              Rbr Lbr Jaw Pan Tlt RLd LLd Lip NPan NTlt
// The PC already smooths the motion; this only removes the 0.1 deg steps.
const uint8_t RESPONSE[NUM] = {  90, 90, 80, 100, 100, 110, 110, 80, 60,  60 };
float         velUs[NUM];         // us per second
float         decay[NUM];         // exp(-w * dt), computed once
int16_t       lastTicks[NUM];     // last value written to the PCA9685
float         ticksPerUs;

bool          posDirty      = false;
unsigned long lastPosChange = 0;
unsigned long lastRx        = 0;   // EEPROM is not written while frames stream in

unsigned long browStopAt    = 0;
bool          browMoving    = false;

char          buf[96];
uint8_t       len = 0;
bool          rx  = false;

unsigned long lastTick = 0;
unsigned long blinkEnd = 0;
int           blinkSaved[2];
bool          blinking = false;

// ---------- sweep ----------
bool          sweepOn     = false;
int           sweepDeg    = 20;
unsigned long sweepPeriod = 5000;
unsigned long lastSweep   = 0;
bool          sweepRight  = false;

// ---------- config & EEPROM ----------
void defaults() {
  for (uint8_t i = 0; i < NUM; i++) {
    cfg[i].center = 1500;
    cfg[i].lo     = 800;
    cfg[i].hi     = 2200;
    cfg[i].inv    = 0;
    lastUs[i]     = 1500;
  }
}

void loadCfg() {
  uint16_t m;
  EEPROM.get(0, m);
  if (m == MAGIC) {
    EEPROM.get(2, cfg);
    EEPROM.get(2 + sizeof(cfg), lastUs);
  } else {
    defaults();
  }
}

void saveLastPosOnly() {
  EEPROM.put(2 + sizeof(cfg), lastUs);
  posDirty = false;
}

void saveCfg() {
  uint16_t m = MAGIC;
  EEPROM.put(0, m);
  EEPROM.put(2, cfg);
  EEPROM.put(2 + sizeof(cfg), lastUs);
  posDirty = false;
}

void markPosDirty() {
  bool changed = false;
  for (uint8_t i = 0; i < NUM; i++) {
    if (lastUs[i] != tgtUs[i]) {
      lastUs[i] = tgtUs[i];
      changed = true;
    }
  }
  if (changed) {            // repeated identical frames do not count
    posDirty = true;
    lastPosChange = millis();
  }
}

// ---------- motion ----------
int degToUs(uint8_t ch, int deg) {
  int us = cfg[ch].center + (cfg[ch].inv ? -1 : 1) * (int)(deg * US_PER_DEG);
  return constrain(us, cfg[ch].lo, cfg[ch].hi);
}

int speedToUs(uint8_t ch, int spd) {
  spd = constrain(spd, -100, 100);
  int dir = cfg[ch].inv ? -1 : 1;
  int deltaUs = (int)((spd / 100.0f) * 300.0f) * dir;
  return constrain(cfg[ch].center + deltaUs, cfg[ch].lo, cfg[ch].hi);
}

void writeCh(uint8_t ch) {
  int16_t t = released[ch] ? 4096 : (int16_t)(curUs[ch] * ticksPerUs + 0.5f);
  if (t == lastTicks[ch]) return;          // no I2C traffic if nothing changed
  lastTicks[ch] = t;
  pwm.setPWM(ch, 0, t);
}

void initSmoothing() {
  for (uint8_t i = 0; i < NUM; i++) decay[i] = exp(-(float)RESPONSE[i] * TICK_MS / 1000.0f);
}

void moveTo(uint8_t ch, int deg) {
  tgtUs[ch] = degToUs(ch, deg);
  released[ch] = false;
  markPosDirty();
}

void spinCh(uint8_t ch, int spd) {
  tgtUs[ch] = speedToUs(ch, spd);
  released[ch] = false;
  markPosDirty();
}

// Move all positional channels back to origin (0 deg from center) and stop continuous channels
void goOrigin() {
  sweepOn = false;
  browMoving = false;
  for (uint8_t i = 0; i < NUM; i++) {
    tgtUs[i] = cfg[i].center;
    released[i] = false;
  }
  markPosDirty();
}

void pulseRightBrow(int dirSign) {
  if (IS_POSITIONAL[R_BROW]) {
    moveTo(R_BROW, dirSign > 0 ? 15 : -15);
  } else {
    spinCh(R_BROW, dirSign * BROW_PULSE_SPD);
    browStopAt = millis() + BROW_PULSE_MS;
    browMoving = true;
  }
}

// Critically damped follower: each servo speeds up and slows down gradually,
// never overshoots a fixed target, and keeps moving between incoming frames.
void stepChannel(uint8_t i) {
  const float dt = TICK_MS / 1000.0f;
  float w    = RESPONSE[i];
  float y    = curUs[i] - tgtUs[i];
  float temp = (velUs[i] + w * y) * dt;
  float next = tgtUs[i] + (y + temp) * decay[i];
  velUs[i]   = (velUs[i] - w * temp) * decay[i];

  float move = next - curUs[i];
  if (fabs(move) > stepUs) {               // speed limit
    move     = move > 0 ? stepUs : -stepUs;
    velUs[i] = move / dt;
  }
  curUs[i] += move;

  if (fabs(curUs[i] - tgtUs[i]) < 0.5f && fabs(velUs[i]) < 10.0f) {
    curUs[i] = tgtUs[i];
    velUs[i] = 0;
  }
}

void updateMotion() {
  unsigned long now = millis();
  if (now - lastTick < TICK_MS) return;
  lastTick += TICK_MS;                             // steady 50 Hz, no drift
  if (now - lastTick >= TICK_MS) lastTick = now;   // resync after a long stall

  if (blinking && (long)(now - blinkEnd) >= 0) {
    blinking = false;
    tgtUs[R_LID] = blinkSaved[0];
    tgtUs[L_LID] = blinkSaved[1];
  }

  for (uint8_t i = 0; i < NUM; i++) {
    if (released[i]) { velUs[i] = 0; continue; }
    stepChannel(i);
    writeCh(i);
  }
}

void updateSweep() {
  if (!sweepOn) return;
  if (millis() - lastSweep < sweepPeriod) return;
  lastSweep = millis();
  sweepRight = !sweepRight;
  int d = sweepRight ? sweepDeg : -sweepDeg;
  for (uint8_t i = 0; i < NUM; i++) {
    if (IS_POSITIONAL[i]) moveTo(i, d);
    else spinCh(i, sweepRight ? 35 : -35);
  }
}

// ---------- expressions ----------
//                        Rbrow Lbrow jaw pan tilt Rlid Llid mouth npan ntilt
const int8_t EXP_NEUTRAL[NUM]   = {  0,   0,  0,  0,  0,   0,   0,   0,   0,   0 };
const int8_t EXP_HAPPY[NUM]     = { 10,  10, 15,  0,  0,   0,   0,  25,   0,   0 };
const int8_t EXP_SAD[NUM]       = {-15, -15, -5,  0, -5, -10, -10, -25,   0,  -5 };
const int8_t EXP_ANGRY[NUM]     = {-25, -25,  5,  0,  0, -10, -10, -10,   0,   0 };
const int8_t EXP_SURPRISED[NUM] = { 30,  30, 35,  0,  0,  30,  30,   0,   0,   5 };

void applyExp(const int8_t *e) {
  for (uint8_t i = 0; i < NUM; i++) {
    if (IS_POSITIONAL[i]) moveTo(i, e[i]);
  }
}

void blink() {
  if (blinking) return;
  blinkSaved[0] = tgtUs[R_LID];
  blinkSaved[1] = tgtUs[L_LID];
  tgtUs[R_LID] = degToUs(R_LID, -40);
  tgtUs[L_LID] = degToUs(L_LID, -40);
  blinking = true;
  blinkEnd = millis() + 180;
}

// ---------- serial ----------
void printCfg() {
  Serial.print(F("FW2 step=")); Serial.println(stepUs);
  for (uint8_t i = 0; i < NUM; i++) {
    Serial.print(F("ch")); Serial.print(i); Serial.print(' ');
    Serial.print(NAMES[i]);
    Serial.print(F(" mode=")); Serial.print(IS_POSITIONAL[i] ? F("POS") : F("CONT"));
    Serial.print(F(" center=")); Serial.print(cfg[i].center);
    Serial.print(F(" lo=")); Serial.print(cfg[i].lo);
    Serial.print(F(" hi=")); Serial.print(cfg[i].hi);
    Serial.print(F(" inv=")); Serial.println(cfg[i].inv);
  }
}

void handle(char *s) {
  char *tok[12];
  uint8_t n = 0;
  for (char *p = strtok(s, ","); p && n < 12; p = strtok(NULL, ",")) tok[n++] = p;
  if (n == 0) return;
  char cmd = tok[0][0];

  switch (cmd) {
    case 'G': goOrigin(); Serial.println(F("ORIGIN")); return;
    case 'W': saveCfg(); Serial.println(F("SAVED")); return;
    case 'P': printCfg(); return;
    case 'B': blink(); return;
    case 'D': defaults(); goOrigin(); return;
    case 'V': if (n > 1) stepUs = constrain(atoi(tok[1]), 1, 200); return;
    case 'A':                                  // full frame, tenths of a degree
      if (n != 1 + NUM) return;                // damaged frame: ignore it whole
      for (uint8_t i = 0; i < NUM; i++) {
        long d10 = atol(tok[i + 1]);
        int us = cfg[i].center + (cfg[i].inv ? -1 : 1) * (int)(d10 * US_PER_DEG / 10.0f);
        tgtUs[i] = constrain(us, cfg[i].lo, cfg[i].hi);
        released[i] = false;
      }
      markPosDirty();
      return;
    case 'T':
      if (n > 1) sweepOn = atoi(tok[1]);
      if (n > 2) sweepDeg = constrain(atoi(tok[2]), 0, 60);
      if (n > 3) sweepPeriod = constrain(atol(tok[3]), 500, 60000);
      lastSweep = millis();
      if (!sweepOn) goOrigin();
      return;
    case 'X':
      if (n < 2) return;
      if      (!strcmp(tok[1], "neutral"))   applyExp(EXP_NEUTRAL);
      else if (!strcmp(tok[1], "happy"))     applyExp(EXP_HAPPY);
      else if (!strcmp(tok[1], "sad"))       applyExp(EXP_SAD);
      else if (!strcmp(tok[1], "angry"))     applyExp(EXP_ANGRY);
      else if (!strcmp(tok[1], "surprised")) applyExp(EXP_SURPRISED);
      return;
  }

  if (n < 2) return;
  int ch = atoi(tok[1]);
  if (ch < 0 || ch >= NUM) return;

  switch (cmd) {
    case 'M': if (n > 2) moveTo(ch, atoi(tok[2])); break;
    case 'R': if (n > 2) spinCh(ch, atoi(tok[2])); break;
    case 'C':
      if (n > 2) {
        cfg[ch].center = constrain(atoi(tok[2]), 700, 2300);
        tgtUs[ch] = cfg[ch].center;
        released[ch] = false;
        markPosDirty();
      }
      break;
    case 'L':
      if (n > 3) {
        cfg[ch].lo = constrain(atoi(tok[2]), 500, 2500);
        cfg[ch].hi = constrain(atoi(tok[3]), 500, 2500);
      }
      break;
    case 'I': if (n > 2) cfg[ch].inv = atoi(tok[2]) ? 1 : 0; break;
    case 'O': released[ch] = true; writeCh(ch); break;
  }
}

void setup() {
  Serial.begin(115200);
  pwm.begin();
  Wire.setClock(400000);          // faster I2C, so fewer serial bytes are lost
  pwm.setOscillatorFrequency(27000000);
  pwm.setPWMFreq(50);
  ticksPerUs = OSC_HZ / (1000000.0f * (pwm.readPrescale() + 1));
  initSmoothing();
  loadCfg();

  // Staggered startup so 10 servos don't cause a power dip
  for (uint8_t i = 0; i < NUM; i++) {
    int16_t startUs = constrain(lastUs[i], cfg[i].lo, cfg[i].hi);
    curUs[i] = tgtUs[i] = startUs;
    released[i] = false;
    velUs[i] = 0;
    lastTicks[i] = -1;
    writeCh(i);
    delay(80);
  }

  Serial.println(F("READY FW2 - send <G> for origin or <P> for config"));
  lastSweep = lastTick = millis();
}

void loop() {
  while (Serial.available()) {
    char c = Serial.read();
    lastRx = millis();
    if (c == '<') {
      rx = true;
      len = 0;
    } else if (c == '>' && rx) {
      buf[len] = '\0';
      rx = false;
      handle(buf);
    } else if (rx) {
      if (len < sizeof(buf) - 1) buf[len++] = c;
      else rx = false;
    } else {
      if (c == '1') {
        pulseRightBrow(1);
      } else if (c == '0') {
        pulseRightBrow(-1);
      }
    }
  }

  if (browMoving && (long)(millis() - browStopAt) >= 0) {
    browMoving = false;
    tgtUs[R_BROW] = cfg[R_BROW].center;
    released[R_BROW] = false;
    markPosDirty();
  }

  updateMotion();
  updateSweep();

  if (posDirty && (millis() - lastPosChange >= SAVE_IDLE_MS) && (millis() - lastRx >= 2000)) {
    saveLastPosOnly();
  }
}
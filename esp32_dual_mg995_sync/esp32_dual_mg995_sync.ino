/*
 * Dual MG995 servo controller for an RVM (reverse vending machine) rack-and-pinion apparatus.
 *
 * Board   : ESP32 (DevKit v1 / WROOM-32)
 * Library : "ESP32Servo" by Kevin Harrington / John K. Bennett (Library Manager)
 * Serial  : 115200 baud, newline-terminated commands
 *
 * Flow:
 *   1. SYNC  - matches both servos to a common baseline (neutral trim + backlash
 *              take-up in CONT mode, or a common home angle in POS mode).
 *   2. CW / CCW - selects direction.
 *   3. START - both servos rotate together, ramped, and keep going.
 *   4. STOP  - both servos ramp down and hold.
 *
 * Type HELP in the serial monitor for the full command list.
 *
 * POWER (read this, it is the usual cause of "one servo lags"):
 *   - MG995 stalls at ~2.5 A each. Feed both from an external 5-6 V / >=5 A supply.
 *   - NEVER power them from the ESP32 5V/VIN pin.
 *   - Tie the supply ground to the ESP32 GND (common ground) or the signal is undefined.
 *   - Put 1000 uF across the servo rail, close to the servos.
 */

#include <ESP32Servo.h>
#include <Preferences.h>

// ---------------------------------------------------------------- pin map
static const int PIN_SERVO_A = 18;   // left rack pinion  (signal, orange)
static const int PIN_SERVO_B = 19;   // right rack pinion (signal, orange)

// ------------------------------------------------------------ pulse limits
static const int   PULSE_MIN_US   = 500;    // MG995 safe lower bound
static const int   PULSE_MAX_US   = 2500;   // MG995 safe upper bound
static const int   SERVO_HZ       = 50;     // MG995 is a 50 Hz analog servo

// CONT mode: how far from neutral a 100 % speed command pushes the pulse.
static const int   CONT_SPAN_US   = 400;    // 1500 +/- 400 us -> 1100..1900 us

// POS mode: software travel envelope, in degrees of servo shaft.
static const float POS_MIN_DEG    = 5.0f;
static const float POS_MAX_DEG    = 175.0f;
static const float POS_HOME_DEG   = 90.0f;
static const float POS_MAX_DPS    = 60.0f;  // deg/s at 100 % speed

// Ramp: how fast the speed command may change. Soft-starts both motors together
// and keeps the 3D-printed racks from being shock-loaded.
static const float RAMP_PCT_PER_S = 200.0f; // 0 -> 100 % in 0.5 s

// Backlash take-up during SYNC (CONT mode only): a slow nudge in the selected
// direction so both pinions sit against the same tooth flank before the run.
static const float SYNC_NUDGE_PCT = 18.0f;
static const uint32_t SYNC_NUDGE_MS = 350;
static const uint32_t SYNC_SETTLE_MS = 600;

// ------------------------------------------------------------------ state
enum DriveMode : uint8_t { MODE_CONT = 0, MODE_POS = 1 };
enum Dir       : int8_t  { DIR_CCW = -1, DIR_CW = 1 };
enum RunState  : uint8_t { ST_IDLE, ST_SYNCING, ST_READY, ST_RUNNING, ST_STOPPING, ST_LIMIT };

struct ServoCfg {
  int   neutralUs;   // CONT: the pulse at which this servo is truly stationary
  float gain;        // speed multiplier, trims motor-to-motor speed mismatch
  float offsetDeg;   // POS: mechanical zero correction
  bool  invert;      // true if this servo is mounted mirrored to the other
};

struct ServoCh {
  Servo    drv;
  int      pin    = 0;
  char     name   = '?';
  ServoCfg cfg    = { 1500, 1.00f, 0.0f, false };
  int      lastUs = 0;          // last pulse written, used to skip redundant writes
  float    posDeg = POS_HOME_DEG;
};

ServoCh chA;   // configured in setup()
ServoCh chB;

Preferences prefs;

DriveMode mode        = MODE_CONT;
RunState  state       = ST_IDLE;
Dir       dir         = DIR_CW;
float     speedTarget = 60.0f;   // requested speed, 0..100 %
float     speedNow    = 0.0f;    // ramped speed actually applied
bool      synced      = false;
bool      attached    = false;
float     travelDeg   = POS_HOME_DEG;   // POS mode: shared commanded travel angle

uint32_t  lastTickMs  = 0;
uint32_t  phaseMs     = 0;       // timer for the SYNC state machine
uint8_t   syncPhase   = 0;

String    rxLine;

// ------------------------------------------------------------- low level IO
static int clampUs(int us) {
  if (us < PULSE_MIN_US) return PULSE_MIN_US;
  if (us > PULSE_MAX_US) return PULSE_MAX_US;
  return us;
}

static void writeUs(ServoCh &ch, int us) {
  us = clampUs(us);
  if (us != ch.lastUs) {
    ch.drv.writeMicroseconds(us);
    ch.lastUs = us;
  }
}

// CONT mode: signed speed (-100..100) -> pulse around this channel's neutral.
static void driveContinuous(ServoCh &ch, float signedPct) {
  float pct = signedPct * ch.cfg.gain;
  if (ch.cfg.invert) pct = -pct;
  if (pct >  100.0f) pct =  100.0f;
  if (pct < -100.0f) pct = -100.0f;
  writeUs(ch, ch.cfg.neutralUs + (int)lroundf(pct * CONT_SPAN_US / 100.0f));
}

// POS mode: commanded travel angle -> per-channel shaft angle -> pulse.
static void drivePositional(ServoCh &ch, float travelDeg) {
  float a = ch.cfg.invert ? (180.0f - travelDeg) : travelDeg;
  a += ch.cfg.offsetDeg;
  if (a < 0.0f)   a = 0.0f;
  if (a > 180.0f) a = 180.0f;
  ch.posDeg = a;
  // Map 0..180 deg onto the servo's pulse window.
  int us = PULSE_MIN_US + (int)lroundf(a * (PULSE_MAX_US - PULSE_MIN_US) / 180.0f);
  writeUs(ch, us);
}

static void holdBoth() {
  if (mode == MODE_CONT) {
    driveContinuous(chA, 0.0f);
    driveContinuous(chB, 0.0f);
  } else {
    drivePositional(chA, travelDeg);
    drivePositional(chB, travelDeg);
  }
}

static void attachServos() {
  if (attached) return;
  chA.drv.setPeriodHertz(SERVO_HZ);
  chB.drv.setPeriodHertz(SERVO_HZ);
  chA.drv.attach(chA.pin, PULSE_MIN_US, PULSE_MAX_US);
  chB.drv.attach(chB.pin, PULSE_MIN_US, PULSE_MAX_US);
  chA.lastUs = chB.lastUs = 0;
  attached = true;
}

static void detachServos() {
  if (!attached) return;
  chA.drv.detach();
  chB.drv.detach();
  attached = false;
}

// ------------------------------------------------------------- persistence
static void cfgSave() {
  prefs.begin("rvm", false);
  prefs.putInt  ("aN", chA.cfg.neutralUs);
  prefs.putFloat("aG", chA.cfg.gain);
  prefs.putFloat("aO", chA.cfg.offsetDeg);
  prefs.putBool ("aI", chA.cfg.invert);
  prefs.putInt  ("bN", chB.cfg.neutralUs);
  prefs.putFloat("bG", chB.cfg.gain);
  prefs.putFloat("bO", chB.cfg.offsetDeg);
  prefs.putBool ("bI", chB.cfg.invert);
  prefs.putUChar("md", (uint8_t)mode);
  prefs.putFloat("sp", speedTarget);
  prefs.end();
  Serial.println(F("[cfg] saved to flash"));
}

static void cfgLoad() {
  prefs.begin("rvm", true);
  chA.cfg.neutralUs = prefs.getInt  ("aN", chA.cfg.neutralUs);
  chA.cfg.gain      = prefs.getFloat("aG", chA.cfg.gain);
  chA.cfg.offsetDeg = prefs.getFloat("aO", chA.cfg.offsetDeg);
  chA.cfg.invert    = prefs.getBool ("aI", chA.cfg.invert);
  chB.cfg.neutralUs = prefs.getInt  ("bN", chB.cfg.neutralUs);
  chB.cfg.gain      = prefs.getFloat("bG", chB.cfg.gain);
  chB.cfg.offsetDeg = prefs.getFloat("bO", chB.cfg.offsetDeg);
  chB.cfg.invert    = prefs.getBool ("bI", chB.cfg.invert);
  mode              = (DriveMode)prefs.getUChar("md", (uint8_t)mode);
  speedTarget       = prefs.getFloat("sp", speedTarget);
  prefs.end();
}

// ------------------------------------------------------------------ report
static void printStatus() {
  const char *st[] = { "IDLE", "SYNCING", "READY", "RUNNING", "STOPPING", "LIMIT" };
  Serial.println(F("---------------- status ----------------"));
  Serial.printf ("mode      : %s\n", mode == MODE_CONT ? "CONT (360 deg servos)" : "POS (stock 180 deg servos)");
  Serial.printf ("state     : %s%s\n", st[state], synced ? "" : "  (not synced - run SYNC)");
  Serial.printf ("direction : %s\n", dir == DIR_CW ? "CW" : "CCW");
  Serial.printf ("speed     : target %.0f %%  now %.0f %%\n", speedTarget, speedNow);
  Serial.printf ("servo A   : pin %d  neutral %d us  gain %.3f  offset %.1f deg  invert %d  last %d us\n",
                 chA.pin, chA.cfg.neutralUs, chA.cfg.gain, chA.cfg.offsetDeg, chA.cfg.invert, chA.lastUs);
  Serial.printf ("servo B   : pin %d  neutral %d us  gain %.3f  offset %.1f deg  invert %d  last %d us\n",
                 chB.pin, chB.cfg.neutralUs, chB.cfg.gain, chB.cfg.offsetDeg, chB.cfg.invert, chB.lastUs);
  if (mode == MODE_POS)
    Serial.printf ("travel    : %.1f deg  (limits %.0f .. %.0f)\n", travelDeg, POS_MIN_DEG, POS_MAX_DEG);
  Serial.println(F("----------------------------------------"));
}

static void printHelp() {
  Serial.println(F(
    "\ncommands (case-insensitive, one per line)\n"
    "  SYNC             align both servos and arm the drive\n"
    "  START            rotate both servos in the selected direction\n"
    "  STOP             ramp both servos down and hold\n"
    "  CW / CCW         set direction (takes effect on the next START)\n"
    "  SPEED <0-100>    set speed in percent\n"
    "  MODE CONT|POS    360-degree continuous servos, or stock 180-degree servos\n"
    "  TRIM A|B <us>    CONT: nudge this servo's stop point, e.g. TRIM A -8\n"
    "  GAIN A|B <f>     speed multiplier for this servo, e.g. GAIN B 0.96\n"
    "  OFS  A|B <deg>   POS: mechanical zero correction\n"
    "  INV  A|B 0|1     mirror this servo (racks facing each other)\n"
    "  HOME             POS: drive both back to the home angle\n"
    "  SAVE / LOAD      store / restore calibration in flash\n"
    "  RESET            factory defaults (not saved until SAVE)\n"
    "  RELEASE          detach signal, servos go limp\n"
    "  X                emergency stop\n"
    "  STATUS / HELP\n"));
}

// -------------------------------------------------------------- sync logic
static void beginSync() {
  attachServos();
  speedNow = 0.0f;
  synced   = false;
  state    = ST_SYNCING;
  syncPhase = 0;
  phaseMs  = millis();
  Serial.println(F("[sync] starting..."));
}

// Non-blocking sync state machine, ticked from loop().
static void serviceSync(uint32_t now) {
  if (mode == MODE_CONT) {
    switch (syncPhase) {
      case 0:  // both at their calibrated stop point - they must not creep
        driveContinuous(chA, 0.0f);
        driveContinuous(chB, 0.0f);
        Serial.println(F("[sync] phase 1: holding neutral. If a servo creeps, TRIM it +/- a few us, then SYNC again."));
        syncPhase = 1;
        phaseMs = now;
        break;

      case 1:
        if (now - phaseMs >= SYNC_SETTLE_MS) {
          Serial.println(F("[sync] phase 2: taking up gear backlash in the run direction."));
          syncPhase = 2;
          phaseMs = now;
        }
        break;

      case 2:  // nudge both the same way so the pinions load the same tooth flank
        driveContinuous(chA, SYNC_NUDGE_PCT * (float)dir);
        driveContinuous(chB, SYNC_NUDGE_PCT * (float)dir);
        if (now - phaseMs >= SYNC_NUDGE_MS) {
          driveContinuous(chA, 0.0f);
          driveContinuous(chB, 0.0f);
          syncPhase = 3;
          phaseMs = now;
        }
        break;

      case 3:
        if (now - phaseMs >= SYNC_SETTLE_MS) {
          synced = true;
          state  = ST_READY;
          Serial.println(F("[sync] done - both servos synchronised. Send START."));
        }
        break;
    }
    return;
  }

  // POS mode: walk the shared travel angle to home so both pinions land together.
  float dt = (now - lastTickMs) / 1000.0f;
  float step = POS_MAX_DPS * 0.5f * dt;
  if (fabsf(travelDeg - POS_HOME_DEG) <= step) {
    travelDeg = POS_HOME_DEG;
    drivePositional(chA, travelDeg);
    drivePositional(chB, travelDeg);
    if (now - phaseMs >= SYNC_SETTLE_MS) {
      synced = true;
      state  = ST_READY;
      Serial.println(F("[sync] done - both servos at home. Send START."));
    }
  } else {
    travelDeg += (travelDeg < POS_HOME_DEG) ? step : -step;
    drivePositional(chA, travelDeg);
    drivePositional(chB, travelDeg);
    phaseMs = now;
  }
}

// -------------------------------------------------------------- motion tick
static void serviceMotion(uint32_t now, float dt) {
  // Ramp the applied speed toward the goal for this state.
  float goal = (state == ST_RUNNING) ? speedTarget : 0.0f;
  float maxStep = RAMP_PCT_PER_S * dt;
  if (speedNow < goal) speedNow = min(goal, speedNow + maxStep);
  else if (speedNow > goal) speedNow = max(goal, speedNow - maxStep);

  if (state == ST_STOPPING && speedNow <= 0.01f) {
    speedNow = 0.0f;
    state = ST_READY;
    Serial.println(F("[run] stopped"));
  }

  if (mode == MODE_CONT) {
    float cmd = speedNow * (float)dir;
    driveContinuous(chA, cmd);
    driveContinuous(chB, cmd);
    return;
  }

  // POS mode: integrate the travel angle, both servos follow the same value.
  if (speedNow > 0.0f) {
    travelDeg += (POS_MAX_DPS * speedNow / 100.0f) * (float)dir * dt;
    if (travelDeg >= POS_MAX_DEG) { travelDeg = POS_MAX_DEG; }
    if (travelDeg <= POS_MIN_DEG) { travelDeg = POS_MIN_DEG; }
    if ((travelDeg >= POS_MAX_DEG && dir == DIR_CW) ||
        (travelDeg <= POS_MIN_DEG && dir == DIR_CCW)) {
      if (state == ST_RUNNING) {
        state = ST_LIMIT;
        speedNow = 0.0f;
        Serial.printf("[run] travel limit reached at %.1f deg - reverse with %s then START\n",
                      travelDeg, dir == DIR_CW ? "CCW" : "CW");
      }
    }
  }
  drivePositional(chA, travelDeg);
  drivePositional(chB, travelDeg);
}

// ------------------------------------------------------------ command layer
static ServoCh *chanByName(const String &s) {
  if (s == "A") return &chA;
  if (s == "B") return &chB;
  Serial.println(F("[err] channel must be A or B"));
  return nullptr;
}

static void emergencyStop(const char *why) {
  state    = ST_READY;
  speedNow = 0.0f;
  if (mode == MODE_CONT) { driveContinuous(chA, 0.0f); driveContinuous(chB, 0.0f); }
  else                   { drivePositional(chA, travelDeg); drivePositional(chB, travelDeg); }
  Serial.printf("[stop] %s\n", why);
}

static void handleCommand(String line) {
  line.trim();
  if (!line.length()) return;

  // Split into up to three whitespace-separated tokens.
  String up = line; up.toUpperCase();
  String t[3]; int n = 0;
  int i = 0;
  while (i < (int)up.length() && n < 3) {
    while (i < (int)up.length() && up[i] == ' ') i++;
    int s = i;
    while (i < (int)up.length() && up[i] != ' ') i++;
    if (i > s) t[n++] = up.substring(s, i);
  }
  const String &cmd = t[0];

  if (cmd == "HELP" || cmd == "?")      { printHelp();   return; }
  if (cmd == "STATUS")                  { printStatus(); return; }
  if (cmd == "X" || cmd == "ESTOP")     { emergencyStop("emergency stop"); return; }

  if (cmd == "SYNC")  { beginSync(); return; }

  if (cmd == "START") {
    if (!synced) { Serial.println(F("[err] not synchronised - run SYNC first")); return; }
    if (state == ST_SYNCING) { Serial.println(F("[err] sync in progress")); return; }
    if (mode == MODE_POS && state == ST_LIMIT) {
      bool atMax = travelDeg >= POS_MAX_DEG - 0.01f;
      if ((atMax && dir == DIR_CW) || (!atMax && dir == DIR_CCW)) {
        Serial.println(F("[err] already at that end stop - change direction first"));
        return;
      }
    }
    attachServos();
    state = ST_RUNNING;
    Serial.printf("[run] rotating %s at %.0f %%\n", dir == DIR_CW ? "CW" : "CCW", speedTarget);
    return;
  }

  if (cmd == "STOP") {
    if (state == ST_RUNNING) { state = ST_STOPPING; Serial.println(F("[run] stopping...")); }
    else                     { emergencyStop("already idle - holding"); }
    return;
  }

  if (cmd == "CW" || cmd == "CCW") {
    Dir d = (cmd == "CW") ? DIR_CW : DIR_CCW;
    if (state == ST_RUNNING) {
      // Never flip direction under load: coast down first.
      dir = d;
      state = ST_STOPPING;
      Serial.printf("[dir] %s - stopping first, send START to run that way\n", cmd.c_str());
    } else {
      dir = d;
      if (state == ST_LIMIT) state = ST_READY;
      Serial.printf("[dir] %s\n", cmd.c_str());
    }
    return;
  }

  if (cmd == "SPEED") {
    if (n < 2) { Serial.println(F("[err] SPEED <0-100>")); return; }
    float v = t[1].toFloat();
    if (v < 0.0f)   v = 0.0f;
    if (v > 100.0f) v = 100.0f;
    speedTarget = v;
    Serial.printf("[set] speed %.0f %%\n", speedTarget);
    return;
  }

  if (cmd == "MODE") {
    if (n < 2) { Serial.println(F("[err] MODE CONT|POS")); return; }
    if      (t[1] == "CONT") mode = MODE_CONT;
    else if (t[1] == "POS")  mode = MODE_POS;
    else { Serial.println(F("[err] MODE CONT|POS")); return; }
    synced = false;
    state  = ST_IDLE;
    speedNow = 0.0f;
    Serial.printf("[set] mode %s - run SYNC again\n", t[1].c_str());
    return;
  }

  if (cmd == "TRIM") {
    if (n < 3) { Serial.println(F("[err] TRIM A|B <us>  e.g. TRIM A -8")); return; }
    ServoCh *c = chanByName(t[1]); if (!c) return;
    c->cfg.neutralUs = clampUs(c->cfg.neutralUs + t[2].toInt());
    Serial.printf("[set] servo %c neutral %d us\n", c->name, c->cfg.neutralUs);
    if (state != ST_RUNNING && mode == MODE_CONT) driveContinuous(*c, 0.0f);
    return;
  }

  if (cmd == "GAIN") {
    if (n < 3) { Serial.println(F("[err] GAIN A|B <factor>  e.g. GAIN B 0.96")); return; }
    ServoCh *c = chanByName(t[1]); if (!c) return;
    float g = t[2].toFloat();
    if (g < 0.1f || g > 2.0f) { Serial.println(F("[err] gain must be 0.1..2.0")); return; }
    c->cfg.gain = g;
    Serial.printf("[set] servo %c gain %.3f\n", c->name, c->cfg.gain);
    return;
  }

  if (cmd == "OFS") {
    if (n < 3) { Serial.println(F("[err] OFS A|B <deg>")); return; }
    ServoCh *c = chanByName(t[1]); if (!c) return;
    c->cfg.offsetDeg = t[2].toFloat();
    Serial.printf("[set] servo %c offset %.1f deg\n", c->name, c->cfg.offsetDeg);
    if (state != ST_RUNNING && mode == MODE_POS) drivePositional(*c, travelDeg);
    return;
  }

  if (cmd == "INV") {
    if (n < 3) { Serial.println(F("[err] INV A|B 0|1")); return; }
    ServoCh *c = chanByName(t[1]); if (!c) return;
    c->cfg.invert = (t[2].toInt() != 0);
    Serial.printf("[set] servo %c invert %d\n", c->name, c->cfg.invert);
    return;
  }

  if (cmd == "HOME") {
    if (mode != MODE_POS) { Serial.println(F("[err] HOME only applies in POS mode")); return; }
    beginSync();
    return;
  }

  if (cmd == "SAVE")  { cfgSave(); return; }
  if (cmd == "LOAD")  { cfgLoad(); Serial.println(F("[cfg] loaded")); printStatus(); return; }

  if (cmd == "RESET") {
    chA.cfg = { 1500, 1.00f, 0.0f, false };
    chB.cfg = { 1500, 1.00f, 0.0f, true  };
    speedTarget = 60.0f;
    synced = false;
    state  = ST_IDLE;
    Serial.println(F("[cfg] defaults restored (SAVE to keep them)"));
    return;
  }

  if (cmd == "RELEASE") {
    state = ST_IDLE;
    speedNow = 0.0f;
    synced = false;
    detachServos();
    Serial.println(F("[io] servos released - run SYNC to re-arm"));
    return;
  }

  Serial.printf("[err] unknown command '%s' - type HELP\n", cmd.c_str());
}

static void serviceSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\r') continue;
    if (c == '\n') { handleCommand(rxLine); rxLine = ""; }
    else if (rxLine.length() < 64) rxLine += c;
  }
}

// -------------------------------------------------------------------- main
void setup() {
  Serial.begin(115200);
  delay(200);

  // ESP32Servo needs LEDC timers reserved before the first attach().
  ESP32PWM::allocateTimer(0);
  ESP32PWM::allocateTimer(1);
  ESP32PWM::allocateTimer(2);
  ESP32PWM::allocateTimer(3);

  chA.pin = PIN_SERVO_A;  chA.name = 'A';  chA.cfg.invert = false;
  chB.pin = PIN_SERVO_B;  chB.name = 'B';  chB.cfg.invert = true;   // right rack is mirrored

  cfgLoad();
  attachServos();
  holdBoth();

  lastTickMs = millis();

  Serial.println(F("\nRVM dual MG995 controller ready."));
  Serial.println(F("Servos are held stationary. Run SYNC, then START."));
  printHelp();
  printStatus();
}

void loop() {
  serviceSerial();

  uint32_t now = millis();
  if (now - lastTickMs < 20) return;      // 50 Hz control tick, matches the servo frame
  float dt = (now - lastTickMs) / 1000.0f;

  switch (state) {
    case ST_SYNCING:
      serviceSync(now);
      break;
    case ST_RUNNING:
    case ST_STOPPING:
    case ST_READY:
    case ST_LIMIT:
      serviceMotion(now, dt);
      break;
    case ST_IDLE:
    default:
      break;
  }

  lastTickMs = now;
}

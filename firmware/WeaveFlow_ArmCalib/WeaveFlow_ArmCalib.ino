// ============================================================================
// WeaveFlow_ArmCalib.ino
// Arduino UNO R4 Minima — 4-DOF Acrylic MeArm Calibration & Live Teleop
//
// Libraries required (install via Arduino IDE Library Manager):
//   - Wire.h (built-in)
//   - Adafruit_PWMServoDriver.h ("Adafruit PWM Servo Driver Library")
//
// Safety invariants:
//   1. Boot/Reset leaves CH 0..3 DETACHED via setPWM(ch, 0, 0).
//   2. PCA9685 runs at 50 Hz, 27 MHz osc, 500-2400 us -> 0-180 deg (ESP32 1-to-1).
//   3. Space (leading/moving), 'x' (moving/line), or '!' (anytime) triggers E-STOP.
//   4. Smoothstep interpolation (20 ms ticks) polls E-STOP continuously.
//
// ROLE IN THE WEAVEFLOW MINI-FACTORY:
// This main Arduino sketch turns the UNO R4 Minima into an interactive
// "teach pendant" for WeaveFlow's 4-DOF MeArm:
//   1. Receives live keyboard jogs & calibration commands over USB Serial.
//   2. Drives the PCA9685 safely via `ServoDriver` (smoothstep + E-STOP).
//   3. Stores taught joint limits & 6-station poses (INBOUND, PAINT, DOOR & GLASS,
//      WHEELS, BUFFER, OUTBOUND) in `CalibStore`.
//   4. Lets you dry-run the exact 12-phase (8000 ms) pick-and-place transfer
//      (`TEST <from> <to>`) before exporting `weaveflow_angles.h` to the ESP32.
// ============================================================================

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <ctype.h>
#include <stdlib.h>
#include <string.h>

#include "config.h"
#include "calib_store.h"
#include "servo_driver.h"

// --- Global State ---
static CalibStore  calib;
static ServoDriver driver;

static int      jogStepDeg    = STEP_FINE_DEG;
static char     lineBuf[SERIAL_BUF_SIZE];
static size_t   lineLen       = 0;
static uint32_t lastRxMs      = 0;
static bool     serialWasOpen = false;
static constexpr uint16_t SERIAL_IDLE_FLUSH_MS = 80;

// --- Forward Declarations ---
static void emitState();
static void printBanner();
static void printHelp();
static void triggerEstop(const char* reason);
static bool checkMotionEstop();
static void handleCommand(char* rawLine);

// --- String & Parsing Helpers ---
static void strToUpper(char* s) {
  while (*s) {
    *s = static_cast<char>(toupper(static_cast<unsigned char>(*s)));
    ++s;
  }
}

static bool parseIntStrict(const char* s, int& outVal) {
  if (!s || *s == '\0') return false;
  char* endPtr = nullptr;
  long v = strtol(s, &endPtr, 10);
  if (endPtr == s || *endPtr != '\0') return false;
  outVal = static_cast<int>(v);
  return true;
}

static uint8_t tokenize(char* buf, char* tokens[], uint8_t maxTokens) {
  uint8_t count = 0;
  char* p = buf;
  while (*p && count < maxTokens) {
    while (*p && isspace(static_cast<unsigned char>(*p))) ++p;
    if (!*p) break;
    tokens[count++] = p;
    while (*p && !isspace(static_cast<unsigned char>(*p))) ++p;
    if (*p) {
      *p = '\0';
      ++p;
    }
  }
  return count;
}

// Scales smooth move duration proportionally to the largest
// joint angle change (~55 deg/s) so short moves feel snappy and long moves
// remain gentle on the acrylic linkage.
static uint16_t computeSmoothDuration(int maxDeltaDeg) {
  int d = abs(maxDeltaDeg);
  uint32_t ms = static_cast<uint32_t>(d) * SET_MS_PER_DEG;
  if (ms < SET_MIN_DURATION_MS) ms = SET_MIN_DURATION_MS;
  if (ms > SET_MAX_DURATION_MS) ms = SET_MAX_DURATION_MS;
  return static_cast<uint16_t>(ms);
}

static void drainSerialQuick() {
  uint32_t t0 = millis();
  while (millis() - t0 < 5) {
    while (Serial.available() > 0) {
      (void)Serial.read();
    }
  }
  lineLen = 0;
}

// --- Immediate E-STOP Check (called continuously inside smoothstep & dwell loops) ---
// ZERO-DELAY MOTION ABORT:
// Passed as a callback into `ServoDriver::moveSmooth()` and `dwellWithEstop()`.
// If the operator taps Space, 'x', '!', or ESC during a move, it drains any
// leftover serial bytes and returns true so PWM is cut immediately.
static bool checkMotionEstop() {
  while (Serial.available() > 0) {
    int ch = Serial.read();
    if (ch == ' ' || ch == 'x' || ch == 'X' || ch == '!' || ch == 0x1B) {
      drainSerialQuick();
      return true;
    }
    // Discard non-ESTOP bytes arriving during motion so queued keys don't fire after move
  }
  return false;
}

static void triggerEstop(const char* reason) {
  driver.estopDetachAll();
  lineLen = 0;
  Serial.print(F("[ESTOP] "));
  Serial.print(reason);
  Serial.println(F(" -> ALL CHANNELS DETACHED (PWM=0)."));
  emitState();
}

// --- Machine-Readable Telemetry Line for arm_teleop.py HUD ---
// DIGITAL TWIN / HMI TELEMETRY PATTERN:
// Every state change emits a single structured `@STATE ...` line containing
// armed bitmask, live joint angles, soft limits, and saved station flags.
// This mirrors the same HMI/Digital Twin telemetry concept used in WeaveFlow's
// final ESP32 Web Dashboard (where real servo angles drive the live UI).
static void emitState() {
  Serial.print(F("@STATE armed="));
  Serial.print(driver.armedMask());
  Serial.print(F(" step="));
  Serial.print(jogStepDeg);

  Serial.print(F(" pos="));
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    Serial.print(driver.currentAngleInt(i));
    if (i + 1 < NUM_JOINTS) Serial.print(',');
  }

  Serial.print(F(" min="));
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    Serial.print(calib.gocMin[i]);
    if (i + 1 < NUM_JOINTS) Serial.print(',');
  }

  Serial.print(F(" max="));
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    Serial.print(calib.gocMax[i]);
    if (i + 1 < NUM_JOINTS) Serial.print(',');
  }

  Serial.print(F(" inv="));
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    Serial.print(INVERT[i] ? 1 : 0);
    if (i + 1 < NUM_JOINTS) Serial.print(',');
  }

  Serial.print(F(" kep="));
  Serial.print(calib.KEP_MO);
  Serial.print(',');
  Serial.print(calib.KEP_DONG);

  Serial.print(F(" nghi="));
  Serial.print(calib.NGHI[0]); Serial.print(',');
  Serial.print(calib.NGHI[1]); Serial.print(',');
  Serial.print(calib.NGHI[2]);

  Serial.print(F(" flags=nghi:"));
  Serial.print(calib.nghiSaved ? 1 : 0);
  Serial.print(F(",kmo:"));
  Serial.print(calib.kepMoSaved ? 1 : 0);
  Serial.print(F(",kdong:"));
  Serial.print(calib.kepDongSaved ? 1 : 0);
  Serial.print(F(",tren:"));
  Serial.print(calib.trenMask());
  Serial.print(F(",duoi:"));
  Serial.println(calib.duoiMask());
}

// --- Command Actions ---
static void cmdArmAll() {
  Serial.println(F("[ARM] Engaging CH 0..3 with staggered soft-start..."));
  if (driver.armServos(calib, Serial, checkMotionEstop)) {
    Serial.println(F("[OK] All 4 channels ARMED."));
  }
  emitState();
}

static void cmdArmSingle(int ch, bool hasAngle, int angleDeg) {
  if (ch < 0 || ch >= NUM_JOINTS) {
    Serial.println(F("[ERR] Channel must be 0..3."));
    return;
  }
  if (driver.armChannel(static_cast<uint8_t>(ch), calib, hasAngle, angleDeg, Serial)) {
    Serial.print(F("[OK] CH ")); Serial.print(ch);
    Serial.print(F(" (")); Serial.print(JOINT_NAMES[ch]);
    Serial.print(F(") ARMED at "));
    Serial.print(driver.currentAngleInt(static_cast<uint8_t>(ch)));
    Serial.println(F(" deg."));
  }
  emitState();
}

static void cmdDisarmSingle(int ch) {
  if (ch < 0 || ch >= NUM_JOINTS) {
    Serial.println(F("[ERR] Channel must be 0..3."));
    return;
  }
  driver.disarmChannel(static_cast<uint8_t>(ch));
  Serial.print(F("[OK] CH ")); Serial.print(ch);
  Serial.println(F(" DETACHED (PWM=0)."));
  emitState();
}

static void cmdHome() {
  if (!driver.isChannelArmed(CH_BASE) ||
      !driver.isChannelArmed(CH_SHOULDER) ||
      !driver.isChannelArmed(CH_ELBOW)) {
    Serial.println(F("[ERR] Can ARM du CH 0, 1, 2 (hoac nhan 'g') truoc khi ve NGHI."));
    emitState();
    return;
  }
  if (!calib.nghiSaved) {
    Serial.println(F("[WARN] NGHI chua luu, dang di chuyen ve mac dinh {90, 90, 90}."));
  }
  float target[NUM_JOINTS] = {
    static_cast<float>(calib.NGHI[0]),
    static_cast<float>(calib.NGHI[1]),
    static_cast<float>(calib.NGHI[2]),
    driver.currentAngleFloat(CH_GRIPPER)
  };
  int maxDelta = max(abs(calib.NGHI[0] - driver.currentAngleInt(CH_BASE)),
                 max(abs(calib.NGHI[1] - driver.currentAngleInt(CH_SHOULDER)),
                     abs(calib.NGHI[2] - driver.currentAngleInt(CH_ELBOW))));
  uint16_t dur = computeSmoothDuration(maxDelta);
  Serial.print(F("[MOVE] Smooth -> NGHI (")); Serial.print(dur); Serial.println(F(" ms)..."));
  if (driver.moveSmooth(target, 0x07, dur, calib, checkMotionEstop, Serial)) {
    Serial.println(F("[OK] Da ve tu the NGHI."));
  }
  emitState();
}

static void cmdSetSingle(int ch, int angleDeg) {
  if (ch < 0 || ch >= NUM_JOINTS) {
    Serial.println(F("[ERR] Channel must be 0..3."));
    return;
  }
  uint8_t uCh = static_cast<uint8_t>(ch);
  if (!driver.isChannelArmed(uCh)) {
    Serial.print(F("[ERR] CH ")); Serial.print(ch);
    Serial.println(F(" chua ARM! Chay 'ARM <ch>' hoac 'g' truoc."));
    emitState();
    return;
  }
  int clamped = calib.clampToSoftLimit(uCh, angleDeg);
  if (clamped != angleDeg) {
    Serial.print(F("[WARN] Clamped ")); Serial.print(angleDeg);
    Serial.print(F(" -> ")); Serial.print(clamped);
    Serial.print(F(" (soft limits ")); Serial.print(calib.gocMin[uCh]);
    Serial.print(F("..")); Serial.print(calib.gocMax[uCh]); Serial.println(F(")."));
  }
  float target[NUM_JOINTS];
  for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
    target[i] = driver.currentAngleFloat(i);
  }
  target[uCh] = static_cast<float>(clamped);
  uint16_t dur = computeSmoothDuration(clamped - driver.currentAngleInt(uCh));

  if (driver.moveSmooth(target, static_cast<uint8_t>(1U << uCh), dur, calib, checkMotionEstop, Serial)) {
    Serial.print(F("[OK] CH ")); Serial.print(ch);
    Serial.print(F(" -> ")); Serial.print(driver.currentAngleInt(uCh)); Serial.println(F(" deg."));
  }
  emitState();
}

static void cmdGotoStation(bool isTren, int st) {
  if (st < 0 || st >= NUM_STATIONS) {
    Serial.println(F("[ERR] Station index must be 0..5."));
    return;
  }
  uint8_t uSt = static_cast<uint8_t>(st);
  if (!driver.isChannelArmed(CH_BASE) ||
      !driver.isChannelArmed(CH_SHOULDER) ||
      !driver.isChannelArmed(CH_ELBOW)) {
    Serial.println(F("[ERR] Can ARM du CH 0, 1, 2 (hoac nhan 'g') truoc khi GOTO."));
    emitState();
    return;
  }
  if (isTren && !calib.trenSaved[uSt]) {
    Serial.print(F("[ERR] TREN[")); Serial.print(st);
    Serial.println(F("] chua duoc luu! Chay SAVE TREN <st> truoc."));
    emitState();
    return;
  }
  if (!isTren && !calib.duoiSaved[uSt]) {
    Serial.print(F("[ERR] DUOI[")); Serial.print(st);
    Serial.println(F("] chua duoc luu! Chay SAVE DUOI <st> truoc."));
    emitState();
    return;
  }

  int targetB = calib.DE[uSt];
  int targetS = isTren ? calib.TREN[uSt][0] : calib.DUOI[uSt][0];
  int targetE = isTren ? calib.TREN[uSt][1] : calib.DUOI[uSt][1];

  float target[NUM_JOINTS] = {
    static_cast<float>(targetB),
    static_cast<float>(targetS),
    static_cast<float>(targetE),
    driver.currentAngleFloat(CH_GRIPPER)
  };

  int maxDelta = max(abs(targetB - driver.currentAngleInt(CH_BASE)),
                 max(abs(targetS - driver.currentAngleInt(CH_SHOULDER)),
                     abs(targetE - driver.currentAngleInt(CH_ELBOW))));
  uint16_t dur = computeSmoothDuration(maxDelta);

  Serial.print(F("[MOVE] GOTO "));
  Serial.print(isTren ? F("TREN ") : F("DUOI "));
  Serial.print(STATION_LABELS[uSt]);
  Serial.print(F(" (")); Serial.print(dur); Serial.println(F(" ms)..."));

  if (driver.moveSmooth(target, 0x07, dur, calib, checkMotionEstop, Serial)) {
    Serial.println(F("[OK] GOTO hoan tat."));
  }
  emitState();
}

// 12-Phase 8000 ms WeaveFlow Smoothstep Transfer Dry-Run
// CORE MATERIAL-HANDLING CYCLE (WEAVEFLOW JOB SHOP):
// This function executes the exact 12-phase pick-and-place sequence that the
// final WeaveFlow ESP32 uses to move a car model between any two stations
// (e.g., INBOUND -> PAINT for Car A, or PAINT -> BUFFER when next station is busy):
//   P0-P1: Open claw & move to neutral `NGHI` (clears all fixtures).
//   P2-P3: Rotate & hover over source (`TREN[from]`), then descend straight (`DUOI[from]`).
//   P4-P5: Close claw (`KEP_DONG`) & dwell 200 ms so grip force settles securely.
//   P6-P8: Lift straight up (`TREN[from]`), carry to destination (`TREN[to]`), lower (`DUOI[to]`).
//   P9-P11: Release car (`KEP_MO`), lift clear (`TREN[to]`), and return to `NGHI`.
// Notice `mask` bitmasks: `0x08` moves ONLY Gripper (CH 3), while `0x0F` moves
// all 4 joints synchronously. Total duration is fixed at 8000 ms, which is why
// robot utilization becomes the bottleneck under 2-car overlap (Case 2).
static void cmdTestTransfer(int fromIdx, int toIdx) {
  if (fromIdx < 0 || fromIdx >= NUM_STATIONS || toIdx < 0 || toIdx >= NUM_STATIONS) {
    Serial.println(F("[ERR] Usage: TEST <from 0..5> <to 0..5>"));
    return;
  }
  if (!driver.isAllArmed()) {
    Serial.println(F("[ERR] Can ARM du 4 kenh (nhan 'g') truoc khi chay TEST."));
    emitState();
    return;
  }

  uint8_t from = static_cast<uint8_t>(fromIdx);
  uint8_t to   = static_cast<uint8_t>(toIdx);
  if (!calib.canRunTest(from, to, Serial)) {
    emitState();
    return;
  }

  Serial.print(F("[TEST] Starting 12-phase 8000 ms transfer: "));
  Serial.print(STATION_LABELS[from]);
  Serial.print(F(" -> "));
  Serial.print(STATION_LABELS[to]);
  Serial.println(F(" (Space/x/! to E-STOP anytime)"));

  uint32_t tSeqStart = millis();

  auto runPhaseMove = [&](uint8_t phaseIdx, const char* label,
                          int b, int s, int e, int g, uint8_t mask) -> bool {
    Serial.print(F("  [P")); Serial.print(phaseIdx);
    Serial.print(F(" ")); Serial.print(PHA_MS[phaseIdx]); Serial.print(F("ms] "));
    Serial.println(label);
    float target[NUM_JOINTS] = {
      static_cast<float>(b),
      static_cast<float>(s),
      static_cast<float>(e),
      static_cast<float>(g)
    };
    return driver.moveSmooth(target, mask, PHA_MS[phaseIdx], calib, checkMotionEstop, Serial);
  };

  // Phase 0 (300ms): Open gripper KEP_MO
  if (!runPhaseMove(0, "Open gripper (KEP_MO)",
                    driver.currentAngleInt(CH_BASE),
                    driver.currentAngleInt(CH_SHOULDER),
                    driver.currentAngleInt(CH_ELBOW),
                    calib.KEP_MO, 0x08)) { emitState(); return; }

  // Phase 1 (500ms): Move to NGHI
  if (!runPhaseMove(1, "Move to NGHI",
                    calib.NGHI[0], calib.NGHI[1], calib.NGHI[2],
                    calib.KEP_MO, 0x0F)) { emitState(); return; }

  // Phase 2 (1200ms): Move to TREN[from]
  if (!runPhaseMove(2, "Move to TREN[from]",
                    calib.DE[from], calib.TREN[from][0], calib.TREN[from][1],
                    calib.KEP_MO, 0x0F)) { emitState(); return; }

  // Phase 3 (700ms): Lower to DUOI[from]
  if (!runPhaseMove(3, "Lower to DUOI[from]",
                    calib.DE[from], calib.DUOI[from][0], calib.DUOI[from][1],
                    calib.KEP_MO, 0x0F)) { emitState(); return; }

  // Phase 4 (400ms): Close gripper KEP_DONG
  if (!runPhaseMove(4, "Close gripper (KEP_DONG)",
                    calib.DE[from], calib.DUOI[from][0], calib.DUOI[from][1],
                    calib.KEP_DONG, 0x08)) { emitState(); return; }

  // Phase 5 (200ms): Dwell / grip settle
  Serial.print(F("  [P5 ")); Serial.print(PHA_MS[5]); Serial.println(F("ms] Dwell / grip settle"));
  if (!driver.dwellWithEstop(PHA_MS[5], checkMotionEstop, Serial)) { emitState(); return; }

  // Phase 6 (700ms): Lift to TREN[from]
  if (!runPhaseMove(6, "Lift to TREN[from]",
                    calib.DE[from], calib.TREN[from][0], calib.TREN[from][1],
                    calib.KEP_DONG, 0x0F)) { emitState(); return; }

  // Phase 7 (1500ms): Travel to TREN[to]
  if (!runPhaseMove(7, "Travel to TREN[to]",
                    calib.DE[to], calib.TREN[to][0], calib.TREN[to][1],
                    calib.KEP_DONG, 0x0F)) { emitState(); return; }

  // Phase 8 (800ms): Lower to DUOI[to]
  if (!runPhaseMove(8, "Lower to DUOI[to]",
                    calib.DE[to], calib.DUOI[to][0], calib.DUOI[to][1],
                    calib.KEP_DONG, 0x0F)) { emitState(); return; }

  // Phase 9 (300ms): Open gripper KEP_MO
  if (!runPhaseMove(9, "Open gripper (KEP_MO)",
                    calib.DE[to], calib.DUOI[to][0], calib.DUOI[to][1],
                    calib.KEP_MO, 0x08)) { emitState(); return; }

  // Phase 10 (700ms): Lift to TREN[to]
  if (!runPhaseMove(10, "Lift to TREN[to]",
                    calib.DE[to], calib.TREN[to][0], calib.TREN[to][1],
                    calib.KEP_MO, 0x0F)) { emitState(); return; }

  // Phase 11 (700ms): Return to NGHI
  if (!runPhaseMove(11, "Return to NGHI",
                    calib.NGHI[0], calib.NGHI[1], calib.NGHI[2],
                    calib.KEP_MO, 0x0F)) { emitState(); return; }

  uint32_t elapsed = millis() - tSeqStart;
  Serial.print(F("[OK] 12-phase transfer completed in "));
  Serial.print(elapsed);
  Serial.println(F(" ms."));
  emitState();
}

static void cmdExport() {
  Serial.println();
  Serial.print(F("Current Pose: B=")); Serial.print(driver.currentAngleInt(CH_BASE));
  Serial.print(F(" S="));             Serial.print(driver.currentAngleInt(CH_SHOULDER));
  Serial.print(F(" E="));             Serial.print(driver.currentAngleInt(CH_ELBOW));
  Serial.print(F(" G="));             Serial.print(driver.currentAngleInt(CH_GRIPPER));
  Serial.print(F(" | ArmedMask=0x"));  Serial.print(driver.armedMask(), HEX);
  Serial.print(F(" | Step="));         Serial.print(jogStepDeg);
  Serial.println(F(" deg"));
  Serial.println();
  calib.printWeaveFlowConfig(Serial);
  emitState();
}

// --- Command Parser ---
// ZERO-COLLISION COMMAND PROTOCOL:
// Because commands are parsed line-by-line (case-insensitive), a single-letter
// line like `s` jogs the Shoulder down, while a multi-word line like `SET 0 90`
// or `SAVE TREN 1` is never misread as individual jog keys (`s`, `e`, `a`).
static void handleCommand(char* rawLine) {
  char* tok[8];
  uint8_t n = tokenize(rawLine, tok, 8);
  if (n == 0) return;

  strToUpper(tok[0]);

  // 1) Single-character live keys (works identically via Serial Monitor + Enter and arm_teleop.py)
  if (n == 1 && tok[0][1] == '\0') {
    switch (tok[0][0]) {
      case 'A':
        if (driver.jogChannel(CH_BASE, -1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'D':
        if (driver.jogChannel(CH_BASE, +1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'W':
        if (driver.jogChannel(CH_SHOULDER, +1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'S':
        if (driver.jogChannel(CH_SHOULDER, -1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'R':
        if (driver.jogChannel(CH_ELBOW, +1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'F':
        if (driver.jogChannel(CH_ELBOW, -1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'Q':
        if (driver.jogChannel(CH_GRIPPER, +1, jogStepDeg, calib, Serial)) emitState();
        return;
      case 'E':
        if (driver.jogChannel(CH_GRIPPER, -1, jogStepDeg, calib, Serial)) emitState();
        return;
      case '1':
        jogStepDeg = STEP_FINE_DEG;
        Serial.println(F("[STEP] 1 deg (fine)"));
        emitState();
        return;
      case '2':
        jogStepDeg = STEP_MEDIUM_DEG;
        Serial.println(F("[STEP] 3 deg (medium)"));
        emitState();
        return;
      case '3':
        jogStepDeg = STEP_COARSE_DEG;
        Serial.println(F("[STEP] 5 deg (coarse)"));
        emitState();
        return;
      case 'X':
        triggerEstop("Key 'x'");
        return;
      case 'G':
        cmdArmAll();
        return;
      case 'H':
        cmdHome();
        return;
      case 'P':
        cmdExport();
        return;
      case '?':
        printHelp();
        return;
      default:
        break;
    }
  }

  // 2) Multi-word / Line commands (case-insensitive)
  if (strcmp(tok[0], "ESTOP") == 0 || strcmp(tok[0], "STOP") == 0) {
    triggerEstop("ESTOP command");
    return;
  }

  if (strcmp(tok[0], "ARM") == 0) {
    if (n == 1) {
      cmdArmAll();
    } else if (n == 2) {
      int ch = 0;
      if (!parseIntStrict(tok[1], ch)) { Serial.println(F("[ERR] Usage: ARM [<ch> [angle]]")); return; }
      cmdArmSingle(ch, false, 0);
    } else if (n == 3) {
      int ch = 0, ang = 0;
      if (!parseIntStrict(tok[1], ch) || !parseIntStrict(tok[2], ang)) {
        Serial.println(F("[ERR] Usage: ARM <ch 0..3> <angle>")); return;
      }
      cmdArmSingle(ch, true, ang);
    } else {
      Serial.println(F("[ERR] Usage: ARM [<ch 0..3> [angle]]"));
    }
    return;
  }

  if (strcmp(tok[0], "DISARM") == 0) {
    if (n == 1) {
      triggerEstop("DISARM all");
    } else if (n == 2) {
      int ch = 0;
      if (!parseIntStrict(tok[1], ch)) { Serial.println(F("[ERR] Usage: DISARM [<ch 0..3>]")); return; }
      cmdDisarmSingle(ch);
    } else {
      Serial.println(F("[ERR] Usage: DISARM [<ch 0..3>]"));
    }
    return;
  }

  if (strcmp(tok[0], "HOME") == 0) {
    cmdHome();
    return;
  }

  if (strcmp(tok[0], "SET") == 0) {
    int ch = 0, ang = 0;
    if (n != 3 || !parseIntStrict(tok[1], ch) || !parseIntStrict(tok[2], ang)) {
      Serial.println(F("[ERR] Usage: SET <ch 0..3> <angle>"));
      return;
    }
    cmdSetSingle(ch, ang);
    return;
  }

  if (strcmp(tok[0], "LIMIT") == 0) {
    int ch = 0, mn = 0, mx = 0;
    if (n != 4 || !parseIntStrict(tok[1], ch) || !parseIntStrict(tok[2], mn) || !parseIntStrict(tok[3], mx)) {
      Serial.println(F("[ERR] Usage: LIMIT <ch 0..3> <min> <max>"));
      return;
    }
    if (ch < 0 || ch >= NUM_JOINTS) {
      Serial.println(F("[ERR] Channel must be 0..3."));
      return;
    }
    if (!calib.setLimit(static_cast<uint8_t>(ch), mn, mx)) {
      Serial.print(F("[ERR] Invalid limits. Require "));
      Serial.print(HARD_MIN_DEG); Serial.print(F(" <= min <= max <= "));
      Serial.println(HARD_MAX_DEG);
      return;
    }
    driver.enforceLimitsAfterUpdate(static_cast<uint8_t>(ch), calib);
    Serial.print(F("[OK] LIMIT CH ")); Serial.print(ch);
    Serial.print(F(" = [")); Serial.print(mn); Serial.print(F("..")); Serial.print(mx);
    Serial.println(F("]"));
    emitState();
    return;
  }

  if (strcmp(tok[0], "NUDGE") == 0) {
    int ch = 0, delta = 0;
    if (n != 3 || !parseIntStrict(tok[1], ch) || !parseIntStrict(tok[2], delta)) {
      Serial.println(F("[ERR] Usage: NUDGE <ch 0..3> <delta -2..+2>"));
      return;
    }
    if (driver.nudgeChannel(static_cast<uint8_t>(ch), delta, calib, Serial)) {
      Serial.print(F("[OK] NUDGE CH ")); Serial.print(ch);
      Serial.print(F(" -> ")); Serial.print(driver.currentAngleInt(static_cast<uint8_t>(ch)));
      Serial.println(F(" deg."));
    }
    emitState();
    return;
  }

  if (strcmp(tok[0], "MARK") == 0) {
    if (n != 3) {
      Serial.println(F("[ERR] Usage: MARK MIN <ch 0..3> | MARK MAX <ch 0..3>"));
      return;
    }
    strToUpper(tok[1]);
    int ch = 0;
    if (!parseIntStrict(tok[2], ch) || ch < 0 || ch >= NUM_JOINTS) {
      Serial.println(F("[ERR] Channel must be 0..3."));
      return;
    }
    uint8_t uCh = static_cast<uint8_t>(ch);
    int cur = driver.currentAngleInt(uCh);
    bool ok = false;
    if (strcmp(tok[1], "MIN") == 0) {
      ok = calib.markMin(uCh, cur);
    } else if (strcmp(tok[1], "MAX") == 0) {
      ok = calib.markMax(uCh, cur);
    } else {
      Serial.println(F("[ERR] Usage: MARK MIN <ch> | MARK MAX <ch>"));
      return;
    }
    if (!ok) {
      Serial.println(F("[ERR] Khong the chot gioi han (min phai <= max va trong [5..175])."));
      return;
    }
    Serial.print(F("[OK] Marked ")); Serial.print(tok[1]);
    Serial.print(F(" CH ")); Serial.print(ch);
    Serial.print(F(" = ")); Serial.print(cur);
    Serial.print(F(" -> [")); Serial.print(calib.gocMin[uCh]);
    Serial.print(F("..")); Serial.print(calib.gocMax[uCh]);
    Serial.println(F("]"));
    emitState();
    return;
  }

  if (strcmp(tok[0], "SAVE") == 0) {
    if (n < 2) {
      Serial.println(F("[ERR] Usage: SAVE NGHI | SAVE KEP_MO | SAVE KEP_DONG | SAVE TREN <0..5> | SAVE DUOI <0..5>"));
      return;
    }
    strToUpper(tok[1]);
    if (strcmp(tok[1], "NGHI") == 0 && n == 2) {
      calib.saveNghi(driver.currentAngleInt(CH_BASE),
                     driver.currentAngleInt(CH_SHOULDER),
                     driver.currentAngleInt(CH_ELBOW));
      Serial.print(F("[OK] Saved NGHI = { "));
      Serial.print(calib.NGHI[0]); Serial.print(F(", "));
      Serial.print(calib.NGHI[1]); Serial.print(F(", "));
      Serial.print(calib.NGHI[2]); Serial.println(F(" }"));
      emitState();
      return;
    }
    if (strcmp(tok[1], "KEP_MO") == 0 && n == 2) {
      calib.saveKepMo(driver.currentAngleInt(CH_GRIPPER));
      Serial.print(F("[OK] Saved KEP_MO = ")); Serial.println(calib.KEP_MO);
      emitState();
      return;
    }
    if (strcmp(tok[1], "KEP_DONG") == 0 && n == 2) {
      calib.saveKepDong(driver.currentAngleInt(CH_GRIPPER));
      Serial.print(F("[OK] Saved KEP_DONG = ")); Serial.println(calib.KEP_DONG);
      emitState();
      return;
    }
    if ((strcmp(tok[1], "TREN") == 0 || strcmp(tok[1], "DUOI") == 0) && n == 3) {
      int st = 0;
      if (!parseIntStrict(tok[2], st) || st < 0 || st >= NUM_STATIONS) {
        Serial.println(F("[ERR] Station index must be 0..5."));
        return;
      }
      bool isTren = (strcmp(tok[1], "TREN") == 0);
      bool mismatch = false;
      int diff = 0;
      int b = driver.currentAngleInt(CH_BASE);
      int s = driver.currentAngleInt(CH_SHOULDER);
      int e = driver.currentAngleInt(CH_ELBOW);

      if (isTren) {
        calib.saveTren(static_cast<uint8_t>(st), b, s, e, &mismatch, &diff);
      } else {
        calib.saveDuoi(static_cast<uint8_t>(st), b, s, e, &mismatch, &diff);
      }
      Serial.print(F("[OK] Saved ")); Serial.print(isTren ? F("TREN ") : F("DUOI "));
      Serial.print(STATION_LABELS[st]);
      Serial.print(F(" -> DE=")); Serial.print(b);
      Serial.print(F(", {S,E}={")); Serial.print(s); Serial.print(','); Serial.print(e);
      Serial.println('}');
      if (mismatch) {
        Serial.print(F("[WARN] Base angle giua TREN va DUOI tram "));
        Serial.print(st); Serial.print(F(" lech ")); Serial.print(diff);
        Serial.println(F(" deg (>3 deg)! Hay kiem tra thang truc."));
      }
      emitState();
      return;
    }
    Serial.println(F("[ERR] Unknown SAVE target."));
    return;
  }

  if (strcmp(tok[0], "GOTO") == 0) {
    if (n == 2) {
      strToUpper(tok[1]);
      if (strcmp(tok[1], "NGHI") == 0) {
        cmdHome();
        return;
      }
    }
    if (n == 3) {
      strToUpper(tok[1]);
      int st = 0;
      if (!parseIntStrict(tok[2], st)) {
        Serial.println(F("[ERR] Usage: GOTO TREN <0..5> | GOTO DUOI <0..5> | GOTO NGHI"));
        return;
      }
      if (strcmp(tok[1], "TREN") == 0) { cmdGotoStation(true, st);  return; }
      if (strcmp(tok[1], "DUOI") == 0) { cmdGotoStation(false, st); return; }
    }
    Serial.println(F("[ERR] Usage: GOTO TREN <0..5> | GOTO DUOI <0..5> | GOTO NGHI"));
    return;
  }

  if (strcmp(tok[0], "TEST") == 0) {
    int from = 0, to = 0;
    if (n != 3 || !parseIntStrict(tok[1], from) || !parseIntStrict(tok[2], to)) {
      Serial.println(F("[ERR] Usage: TEST <from 0..5> <to 0..5>"));
      return;
    }
    cmdTestTransfer(from, to);
    return;
  }

  // --- Profile Sync Commands (PC arm_teleop.py -> UNO R4) ---
  if (strcmp(tok[0], "LOAD") == 0) {
    if (n < 2) {
      Serial.println(F("[ERR] Usage: LOAD LIMIT|KEP|NGHI|TREN|DUOI ..."));
      return;
    }
    strToUpper(tok[1]);
    if (strcmp(tok[1], "LIMIT") == 0 && n == 5) {
      int ch = 0, mn = 0, mx = 0;
      if (parseIntStrict(tok[2], ch) && parseIntStrict(tok[3], mn) && parseIntStrict(tok[4], mx) &&
          ch >= 0 && ch < NUM_JOINTS && calib.setLimit(static_cast<uint8_t>(ch), mn, mx)) {
        driver.enforceLimitsAfterUpdate(static_cast<uint8_t>(ch), calib);
        Serial.print(F("[SYNC] LIMIT CH ")); Serial.print(ch); Serial.println(F(" loaded."));
        emitState();
      } else {
        Serial.println(F("[ERR] Invalid LOAD LIMIT args."));
      }
      return;
    }
    if (strcmp(tok[1], "KEP") == 0 && (n == 4 || n == 6)) {
      int mo = 0, dg = 0, ms = 1, ds = 1;
      bool ok = parseIntStrict(tok[2], mo) && parseIntStrict(tok[3], dg);
      if (n == 6) ok = ok && parseIntStrict(tok[4], ms) && parseIntStrict(tok[5], ds);
      if (ok && calib.loadKep(mo, dg, ms != 0, ds != 0)) {
        Serial.println(F("[SYNC] KEP loaded."));
        emitState();
      } else {
        Serial.println(F("[ERR] Invalid LOAD KEP args."));
      }
      return;
    }
    if (strcmp(tok[1], "NGHI") == 0 && (n == 5 || n == 6)) {
      int b = 0, s = 0, e = 0, sv = 1;
      bool ok = parseIntStrict(tok[2], b) && parseIntStrict(tok[3], s) && parseIntStrict(tok[4], e);
      if (n == 6) ok = ok && parseIntStrict(tok[5], sv);
      if (ok && calib.loadNghi(b, s, e, sv != 0)) {
        Serial.println(F("[SYNC] NGHI loaded."));
        emitState();
      } else {
        Serial.println(F("[ERR] Invalid LOAD NGHI args."));
      }
      return;
    }
    if ((strcmp(tok[1], "TREN") == 0 || strcmp(tok[1], "DUOI") == 0) && (n == 6 || n == 7)) {
      int st = 0, b = 0, s = 0, e = 0, sv = 1;
      bool ok = parseIntStrict(tok[2], st) && parseIntStrict(tok[3], b) &&
                parseIntStrict(tok[4], s)  && parseIntStrict(tok[5], e);
      if (n == 7) ok = ok && parseIntStrict(tok[6], sv);
      bool isTren = (strcmp(tok[1], "TREN") == 0);
      if (ok && st >= 0 && st < NUM_STATIONS &&
          (isTren ? calib.loadTren(static_cast<uint8_t>(st), b, s, e, sv != 0)
                  : calib.loadDuoi(static_cast<uint8_t>(st), b, s, e, sv != 0))) {
        Serial.print(F("[SYNC] ")); Serial.print(isTren ? F("TREN ") : F("DUOI "));
        Serial.print(st); Serial.println(F(" loaded."));
        emitState();
      } else {
        Serial.println(F("[ERR] Invalid LOAD TREN/DUOI args."));
      }
      return;
    }
    Serial.println(F("[ERR] Unknown LOAD subcommand."));
    return;
  }

  if (strcmp(tok[0], "RESET_CALIB") == 0) {
    calib.resetDefaults();
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      driver.enforceLimitsAfterUpdate(ch, calib);
    }
    Serial.println(F("[OK] Reset calibration store to config.h defaults."));
    emitState();
    return;
  }

  if (strcmp(tok[0], "EXPORT") == 0) {
    cmdExport();
    return;
  }

  if (strcmp(tok[0], "DUMP") == 0) {
    calib.printProfileDump(Serial);
    return;
  }

  if (strcmp(tok[0], "STATUS") == 0) {
    emitState();
    return;
  }

  if (strcmp(tok[0], "SCAN") == 0) {
    Serial.println(F("[I2C] Scanning bus (0x08..0x77)..."));
    uint8_t found = 0;
    for (uint8_t addr = 0x08; addr <= 0x77; ++addr) {
      Wire.beginTransmission(addr);
      if (Wire.endTransmission() == 0) {
        Serial.print(F("  - Found device at 0x"));
        if (addr < 16) Serial.print('0');
        Serial.println(addr, HEX);
        ++found;
      }
    }
    if (found == 0) {
      Serial.println(F("  (No I2C devices found! Check VCC=5V, GND, SDA=A4, SCL=A5.)"));
    }
    if (driver.initDetached()) {
      Serial.println(F("[OK] PCA9685 initialized & DETACHED at 0x40."));
    } else {
      Serial.println(F("[WARN] PCA9685 still not responding at 0x40."));
    }
    emitState();
    return;
  }

  if (strcmp(tok[0], "HELP") == 0) {
    printHelp();
    return;
  }

  Serial.print(F("[ERR] Unknown command: "));
  Serial.println(tok[0]);
}

static void printBanner() {
  Serial.println();
  Serial.println(F("============================================================"));
  Serial.println(F(" WeaveFlow — 4-DOF Arm Calibration & Teleop (UNO R4 Minima)"));
  Serial.println(F(" PCA9685: 0x40 | 50 Hz | osc=27MHz | 500-2400 us (0-180 deg)"));
  Serial.println(F("============================================================"));
  if (!driver.isPcaDetected()) {
    Serial.println(F("[WARN] PCA9685 NOT detected at 0x40! Kiem tra day VCC/GND/SDA/SCL (chay 'SCAN')."));
  } else {
    Serial.println(F("[OK] PCA9685 detected at I2C 0x40."));
  }
  Serial.println(F("[SAFETY] Boot complete: ALL CHANNELS DETACHED (PWM=0)."));
  Serial.println(F("         Works with Newline, CR, Both NL & CR, or No line ending (115200 baud)."));
  Serial.println(F("         Type 'HELP' for commands, 'ARM <ch> 90' or 'g' to arm."));
  Serial.println(F("         Send '!' or Space (start of line) / 'x' for INSTANT E-STOP."));
}

static void printHelp() {
  Serial.println(F("--- Live Keys (Serial Monitor or instant in arm_teleop.py) ---"));
  Serial.println(F("  a/d: Base(CH0) | w/s: Shoulder(CH1) | r/f: Elbow(CH2) | q/e: Gripper(CH3)"));
  Serial.println(F("  1/2/3: Step 1/3/5 deg | g: ARM all | h: HOME(NGHI) | p: EXPORT | x/Space/!: E-STOP"));
  Serial.println(F("--- Calibration & Motion Commands ---"));
  Serial.println(F("  ARM [<ch 0..3> [angle]]     DISARM [<ch 0..3>]"));
  Serial.println(F("  SET <ch> <angle>            NUDGE <ch> <-2..+2>"));
  Serial.println(F("  LIMIT <ch> <min> <max>      MARK MIN|MAX <ch>"));
  Serial.println(F("  SAVE NGHI | KEP_MO | KEP_DONG | TREN <0..5> | DUOI <0..5>"));
  Serial.println(F("  GOTO NGHI | TREN <0..5> | DUOI <0..5>"));
  Serial.println(F("  TEST <from 0..5> <to 0..5>  (12-phase 8000ms smoothstep dry-run)"));
  Serial.println(F("  EXPORT | STATUS | DUMP | SCAN | RESET_CALIB | HELP"));
}

// --- Arduino Lifecycle ---
// SAFE BOOTSTRAP:
// Initializes USB Serial and immediately calls `driver.initDetached()` so all
// 4 PCA9685 channels output PWM = 0 before the operator ever turns on the
// external 5V 3A servo power supply.
void setup() {
  Serial.begin(SERIAL_BAUD);
  // Wait briefly for USB CDC on UNO R4 Minima without blocking indefinitely
  uint32_t t0 = millis();
  while (!Serial && (millis() - t0 < 2000)) {
    delay(10);
  }

  driver.initDetached(); // Mandatory: CH 0..3 setPWM(ch, 0, 0) on boot
  serialWasOpen = static_cast<bool>(Serial);
  if (serialWasOpen) {
    printBanner();
    emitState();
  }
}

static void flushBufferedCommand() {
  lineBuf[lineLen] = '\0';
  if (lineLen > 0) {
    handleCommand(lineBuf);
  }
  lineLen = 0;
}

// MAIN EVENT LOOP & PRIORITY E-STOP INTERCEPTION:
// Reads incoming bytes from USB Serial with a strict safety priority order:
//   1. `'!'` anywhere or `' '` at start-of-line -> instant 0-ms E-STOP (never waits for '\n').
//   2. `'\r'` / `'\n'` -> executes the buffered command line (`handleCommand`).
//   3. 80 ms idle timeout -> auto-flushes single keys even if Serial Monitor is
//      set to "No line ending", making the firmware forgiving in lab sessions.
void loop() {
  // UNO R4 Minima native USB CDC does not reset on Serial Monitor open:
  // re-print banner automatically whenever Serial Monitor connects.
  bool serialNow = static_cast<bool>(Serial);
  if (serialNow && !serialWasOpen) {
    delay(150);
    printBanner();
    emitState();
  }
  serialWasOpen = serialNow;

  while (Serial.available() > 0) {
    char c = static_cast<char>(Serial.read());

    // 1) '!' triggers instant E-STOP anywhere (even mid-line or no-newline mode)
    if (c == '!') {
      triggerEstop("Instant '!'");
      continue;
    }

    // 2) Leading Space (empty buffer) triggers instant E-STOP without waiting for '\n'
    if (c == ' ' && lineLen == 0) {
      triggerEstop("Instant Space");
      continue;
    }

    // 3) Accept BOTH '\r' and '\n' as line terminators (handles CR, LF, CRLF)
    if (c == '\r' || c == '\n') {
      flushBufferedCommand();
      continue;
    }

    if (lineLen + 1 < SERIAL_BUF_SIZE) {
      lineBuf[lineLen++] = c;
      lastRxMs = millis();
    } else {
      // Prevent overflow
      lineLen = 0;
      Serial.println(F("[ERR] Line too long, buffer cleared."));
    }
  }

  // 4) Idle flush for Serial Monitor set to "No line ending"
  if (lineLen > 0 && (millis() - lastRxMs >= SERIAL_IDLE_FLUSH_MS)) {
    flushBufferedCommand();
  }
}

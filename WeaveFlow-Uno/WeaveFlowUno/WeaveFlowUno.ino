#include <SPI.h>
#include <Wire.h>
#include <MFRC522.h>

// ============================================================================
// Hardware Configuration (Arduino Uno R3, ATmega328P, 2KB SRAM)
// ============================================================================
static const uint32_t SERIAL_BAUD          = 115200UL;
static const uint8_t  NUM_READERS          = 5;
static const uint8_t  READER_SS_PINS[NUM_READERS] = {2, 3, 4, 5, 6};
static const uint8_t  READER_RST_PIN       = 9;
static const uint8_t  SPI_HW_SS_PIN        = 10;

static const uint8_t  PCA9685_ADDR         = 0x40;
static const uint8_t  PCA9685_MODE1        = 0x00;
static const uint8_t  PCA9685_MODE2        = 0x01;
static const uint8_t  PCA9685_LED0_ON_L    = 0x06;
static const uint8_t  PCA9685_ALL_ON_L     = 0xFA;
static const uint8_t  PCA9685_PRESCALE     = 0xFE;
// 25MHz / (4096 * 50Hz) - 1 = 121.07 -> 121 (~50.03 Hz)
static const uint8_t  PCA9685_PRESCALE_50HZ = 121;

static const uint8_t  NUM_SERVOS           = 4;
// Per-channel pulse bounds (us): CH0 Base, CH1 Shoulder, CH2 Elbow, CH3 Gripper.
// Tune each channel to stay inside verified mechanical stops without stalling.
static const uint16_t SERVO_MIN_US[NUM_SERVOS] = {350, 500, 500, 700};
// Default center pose (us) when enabling (all joints centered at 1500 us).
static const uint16_t SERVO_ARM_US[NUM_SERVOS] = {1500, 1500, 1500, 1500};
static const uint16_t SERVO_MAX_US[NUM_SERVOS] = {2850, 2500, 2500, 2300};
static const uint16_t MOVE_MIN_MS          = 40;
static const uint16_t MOVE_MAX_MS          = 10000;
// Slow ramp speed (~200 us/s) when re-arming from a previously known position.
static const uint16_t ARM_MS_PER_US        = 5;
static const uint16_t ARM_RAMP_MIN_MS      = 1500;
static const uint16_t ARM_RAMP_MAX_MS      = 8000;

static const unsigned long HEARTBEAT_TIMEOUT_MS  = 1800UL;
static const unsigned long TAG_LOSS_DEBOUNCE_MS  = 900UL;
static const unsigned long RFID_POLL_INTERVAL_MS = 25UL;
static const unsigned long RFID_RETRY_INIT_MS    = 500UL;
static const unsigned long SERVO_STEP_MS         = 10UL;

static const uint8_t  LINE_BUF_SIZE        = 64;
static const uint8_t  MAX_UID_LEN          = 10;

// ============================================================================
// RFID Reader State
// ============================================================================
enum ReaderState : uint8_t {
  READER_EMPTY = 0,
  READER_TAG   = 1,
  READER_FAULT = 2
};

struct ReaderInfo {
  ReaderState   state;
  uint8_t       uid[MAX_UID_LEN];
  uint8_t       uidLen;
  unsigned long lastSeenMs;
  unsigned long lastInitAttemptMs;
};

// Shared RST pin 9 is driven explicitly in setup() and kept HIGH thereafter;
// passing UNUSED_PIN prevents MFRC522 internals from floating pin 9 or
// resetting all 5 readers during individual recovery.
static MFRC522 readers[NUM_READERS] = {
  MFRC522(READER_SS_PINS[0], MFRC522::UNUSED_PIN),
  MFRC522(READER_SS_PINS[1], MFRC522::UNUSED_PIN),
  MFRC522(READER_SS_PINS[2], MFRC522::UNUSED_PIN),
  MFRC522(READER_SS_PINS[3], MFRC522::UNUSED_PIN),
  MFRC522(READER_SS_PINS[4], MFRC522::UNUSED_PIN)
};

static ReaderInfo readerInfo[NUM_READERS];
static uint8_t nextReaderIdx = 0;
static unsigned long lastRfidPollMs = 0;

// ============================================================================
// PCA9685 & Servo Motion State (Fail-closed at boot)
// ============================================================================
static bool          pcaOk = false;
static bool          armed = false;
static bool          hasArmed = false;
static bool          moving = false;
static float         curUs[NUM_SERVOS]    = {1500.0f, 1500.0f, 1500.0f, 1500.0f};
static float         startUs[NUM_SERVOS]  = {1500.0f, 1500.0f, 1500.0f, 1500.0f};
static float         targetUs[NUM_SERVOS] = {1500.0f, 1500.0f, 1500.0f, 1500.0f};
static uint16_t      lastTicks[NUM_SERVOS] = {0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF};
static unsigned long moveStartMs     = 0;
static unsigned long moveDurationMs  = 0;
static unsigned long lastServoStepMs = 0;
static unsigned long lastHeartbeatMs = 0;

// ============================================================================
// Serial Command Line Buffer (No dynamic String allocation)
// ============================================================================
static char    lineBuf[LINE_BUF_SIZE];
static uint8_t lineLen = 0;
static bool    lineOverflow = false;

// ============================================================================
// PCA9685 Low-Level Driver (Wire @ 0x40, 50Hz)
// ============================================================================
static bool pcaWriteReg(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

static bool pcaDisableAll() {
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
    lastTicks[ch] = 0xFFFF;
  }
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write(PCA9685_ALL_ON_L);
  Wire.write((uint8_t)0x00); // ON_L
  Wire.write((uint8_t)0x00); // ON_H
  Wire.write((uint8_t)0x00); // OFF_L
  Wire.write((uint8_t)0x10); // OFF_H: FULL_OFF bit
  return Wire.endTransmission() == 0;
}

static bool pcaInit() {
  // Enable Auto-Increment (0x20) and enter SLEEP (0x10) before setting prescale.
  if (!pcaWriteReg(PCA9685_MODE1, 0x30)) {
    pcaOk = false;
    return false;
  }
  // Totem-pole outputs (OUTDRV = 1).
  if (!pcaWriteReg(PCA9685_MODE2, 0x04)) {
    pcaOk = false;
    return false;
  }
  // 50Hz PWM frequency.
  if (!pcaWriteReg(PCA9685_PRESCALE, PCA9685_PRESCALE_50HZ)) {
    pcaOk = false;
    return false;
  }
  // Force all outputs OFF before waking oscillator (fail-closed).
  if (!pcaDisableAll()) {
    pcaOk = false;
    return false;
  }
  // Wake oscillator (AI = 1, SLEEP = 0).
  if (!pcaWriteReg(PCA9685_MODE1, 0x20)) {
    pcaOk = false;
    return false;
  }
  delayMicroseconds(500);
  // Restart with Auto-Increment enabled.
  if (!pcaWriteReg(PCA9685_MODE1, 0xA0)) {
    pcaOk = false;
    return false;
  }
  if (!pcaDisableAll()) {
    pcaOk = false;
    return false;
  }
  pcaOk = true;
  return true;
}

static uint16_t usToTicks(uint16_t us) {
  uint32_t ticks = ((uint32_t)us * 4096UL + 10000UL) / 20000UL;
  if (ticks > 4095UL) {
    ticks = 4095UL;
  }
  return (uint16_t)ticks;
}

static bool pcaSetServoUs(uint8_t ch, uint16_t us) {
  if (ch >= NUM_SERVOS) {
    return false;
  }
  uint16_t ticks = usToTicks(us);
  if (ticks == lastTicks[ch]) {
    return true;
  }
  Wire.beginTransmission(PCA9685_ADDR);
  Wire.write((uint8_t)(PCA9685_LED0_ON_L + (ch << 2)));
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)0x00);
  Wire.write((uint8_t)(ticks & 0xFF));
  Wire.write((uint8_t)((ticks >> 8) & 0x0F));
  if (Wire.endTransmission() != 0) {
    pcaOk = false;
    return false;
  }
  lastTicks[ch] = ticks;
  return true;
}

static void disarmServos() {
  moving = false;
  armed = false;
  if (!pcaDisableAll()) pcaOk = false;
}

// ============================================================================
// Serial Output Helpers
// ============================================================================
static void emitTagLine(uint8_t idx) {
  static const char HEX_DIGITS[] PROGMEM = "0123456789ABCDEF";
  Serial.print(F("TAG "));
  Serial.print(idx);
  Serial.write(' ');
  const ReaderInfo &ri = readerInfo[idx];
  if (ri.state == READER_FAULT) {
    Serial.write('!');
  } else if (ri.state == READER_EMPTY || ri.uidLen == 0) {
    Serial.write('-');
  } else {
    for (uint8_t b = 0; b < ri.uidLen; b++) {
      uint8_t v = ri.uid[b];
      Serial.write(pgm_read_byte(&HEX_DIGITS[(v >> 4) & 0x0F]));
      Serial.write(pgm_read_byte(&HEX_DIGITS[v & 0x0F]));
    }
  }
  Serial.write('\n');
}

static void emitErr(const __FlashStringHelper *reason) {
  Serial.print(F("ERR "));
  Serial.print(reason);
  Serial.write('\n');
}

// ============================================================================
// MFRC522 Initialization & Nonblocking Round-Robin Polling
// ============================================================================
static bool configureReader(uint8_t idx) {
  MFRC522 &r = readers[idx];
  uint8_t ver = r.PCD_ReadRegister(MFRC522::VersionReg);
  if (ver == 0x00 || ver == 0xFF) {
    return false;
  }
  // Register configuration matching MFRC522::PCD_Init() without blocking soft-reset.
  // Timer: 40kHz (TPrescaler=0x0A9), TReload=0x0140 (320 ticks = 8ms) to keep
  // WUPA/HLTA bounded well under one 20ms servo frame while exceeding ISO14443A margins.
  r.PCD_WriteRegister(MFRC522::CommandReg, MFRC522::PCD_Idle);
  r.PCD_WriteRegister(MFRC522::TxModeReg, 0x00);
  r.PCD_WriteRegister(MFRC522::RxModeReg, 0x00);
  r.PCD_WriteRegister(MFRC522::ModWidthReg, 0x26);
  r.PCD_WriteRegister(MFRC522::TModeReg, 0x80);
  r.PCD_WriteRegister(MFRC522::TPrescalerReg, 0xA9);
  r.PCD_WriteRegister(MFRC522::TReloadRegH, 0x01);
  r.PCD_WriteRegister(MFRC522::TReloadRegL, 0x40);
  r.PCD_WriteRegister(MFRC522::TxASKReg, 0x40);
  r.PCD_WriteRegister(MFRC522::ModeReg, 0x3D);
  r.PCD_AntennaOn();

  // Verify bidirectional SPI read/write integrity.
  uint8_t modeCheck = r.PCD_ReadRegister(MFRC522::ModeReg);
  uint8_t txCtrl = r.PCD_ReadRegister(MFRC522::TxControlReg);
  if (modeCheck != 0x3D || (txCtrl & 0x03) != 0x03) {
    return false;
  }
  return true;
}

static void setReaderFault(uint8_t idx, unsigned long now, bool emitOnChange) {
  ReaderInfo &ri = readerInfo[idx];
  ri.lastInitAttemptMs = now;
  if (ri.state != READER_FAULT) {
    ri.state = READER_FAULT;
    ri.uidLen = 0;
    if (emitOnChange) {
      emitTagLine(idx);
    }
  }
}

static void pollReader(uint8_t idx, unsigned long now, bool emitOnChange) {
  MFRC522 &r = readers[idx];
  ReaderInfo &ri = readerInfo[idx];

  if (ri.state == READER_FAULT) {
    if ((unsigned long)(now - ri.lastInitAttemptMs) < RFID_RETRY_INIT_MS) {
      return;
    }
    ri.lastInitAttemptMs = now;
    if (!configureReader(idx)) {
      return;
    }
    // Reader recovered; fall through to perform immediate tag check.
  } else {
    uint8_t ver = r.PCD_ReadRegister(MFRC522::VersionReg);
    if (ver == 0x00 || ver == 0xFF) {
      ver = r.PCD_ReadRegister(MFRC522::VersionReg);
    }
    if (ver == 0x00 || ver == 0xFF) {
      setReaderFault(idx, now, emitOnChange);
      return;
    }
    uint8_t modeCheck = r.PCD_ReadRegister(MFRC522::ModeReg);
    uint8_t txCtrl = r.PCD_ReadRegister(MFRC522::TxControlReg);
    if (modeCheck != 0x3D || (txCtrl & 0x03) != 0x03) {
      if (!configureReader(idx)) {
        setReaderFault(idx, now, emitOnChange);
        return;
      }
    }
  }

  // Ensure standard 106kbps framing before WUPA.
  r.PCD_WriteRegister(MFRC522::TxModeReg, 0x00);
  r.PCD_WriteRegister(MFRC522::RxModeReg, 0x00);
  r.PCD_WriteRegister(MFRC522::ModWidthReg, 0x26);

  uint8_t atqa[2];
  uint8_t atqaSize = sizeof(atqa);
  MFRC522::StatusCode status = r.PICC_WakeupA(atqa, &atqaSize);

  bool gotTag = false;
  if (status == MFRC522::STATUS_OK || status == MFRC522::STATUS_COLLISION) {
    r.uid.size = 0;
    status = r.PICC_Select(&r.uid, 0);
    if (status == MFRC522::STATUS_OK && r.uid.size > 0 && r.uid.size <= MAX_UID_LEN) {
      gotTag = true;
      r.PICC_HaltA();
    }
    r.PCD_StopCrypto1();
  }

  if (gotTag) {
    ri.lastSeenMs = now;
    bool changed = (ri.state != READER_TAG) ||
                   (ri.uidLen != r.uid.size) ||
                   (memcmp(ri.uid, r.uid.uidByte, r.uid.size) != 0);
    if (changed) {
      ri.state = READER_TAG;
      ri.uidLen = r.uid.size;
      memcpy(ri.uid, r.uid.uidByte, r.uid.size);
      if (emitOnChange) {
        emitTagLine(idx);
      }
    }
  } else {
    if (ri.state == READER_TAG) {
      if ((unsigned long)(now - ri.lastSeenMs) >= TAG_LOSS_DEBOUNCE_MS) {
        ri.state = READER_EMPTY;
        ri.uidLen = 0;
        if (emitOnChange) {
          emitTagLine(idx);
        }
      }
    } else if (ri.state == READER_FAULT) {
      // Recovered from fault and currently empty.
      ri.state = READER_EMPTY;
      ri.uidLen = 0;
      if (emitOnChange) {
        emitTagLine(idx);
      }
    }
  }
}

static void pollNextReader(unsigned long now) {
  if ((unsigned long)(now - lastRfidPollMs) < RFID_POLL_INTERVAL_MS) {
    return;
  }
  lastRfidPollMs = now;
  pollReader(nextReaderIdx, now, true);
  nextReaderIdx++;
  if (nextReaderIdx >= NUM_READERS) {
    nextReaderIdx = 0;
  }
}

// ============================================================================
// Heartbeat Watchdog & Smooth Servo Interpolation
// ============================================================================
static void checkHeartbeat(unsigned long now) {
  if (moving && (unsigned long)(now - lastHeartbeatMs) >= HEARTBEAT_TIMEOUT_MS) {
    // Freeze interpolation and hold current servo positions; do not emit DONE.
    moving = false;
    emitErr(F("heartbeat"));
  }
}

static void updateServos(unsigned long now) {
  if (!armed || !moving) {
    return;
  }
  unsigned long elapsed = (unsigned long)(now - moveStartMs);
  if (elapsed >= moveDurationMs) {
    bool writeOk = true;
    for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
      curUs[ch] = targetUs[ch];
      if (!pcaSetServoUs(ch, (uint16_t)(curUs[ch] + 0.5f))) {
        writeOk = false;
      }
    }
    moving = false;
    if (writeOk) {
      Serial.print(F("DONE\n"));
    } else {
      disarmServos();
      emitErr(F("pca"));
    }
    return;
  }

  if ((unsigned long)(now - lastServoStepMs) < SERVO_STEP_MS) {
    return;
  }
  lastServoStepMs = now;

  // Cubic smoothstep: 3t^2 - 2t^3 (zero velocity at endpoints)
  float t = (float)elapsed / (float)moveDurationMs;
  float s = t * t * (3.0f - 2.0f * t);

  bool writeOk = true;
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
    float pos = startUs[ch] + (targetUs[ch] - startUs[ch]) * s;
    curUs[ch] = pos;
    if (!pcaSetServoUs(ch, (uint16_t)(pos + 0.5f))) {
      writeOk = false;
    }
  }
  if (!writeOk) {
    disarmServos();
    emitErr(F("pca"));
  }
}

// ============================================================================
// ASCII Command Parser & Handlers
// ============================================================================
static bool parseUInt16(const char *s, uint16_t *out) {
  if (s == NULL || *s == '\0') {
    return false;
  }
  uint32_t val = 0;
  while (*s != '\0') {
    if (*s < '0' || *s > '9') {
      return false;
    }
    val = val * 10UL + (uint32_t)(*s - '0');
    if (val > 65535UL) {
      return false;
    }
    s++;
  }
  *out = (uint16_t)val;
  return true;
}

static uint8_t tokenize(char *buf, char *tokens[], uint8_t maxTokens) {
  uint8_t count = 0;
  char *p = buf;
  while (*p != '\0') {
    while (*p == ' ' || *p == '\t') {
      p++;
    }
    if (*p == '\0') {
      break;
    }
    if (count >= maxTokens) {
      return maxTokens + 1;
    }
    tokens[count++] = p;
    while (*p != '\0' && *p != ' ' && *p != '\t') {
      p++;
    }
    if (*p != '\0') {
      *p = '\0';
      p++;
    }
  }
  return count;
}

static void handleLine(char *line) {
  char *tokens[6];
  uint8_t ntok = tokenize(line, tokens, 6);
  if (ntok == 0) {
    return;
  }

  unsigned long now = millis();
  const char *cmd = tokens[0];

  if (strcmp_P(cmd, PSTR("HELLO")) == 0) {
    if (ntok != 1) {
      emitErr(F("args"));
      return;
    }
    lastHeartbeatMs = now;
    Serial.print(F("READY 1\n"));
    return;
  }

  if (strcmp_P(cmd, PSTR("PING")) == 0) {
    if (ntok != 1) {
      emitErr(F("args"));
      return;
    }
    lastHeartbeatMs = now;
    Serial.print(F("PONG\n"));
    return;
  }

  if (strcmp_P(cmd, PSTR("SCAN")) == 0) {
    if (ntok != 1) {
      emitErr(F("args"));
      return;
    }
    lastHeartbeatMs = now;
    for (uint8_t i = 0; i < NUM_READERS; i++) {
      emitTagLine(i);
    }
    return;
  }

  if (strcmp_P(cmd, PSTR("ARM")) == 0) {
    if (ntok != 1) {
      emitErr(F("args"));
      return;
    }
    lastHeartbeatMs = now;
    if (!armed) {
      if (!pcaOk && !pcaInit()) {
        emitErr(F("pca"));
        return;
      }
      if (!hasArmed) {
        // First arm since boot: physical angle is unknown, so engage at SERVO_ARM_US.
        for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
          curUs[ch] = (float)SERVO_ARM_US[ch];
          startUs[ch] = (float)SERVO_ARM_US[ch];
          targetUs[ch] = (float)SERVO_ARM_US[ch];
          lastTicks[ch] = 0xFFFF;
          if (!pcaSetServoUs(ch, SERVO_ARM_US[ch])) {
            disarmServos();
            emitErr(F("pca"));
            return;
          }
        }
        moving = false;
        armed = true;
        hasArmed = true;
        Serial.print(F("DONE\n"));
        return;
      }

      // Re-arming from a previously known position: engage at curUs[] and ramp slowly to SERVO_ARM_US[].
      uint16_t maxDelta = 0;
      for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
        uint16_t curRounded = (uint16_t)(curUs[ch] + 0.5f);
        if (curRounded < SERVO_MIN_US[ch]) curRounded = SERVO_MIN_US[ch];
        if (curRounded > SERVO_MAX_US[ch]) curRounded = SERVO_MAX_US[ch];
        curUs[ch] = (float)curRounded;
        startUs[ch] = (float)curRounded;
        targetUs[ch] = (float)SERVO_ARM_US[ch];
        lastTicks[ch] = 0xFFFF;
        if (!pcaSetServoUs(ch, curRounded)) {
          disarmServos();
          emitErr(F("pca"));
          return;
        }
        uint16_t diff = (curRounded > SERVO_ARM_US[ch])
                            ? (curRounded - SERVO_ARM_US[ch])
                            : (SERVO_ARM_US[ch] - curRounded);
        if (diff > maxDelta) {
          maxDelta = diff;
        }
      }
      armed = true;
      if (maxDelta == 0) {
        moving = false;
        Serial.print(F("DONE\n"));
        return;
      }
      uint32_t rampMs = (uint32_t)maxDelta * (uint32_t)ARM_MS_PER_US;
      if (rampMs < ARM_RAMP_MIN_MS) rampMs = ARM_RAMP_MIN_MS;
      if (rampMs > ARM_RAMP_MAX_MS) rampMs = ARM_RAMP_MAX_MS;
      moveStartMs = now;
      moveDurationMs = (unsigned long)rampMs;
      lastServoStepMs = now;
      moving = true;
      return;
    }
    Serial.print(F("DONE\n"));
    return;
  }

  if (strcmp_P(cmd, PSTR("MOVE")) == 0) {
    if (ntok != 6) {
      emitErr(F("args"));
      return;
    }
    uint16_t args[5];
    for (uint8_t i = 0; i < 5; i++) {
      if (!parseUInt16(tokens[i + 1], &args[i])) {
        emitErr(F("args"));
        return;
      }
    }
    for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
      if (args[ch] < SERVO_MIN_US[ch] || args[ch] > SERVO_MAX_US[ch]) {
        emitErr(F("range"));
        return;
      }
    }
    if (args[4] < MOVE_MIN_MS || args[4] > MOVE_MAX_MS) {
      emitErr(F("range"));
      return;
    }
    lastHeartbeatMs = now;
    if (!armed) {
      emitErr(F("disarmed"));
      return;
    }
    if (moving) {
      emitErr(F("busy"));
      return;
    }
    if (!pcaOk) {
      disarmServos();
      emitErr(F("pca"));
      return;
    }
    for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
      startUs[ch] = curUs[ch];
      targetUs[ch] = (float)args[ch];
    }
    moveStartMs = now;
    moveDurationMs = (unsigned long)args[4];
    lastServoStepMs = now;
    moving = true;
    return;
  }

  if (strcmp_P(cmd, PSTR("STOP")) == 0) {
    if (ntok != 1) {
      emitErr(F("args"));
      return;
    }
    lastHeartbeatMs = now;
    moving = false;
    Serial.print(F("STOPPED\n"));
    return;
  }

  if (strcmp_P(cmd, PSTR("DISARM")) == 0) {
    if (ntok != 1) {
      emitErr(F("args"));
      return;
    }
    lastHeartbeatMs = now;
    armed = moving = false;
    if (!pcaDisableAll()) {
      pcaOk = false;
      emitErr(F("pca-off-unconfirmed"));
      return;
    }
    Serial.print(F("OFF\n"));
    return;
  }

  emitErr(F("unknown"));
}

static void processSerial() {
  while (Serial.available() > 0) {
    int c = Serial.read();
    if (c < 0 || c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (lineOverflow) {
        lineOverflow = false;
        lineLen = 0;
        emitErr(F("overflow"));
      } else {
        lineBuf[lineLen] = '\0';
        lineLen = 0;
        handleLine(lineBuf);
      }
      // Process at most one complete command per pass so servo/watchdog stay responsive.
      break;
    }
    if (lineOverflow) {
      continue;
    }
    if (lineLen < (LINE_BUF_SIZE - 1)) {
      lineBuf[lineLen++] = (char)c;
    } else {
      lineOverflow = true;
    }
  }
}

// ============================================================================
// Setup & Main Loop
// ============================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);

  // Uno hardware SPI SS pin 10 must be OUTPUT HIGH to guarantee SPI master mode.
  pinMode(SPI_HW_SS_PIN, OUTPUT);
  digitalWrite(SPI_HW_SS_PIN, HIGH);

  // Deselect all 5 MFRC522 readers before starting SPI.
  for (uint8_t i = 0; i < NUM_READERS; i++) {
    pinMode(READER_SS_PINS[i], OUTPUT);
    digitalWrite(READER_SS_PINS[i], HIGH);
    readerInfo[i].state = READER_EMPTY;
    readerInfo[i].uidLen = 0;
    readerInfo[i].lastSeenMs = 0;
    readerInfo[i].lastInitAttemptMs = 0;
  }

  // Pulse shared RST pin 9 once, then hold HIGH permanently.
  pinMode(READER_RST_PIN, OUTPUT);
  digitalWrite(READER_RST_PIN, LOW);
  delay(10);
  digitalWrite(READER_RST_PIN, HIGH);
  delay(50);

  SPI.begin();

  // Initialize I2C and PCA9685 fail-closed (PWM off, disarmed).
  Wire.begin();
  Wire.setClock(100000UL);
#if defined(WIRE_HAS_TIMEOUT)
  Wire.setWireTimeout(3000, true);
#endif
  armed = false;
  moving = false;
  pcaInit();

  // Initialize all 5 RFID readers and capture initial tag/fault state silently.
  unsigned long now = millis();
  for (uint8_t i = 0; i < NUM_READERS; i++) {
    if (!configureReader(i)) {
      readerInfo[i].state = READER_FAULT;
      readerInfo[i].uidLen = 0;
      readerInfo[i].lastInitAttemptMs = now;
    } else {
      pollReader(i, now, false);
    }
  }

  lastRfidPollMs = millis();
  lastHeartbeatMs = lastRfidPollMs;

  Serial.print(F("READY 1\n"));
}

void loop() {
  processSerial();

  unsigned long now = millis();
  checkHeartbeat(now);
  updateServos(now);

  pollNextReader(now);

  now = millis();
  checkHeartbeat(now);
  updateServos(now);
}

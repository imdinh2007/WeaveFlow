#include <Servo.h>
#include <SoftwareSerial.h>

// ============================================================================
// Hardware Configuration (Arduino Uno R3, ATmega328P, 2KB SRAM)
//   RFID: RC522 is handled by an external ESP32-S3; Uno receives status
//         lines from ESP32-S3 on D2 via SoftwareSerial.
//   Servos: driven directly by the Servo library on D3/D5/D6/D7. Servo power
//           comes from an external 5V supply with common ground.
// ============================================================================
static const uint32_t SERIAL_BAUD          = 115200UL;
static const uint8_t  NUM_READERS          = 1;

// ESP32-S3 -> Uno one-way UART link:
// ESP32-S3 GPIO17 (TX) -> Uno D2 (SoftwareSerial RX); GND to GND.
static const uint8_t  ESP_RX_PIN           = 2;
static const uint8_t  ESP_TX_PIN           = 4;   // unused; leave unconnected
static const uint32_t ESP_LINK_BAUD        = 9600UL;
static const unsigned long ESP_LINK_TIMEOUT_MS = 1500UL;
static const uint8_t  ESP_LINE_BUF_SIZE    = 40;

// Servo channel order: CH0 Base, CH1 Shoulder, CH2 Elbow, CH3 Gripper.
static const uint8_t  NUM_SERVOS           = 4;
static const uint8_t  SERVO_PINS[NUM_SERVOS] = {3, 5, 6, 7};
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
// RFID Reader State (fed by ESP32-S3 over SoftwareSerial)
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
};

static ReaderInfo readerInfo[NUM_READERS];
static unsigned long lastEspStatusMs = 0;

// ============================================================================
// Servo Motion State (Fail-closed at boot)
// ============================================================================
static bool          servoReady = false;
static bool          armed = false;
static bool          hasArmed = false;
static bool          moving = false;
static float         curUs[NUM_SERVOS]    = {1500.0f, 1500.0f, 1500.0f, 1500.0f};
static float         startUs[NUM_SERVOS]  = {1500.0f, 1500.0f, 1500.0f, 1500.0f};
static float         targetUs[NUM_SERVOS] = {1500.0f, 1500.0f, 1500.0f, 1500.0f};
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
// Direct Servo Driver (Servo library, Timer1)
// ============================================================================
static Servo servos[NUM_SERVOS];
static bool servoAttached[NUM_SERVOS] = {false, false, false, false};

static bool servoAttachCh(uint8_t ch) {
  if (ch >= NUM_SERVOS) {
    return false;
  }
  if (!servoAttached[ch]) {
    servos[ch].attach(SERVO_PINS[ch], SERVO_MIN_US[ch], SERVO_MAX_US[ch]);
    servoAttached[ch] = true;
  }
  return true;
}

static bool servoSetUs(uint8_t ch, uint16_t us) {
  if (ch >= NUM_SERVOS || !servoAttached[ch]) {
    return false;
  }
  servos[ch].writeMicroseconds(us);
  return true;
}

static void disarmServos() {
  moving = false;
  armed = false;
  for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
    if (servoAttached[ch]) {
      servos[ch].detach();
      servoAttached[ch] = false;
    }
  }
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
// ESP32-S3 RFID Link (SoftwareSerial, 9600 8N1, one-way status stream)
//   ESP32 sends "S <UID>" (tag), "S -" (empty), or "S !" (reader fault)
//   every ~200 ms. A missing stream for 1.5 s is treated as a fault.
// ============================================================================
static SoftwareSerial espSerial(ESP_RX_PIN, ESP_TX_PIN);
static char espLineBuf[ESP_LINE_BUF_SIZE];
static uint8_t espLineLen = 0;
static bool espLineOverflow = false;

static int hexNibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static bool parseUidHex(const char *s, uint8_t *uid, uint8_t *uidLen) {
  size_t n = strlen(s);
  // MFRC522 UIDs are 4, 7 or 10 bytes -> 8, 14 or 20 hex characters.
  if (n != 8 && n != 14 && n != 20) {
    return false;
  }
  uint8_t bytes = n / 2;
  if (bytes > MAX_UID_LEN) {
    return false;
  }
  for (uint8_t i = 0; i < bytes; i++) {
    int hi = hexNibble(s[i * 2]);
    int lo = hexNibble(s[i * 2 + 1]);
    if (hi < 0 || lo < 0) {
      return false;
    }
    uid[i] = (uint8_t)((hi << 4) | lo);
  }
  *uidLen = bytes;
  return true;
}

static void handleEspLine(char *line) {
  size_t n = strlen(line);
  while (n > 0 && (line[n - 1] == '\r' || line[n - 1] == '\n')) {
    line[--n] = '\0';
  }
  if (n < 2 || line[0] != 'S' || line[1] != ' ') {
    return;
  }
  const char *payload = line + 2;
  unsigned long now = millis();
  ReaderInfo &ri = readerInfo[0];

  if (strcmp_P(payload, PSTR("-")) == 0) {
    lastEspStatusMs = now;
    if (ri.state != READER_EMPTY) {
      ri.state = READER_EMPTY;
      ri.uidLen = 0;
      emitTagLine(0);
    }
    return;
  }

  if (strcmp_P(payload, PSTR("!")) == 0) {
    lastEspStatusMs = now;
    if (ri.state != READER_FAULT) {
      ri.state = READER_FAULT;
      ri.uidLen = 0;
      emitTagLine(0);
    }
    return;
  }

  uint8_t tmpUid[MAX_UID_LEN];
  uint8_t tmpLen = 0;
  if (!parseUidHex(payload, tmpUid, &tmpLen)) {
    return;
  }

  lastEspStatusMs = now;
  ri.lastSeenMs = now;
  bool changed = (ri.state != READER_TAG) ||
                 (ri.uidLen != tmpLen) ||
                 (memcmp(ri.uid, tmpUid, tmpLen) != 0);
  if (changed) {
    ri.state = READER_TAG;
    ri.uidLen = tmpLen;
    memcpy(ri.uid, tmpUid, tmpLen);
    emitTagLine(0);
  }
}

static void pollEspSerial() {
  while (espSerial.available() > 0) {
    int c = espSerial.read();
    if (c < 0 || c == '\r') {
      continue;
    }
    if (c == '\n') {
      if (espLineOverflow) {
        espLineOverflow = false;
        espLineLen = 0;
      } else {
        espLineBuf[espLineLen] = '\0';
        espLineLen = 0;
        handleEspLine(espLineBuf);
      }
      continue;
    }
    if (espLineOverflow) {
      continue;
    }
    if (espLineLen < (ESP_LINE_BUF_SIZE - 1)) {
      espLineBuf[espLineLen++] = (char)c;
    } else {
      espLineOverflow = true;
    }
  }
}

static void checkEspLink(unsigned long now) {
  ReaderInfo &ri = readerInfo[0];
  if (ri.state != READER_FAULT &&
      (unsigned long)(now - lastEspStatusMs) >= ESP_LINK_TIMEOUT_MS) {
    ri.state = READER_FAULT;
    ri.uidLen = 0;
    emitTagLine(0);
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
      if (!servoSetUs(ch, (uint16_t)(curUs[ch] + 0.5f))) {
        writeOk = false;
      }
    }
    moving = false;
    if (writeOk) {
      Serial.print(F("DONE\n"));
    } else {
      disarmServos();
      emitErr(F("servo"));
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
    if (!servoSetUs(ch, (uint16_t)(pos + 0.5f))) {
      writeOk = false;
    }
  }
  if (!writeOk) {
    disarmServos();
    emitErr(F("servo"));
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
      if (!servoReady) {
        emitErr(F("servo"));
        return;
      }
      if (!hasArmed) {
        // First arm since boot: physical angle is unknown, so engage at SERVO_ARM_US.
        for (uint8_t ch = 0; ch < NUM_SERVOS; ch++) {
          curUs[ch] = (float)SERVO_ARM_US[ch];
          startUs[ch] = (float)SERVO_ARM_US[ch];
          targetUs[ch] = (float)SERVO_ARM_US[ch];
          servoAttachCh(ch);
          if (!servoSetUs(ch, SERVO_ARM_US[ch])) {
            disarmServos();
            emitErr(F("servo"));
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
        servoAttachCh(ch);
        if (!servoSetUs(ch, curRounded)) {
          disarmServos();
          emitErr(F("servo"));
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
    if (!servoReady) {
      disarmServos();
      emitErr(F("servo"));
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
    disarmServos();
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

  // Reader starts as fault until the ESP32-S3 sends a valid status line.
  readerInfo[0].state = READER_FAULT;
  readerInfo[0].uidLen = 0;
  readerInfo[0].lastSeenMs = 0;

  espSerial.begin(ESP_LINK_BAUD);

  // Servos are disarmed at boot: do not attach until ARM is commanded.
  servoReady = true;
  armed = false;
  moving = false;

  lastHeartbeatMs = millis();
  lastEspStatusMs = 0;

  Serial.print(F("READY 1\n"));
}

void loop() {
  processSerial();
  pollEspSerial();

  unsigned long now = millis();
  checkHeartbeat(now);
  updateServos(now);
  checkEspLink(now);

  now = millis();
  checkHeartbeat(now);
  updateServos(now);
  checkEspLink(now);
}

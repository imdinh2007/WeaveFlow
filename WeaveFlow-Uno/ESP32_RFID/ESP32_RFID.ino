/*
  WeaveFlow ESP32-S3 RFID bridge
  ---------------------------------
  Reads one MFRC522 (3.3 V SPI) and sends the current reader state to the
  Arduino Uno over a one-way UART link at 9600 baud.

  ESP32-S3 <-> MFRC522 (3.3 V logic, no level shifting needed):
    GPIO10 -> RC522 SDA/SS (chip select)
    GPIO12 -> RC522 SCK
    GPIO11 -> RC522 MOSI
    GPIO13 -> RC522 MISO
    GPIO9  -> RC522 RST
    3V3    -> RC522 3.3V
    GND    -> RC522 GND
    RC522 IRQ -> leave unconnected

  ESP32-S3 <-> Uno:
    GPIO17 (ESP32 TX) -> Uno D2 (SoftwareSerial RX)
    GND               -> Uno GND
    (ESP32 RX is unused; do not connect Uno TX to ESP32 without level shifting.)

  Link protocol, sent every 200 ms:
    "S <UID>"   tag present, UID is 4/7/10-byte UID as uppercase hex
    "S -"       no tag present
    "S !"       reader fault / not responding

  Serial Monitor: 115200 baud.
*/

#include <SPI.h>
#include <MFRC522.h>

// ---------------- RC522 pins (ESP32-S3) ----------------
static const uint8_t RC522_SS_PIN   = 10;
static const uint8_t RC522_RST_PIN  = 9;
static const uint8_t RC522_SCK_PIN  = 12;
static const uint8_t RC522_MISO_PIN = 13;
static const uint8_t RC522_MOSI_PIN = 11;

// ---------------- Uno link pins (ESP32-S3 UART1) ----------------
static const int8_t  LINK_TX_PIN    = 17;   // ESP32 TX -> Uno D2
static const int8_t  LINK_RX_PIN    = 18;   // unused
static const uint32_t LINK_BAUD     = 9600;

static const uint32_t POLL_INTERVAL_MS   = 25;
static const uint32_t STATUS_INTERVAL_MS = 200;
static const uint32_t TAG_LOSS_MS        = 300;
static const uint32_t RETRY_INIT_MS      = 500;
static const uint8_t  MAX_UID_LEN        = 10;

static MFRC522 rfid(RC522_SS_PIN, RC522_RST_PIN);

static bool     readerOk = false;
static bool     haveTag = false;
static uint8_t  lastUid[MAX_UID_LEN];
static uint8_t  lastUidLen = 0;
static uint32_t lastSeenMs = 0;
static uint32_t lastPollMs = 0;
static uint32_t lastStatusMs = 0;
static uint32_t lastInitAttemptMs = 0;

static bool initReader() {
  rfid.PCD_Init();

  uint8_t ver = rfid.PCD_ReadRegister(MFRC522::VersionReg);
  if (ver == 0x00 || ver == 0xFF) {
    return false;
  }

  // Use a bounded 8 ms timer for WUPA so polling stays responsive.
  rfid.PCD_WriteRegister(MFRC522::TModeReg, 0x80);
  rfid.PCD_WriteRegister(MFRC522::TPrescalerReg, 0xA9);
  rfid.PCD_WriteRegister(MFRC522::TReloadRegH, 0x01);
  rfid.PCD_WriteRegister(MFRC522::TReloadRegL, 0x40);
  rfid.PCD_WriteRegister(MFRC522::TxASKReg, 0x40);
  rfid.PCD_WriteRegister(MFRC522::ModeReg, 0x3D);
  rfid.PCD_AntennaOn();

  uint8_t modeCheck = rfid.PCD_ReadRegister(MFRC522::ModeReg);
  uint8_t txCtrl = rfid.PCD_ReadRegister(MFRC522::TxControlReg);
  if (modeCheck != 0x3D || (txCtrl & 0x03) != 0x03) {
    return false;
  }

  Serial.print(F("[rfid] reader OK, VersionReg=0x"));
  if (ver < 0x10) Serial.print('0');
  Serial.println(ver, HEX);
  return true;
}

static void uidToHex(char *out) {
  static const char HEX_DIGITS[] = "0123456789ABCDEF";
  for (uint8_t i = 0; i < lastUidLen; i++) {
    out[i * 2]     = HEX_DIGITS[(lastUid[i] >> 4) & 0x0F];
    out[i * 2 + 1] = HEX_DIGITS[lastUid[i] & 0x0F];
  }
  out[lastUidLen * 2] = '\0';
}

static void sendStatus() {
  if (!readerOk) {
    Serial1.println(F("S !"));
    return;
  }

  if (!haveTag || lastUidLen == 0) {
    Serial1.println(F("S -"));
    return;
  }

  char hex[2 * MAX_UID_LEN + 1];
  uidToHex(hex);
  Serial1.print(F("S "));
  Serial1.println(hex);
}

static void pollTag(uint32_t now) {
  uint8_t atqa[2];
  uint8_t atqaSize = sizeof(atqa);

  MFRC522::StatusCode status = rfid.PICC_WakeupA(atqa, &atqaSize);
  bool gotTag = false;

  if (status == MFRC522::STATUS_OK || status == MFRC522::STATUS_COLLISION) {
    rfid.uid.size = 0;
    status = rfid.PICC_Select(&rfid.uid, 0);
    if (status == MFRC522::STATUS_OK &&
        rfid.uid.size > 0 && rfid.uid.size <= MAX_UID_LEN) {
      gotTag = true;
      rfid.PICC_HaltA();
    }
    rfid.PCD_StopCrypto1();
  }

  if (gotTag) {
    bool changed = !haveTag ||
                   lastUidLen != rfid.uid.size ||
                   memcmp(lastUid, rfid.uid.uidByte, rfid.uid.size) != 0;
    lastSeenMs = now;
    haveTag = true;
    lastUidLen = rfid.uid.size;
    memcpy(lastUid, rfid.uid.uidByte, rfid.uid.size);

    if (changed) {
      char hex[2 * MAX_UID_LEN + 1];
      uidToHex(hex);
      Serial.print(F("[rfid] tag "));
      Serial.println(hex);
      sendStatus();
      lastStatusMs = now;
    }
  } else if (haveTag && (uint32_t)(now - lastSeenMs) >= TAG_LOSS_MS) {
    haveTag = false;
    lastUidLen = 0;
    Serial.println(F("[rfid] tag removed"));
    sendStatus();
    lastStatusMs = now;
  }
}

void setup() {
  Serial.begin(115200);
  delay(250);
  Serial.println(F("\n[boot] WeaveFlow ESP32-S3 RFID bridge"));

  pinMode(RC522_SS_PIN, OUTPUT);
  digitalWrite(RC522_SS_PIN, HIGH);

  // Explicit RC522 reset pulse before starting SPI.
  pinMode(RC522_RST_PIN, OUTPUT);
  digitalWrite(RC522_RST_PIN, LOW);
  delay(10);
  digitalWrite(RC522_RST_PIN, HIGH);
  delay(50);

  SPI.begin(RC522_SCK_PIN, RC522_MISO_PIN, RC522_MOSI_PIN, RC522_SS_PIN);

  // Link to Uno: 9600 8N1, TX on GPIO17.
  Serial1.begin(LINK_BAUD, SERIAL_8N1, LINK_RX_PIN, LINK_TX_PIN);

  lastInitAttemptMs = millis();
  readerOk = initReader();
  if (!readerOk) {
    Serial.println(F("[rfid] reader NOT found - check 3.3V, GND and SPI wiring"));
  }

  // Send an initial status immediately.
  sendStatus();
  lastStatusMs = millis();
}

void loop() {
  uint32_t now = millis();

  if (!readerOk) {
    if ((uint32_t)(now - lastInitAttemptMs) >= RETRY_INIT_MS) {
      lastInitAttemptMs = now;
      readerOk = initReader();
      if (!readerOk) {
        // keep serial debug quiet unless needed
      } else {
        sendStatus();
        lastStatusMs = now;
      }
    }
  } else {
    if ((uint32_t)(now - lastPollMs) >= POLL_INTERVAL_MS) {
      lastPollMs = now;
      pollTag(now);
    }
  }

  if ((uint32_t)(now - lastStatusMs) >= STATUS_INTERVAL_MS) {
    lastStatusMs = now;
    sendStatus();
  }
}

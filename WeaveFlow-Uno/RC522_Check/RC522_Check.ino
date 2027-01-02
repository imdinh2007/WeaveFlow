/*
  RC522 check sketch for WeaveFlow Uno
  Wiring:
    RC522 SDA (SS) -> Uno D2
    RC522 SCK      -> Uno D13
    RC522 MOSI     -> Uno D11
    RC522 MISO     -> Uno D12
    RC522 RST      -> Uno D9
    RC522 3.3V     -> regulated 3.3V supply (NOT 5V)
    RC522 GND      -> Uno GND (common ground)
    RC522 IRQ      -> leave unconnected

  Serial Monitor: 115200 baud.
  Library: MFRC                   522 by GithubCommunity (tested with 1.4.12)

  Note: The pin labelled SDA on the RC522 is SPI chip-select (SS), not I2C SDA.
*/

#include <SPI.h>
#include <MFRC522.h>

static const uint8_t RC522_SS_PIN  = 2;
static const uint8_t RC522_RST_PIN = 9;
static const uint8_t SPI_HW_SS_PIN = 10;  // keep HIGH as SPI master

MFRC522 mfrc522(RC522_SS_PIN, RC522_RST_PIN);

static void printHexByte(uint8_t v) {
  if (v < 0x10) Serial.print('0');
  Serial.print(v, HEX);
}

void setup() {
  Serial.begin(115200);
  while (!Serial) { }
  delay(200);
  Serial.println();
  Serial.println(F("=== RC522 CHECK ==="));

  pinMode(SPI_HW_SS_PIN, OUTPUT);
  digitalWrite(SPI_HW_SS_PIN, HIGH);

  pinMode(RC522_SS_PIN, OUTPUT);
  digitalWrite(RC522_SS_PIN, HIGH);

  SPI.begin();
  mfrc522.PCD_Init();

  uint8_t version = mfrc522.PCD_ReadRegister(MFRC522::VersionReg);
  uint8_t mode = mfrc522.PCD_ReadRegister(MFRC522::ModeReg);
  uint8_t txCtrl = mfrc522.PCD_ReadRegister(MFRC522::TxControlReg);

  Serial.print(F("VersionReg   = 0x")); printHexByte(version); Serial.println();
  Serial.print(F("ModeReg      = 0x")); printHexByte(mode); Serial.println();
  Serial.print(F("TxControlReg = 0x")); printHexByte(txCtrl);
  Serial.println((txCtrl & 0x03) == 0x03 ? F("  (antenna ON)") : F("  (antenna NOT enabled)"));

  if (version == 0x00 || version == 0xFF) {
    Serial.println(F("WARNING: SPI read looks wrong. Check 3.3V power, GND, D2/D9/D11-D13 wiring."));
  } else if (version != 0x91 && version != 0x92) {
    Serial.println(F("NOTE: nonstandard VersionReg (possible clone chip); continuing anyway."));
  }

  Serial.println(F("Ready. Put a 13.56 MHz RFID tag/card on the antenna..."));
}

void loop() {
  static uint32_t lastStatus = 0;
  static uint32_t polls = 0;
  static uint32_t tags = 0;

  polls++;

  if (mfrc522.PICC_IsNewCardPresent()) {
    if (mfrc522.PICC_ReadCardSerial()) {
      tags++;
      Serial.print(F("TAG FOUND #")); Serial.print(tags);
      Serial.print(F("  UID:"));
      for (uint8_t i = 0; i < mfrc522.uid.size; i++) {
        Serial.print(' ');
        printHexByte(mfrc522.uid.uidByte[i]);
      }
      Serial.print(F("  SAK: 0x")); printHexByte(mfrc522.uid.sak);
      Serial.print(F("  Type: "));
      Serial.println(mfrc522.PICC_GetTypeName(mfrc522.PICC_GetType(mfrc522.uid.sak)));

      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();
    }
  }

  uint32_t now = millis();
  if (now - lastStatus >= 5000) {
    lastStatus = now;
    Serial.print(F("Scanning... polls=")); Serial.print(polls);
    Serial.print(F(" tags=")); Serial.println(tags);
  }

  delay(50);
}

# WeaveFlow wiring with ESP32-S3 RFID bridge (current)

This supersedes the Uno + PCA9685 + five-reader wiring in `WIRING.md`. The
PCA9685 is bypassed, and the RC522 is now read by the ESP32-S3 instead of the
Uno. Both firmwares are already flashed:

- ESP32-S3 N16R8: `ESP32_RFID/ESP32_RFID.ino` (`esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,FlashMode=qio`)
- Uno R3: `WeaveFlowUno/WeaveFlowUno.ino` (`arduino:avr:uno`)

## 1. ESP32-S3 N16R8 <-> RC522 (3.3 V only)

Board: **ESP32-S3 N16R8** (16 MB flash, 8 MB octal/OPI PSRAM), flashed with
`esp32:esp32:esp32s3:FlashSize=16M,PSRAM=opi,FlashMode=qio`. On N16R8 modules,
GPIO33–37 are used internally by the octal PSRAM, so do not use those; the
pins below avoid them.

Use **3.3 V** for the RC522, never 5 V. ESP32-S3 and RC522 are both 3.3 V
logic, so no level shifter is needed.

| RC522 pin | ESP32-S3 pin | Notes |
|---|---|---|
| SDA / SS / CS | GPIO10 | chip select |
| SCK | GPIO12 | SPI clock |
| MOSI | GPIO11 | ESP32 -> RC522 |
| MISO | GPIO13 | RC522 -> ESP32 |
| RST | GPIO9 | reset |
| 3.3V | 3V3 | regulated 3.3 V |
| GND | GND | common ground |
| IRQ | — | leave unconnected |

Disconnect **all** old RC522 wires from the Uno (D9, D10, D11, D12, D13, and
especially D2). The RC522's `SDA` label means **SS/CS** in SPI mode.

## 2. ESP32-S3 <-> Uno R3 (one-way status link)

| ESP32-S3 pin | Uno pin | Notes |
|---|---|---|
| GPIO17 (UART1 TX) | D2 (SoftwareSerial RX) | 9600 baud, 8N1 |
| GND | GND | common ground |
| GPIO18 | — | unused; leave disconnected |

Do **not** connect the Uno's 5 V TX (D1) to the ESP32-S3.

The ESP32-S3 sends one status line every 200 ms:

- `S <UID>` — tag present (8/14/20 uppercase hex characters)
- `S -` — reader OK, no tag
- `S !` — reader fault / not responding

The Uno translates this into the existing frontend protocol (`TAG 0 <UID>`,
`TAG 0 -`, `TAG 0 !`). If the status stream stops for 1.5 s, the Uno reports
reader 0 as faulty.

## 3. Uno R3 <-> four servos (PCA9685 removed)

| Servo channel | Servo | Uno pin | Servo wire |
|---|---|---|---|
| CH0 | Base (MG946R) | D3 | yellow/orange = signal |
| CH1 | Shoulder (MG946R) | D5 | yellow/orange = signal |
| CH2 | Elbow (MG946R) | D6 | yellow/orange = signal |
| CH3 | Gripper (SG90) | D7 | yellow/orange = signal |

For every servo:

- **Signal** (yellow/orange) -> the Uno pin above.
- **Red (+)** -> external servo supply **+5 V** rail (not the Uno 5 V pin).
- **Brown/black (GND)** -> external servo supply **GND** rail.

Connect the external supply **GND** to the Uno **GND**. Do **not** connect the
external +5 V rail to the Uno's 5 V pin or USB 5 V. Keep the PCA9685 completely
disconnected from the Uno (A4/A5 are no longer used).

The Uno's Servo library drives the four channels directly. At boot they are
detached/disarmed; they only receive pulses after the frontend sends `ARM`.
Power servos from the external 5 V supply, with a 470–1000 µF capacitor across
its output if available. Power off while changing wiring.

## 4. Expected test output

- ESP32-S3 serial monitor at **115200 baud**:
  - `[boot] WeaveFlow ESP32-S3 RFID bridge`
  - `[rfid] reader OK, VersionReg=0x..` when the RC522 is detected
  - `[rfid] reader NOT found - check 3.3V, GND and SPI wiring` when not.
  - `[rfid] tag <UID>` / `[rfid] tag removed` while scanning.
- Uno serial monitor at **115200 baud**: `READY 1` after reset.
- In the web frontend, a detected tag should appear as `TAG 0 <UID>`; with the
  reader missing/disconnected it reports a reader fault and holds the arm.

If the ESP32-S3 still says `reader NOT found` after checking every wire,
measure 3.3 V at the RC522 3.3 V pin and check the SPI seams/solder joints; the
RC522 may be damaged. A replacement RC522 can be used with the same wiring.

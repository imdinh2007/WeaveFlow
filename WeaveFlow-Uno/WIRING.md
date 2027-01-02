# Uno R3 wiring checklist

> **Superseded for the current build:** the PCA9685 is bypassed and the RC522 is
> read by an ESP32-S3. See [WIRING_ESP32.md](WIRING_ESP32.md) for the current
> motor/RFID wiring. The rest of this file documents the older PCA9685 + Uno
> reader setup.

[Start with the plain breadboard](wiring-3d.html#breadboard) for a USB-only driver check. Keep the servos, external power and RFID disconnected. The breadboard uses A–E of rows 2, 4, 6 and 8. With four male-to-female leads you can skip it entirely and connect Uno GND, 5V, A4 and A5 directly to driver GND, VCC, SDA and SCL respectively.

[Open the interactive 3D guide](wiring-3d.html) in a browser. Select a wire, then Zoom A or Zoom B to inspect each end. Full project shows the breadboard, USB connection, four servo plugs and separate servo supply. Select **Four servo plugs** and click a channel to see all three pins together. The five RFID readers remain offline. Automatic operation requires those readers.

## Before adding motors or readers

Disconnect power before wiring. Use a lab supervisor for first power-up. This setup assumes the classic 5 V Uno R3, a PCA9685 breakout with separate VCC and V+ rails, and 3.3 V SPI RC522 modules. Check the labels and ratings on your actual boards.

## Supply paths

- Laptop USB powers the Uno. Uno 5 V feeds PCA9685 **VCC** (logic only).
- Keep the servo supply disconnected during the USB test. Servo power needs a protected path rated for the actual load, with common ground, suitable overcurrent protection and an independent physical cutoff. Never route motor current through the Uno or breadboard.
- Leave the five readers disconnected until regulated 3.3 V power and suitable SPI voltage conversion are available. A plain breadboard provides neither.

- The 6 A label alone cannot establish suitability for three loaded MG946R servos plus one SG90. Verify peak current, voltage at the servos and temperature under incremental representative load before full operation. Stop on resets, buzzing, binding, unstable readings, heating or voltage sag. Avoid intentional stalls.
- A software hold is not a physical emergency stop. Use an independent accessible servo-power disconnect and support against falling loads. PCA outputs can persist through a USB fault or board reset. Keep V+ isolated during upload and wiring checks.

## Arm connections with power disconnected

1. Unplug USB and the servo supply. Match each servo’s three-pin connector to one numbered column on the PCA9685. With the green terminal at the top, the row toward the chip is PWM (signal), the middle is V+ (positive), and the outer edge is GND (return). Check the actual markings.
2. Open the [V1246 terminal photo](wiring-3d.html#power). With the green block at the top and servo pins at the bottom, the **left terminal next to POWER is V+** and the **right terminal is GND**. See the [matching V1246 datasheet](https://www.nznelectronics.co.nz/apps/nzn/doc/pca9685-16-channel-servo-driver/46287731228768). The adapter is marked 5 V DC, 6 A. The model uses red for positive and black for negative. Keep the tips apart and have a teacher verify the voltage and wire polarity with a meter. With all power disconnected, secure the verified positive wire in the left opening and the negative wire in the right. Tighten the screws from above and check for stray strands. Keep the Uno-to-driver ground jumper in place. Leave the side-header V+ pin free. Stop if polarity or load ratings are unclear.
3. Keep motor power off until the checks above are complete. Teaching can work without RFID. The five readers need a separate electrical compatibility check before automatic operation.

## Firmware assignments

| Uno | Destination | Notes |
|---|---|---|
| A4 / SDA | PCA SDA | I²C, default address 0x40 |
| A5 / SCL | PCA SCL | 50 Hz PWM output setting |
| D13 | all RC522 SCK | translate 5 V to 3.3 V |
| D11 | all MOSI | translate 5 V to 3.3 V |
| D12 | shared MISO | reader to Uno, see below |
| D9 | all RST | translate 5 V to 3.3 V |
| D2 | Inbound SS | reader 0 |
| D3 | Paint SS | reader 1 |
| D4 | Doors & glass SS | reader 2 |
| D5 | Wheels SS | reader 3 |
| D6 | Outbound SS | reader 4 |
| D10 | leave free | SPI master output high |
| D0, D1 | reserve | USB serial |

On these readers, the pin marked SDA in SPI mode is **SS**. Level-shift **all five SS signals** too. Use SPI-speed buffers with 5 V tolerant inputs powered at 3.3 V for Uno outputs. For MISO, use a suitable 3.3 V to 5 V input buffer with tri-state gating per reader selected by its active-low SS if the modules do not release MISO. Avoid tying driven outputs together. Keep SPI wiring short, check deselected lines and test for field interference. IRQ is unused. Buffer has no RC522.

| PCA channel | Servo | Function |
|---|---|---|
| 0 | MG946R | Base |
| 1 | MG946R | Shoulder |
| 2 | MG946R | Elbow |
| 3 | SG90 | Gripper |

Check signal, V+ and ground orientation on each plug. The joint mapping is assumed from the requested parts and must be confirmed individually. Channels 4–15 are unused.

## Reference checks

See the [Uno R3 pinout and board information](https://docs.arduino.cc/hardware/uno-rev3/), [Adafruit PCA9685 power and wiring guide](https://learn.adafruit.com/16-channel-pwm-servo-driver/hooking-it-up) and [NXP MFRC522 electrical limits and SPI interface](https://www.nxp.com/docs/en/data-sheet/MFRC522.pdf). Breakout boards and servo variants can differ.

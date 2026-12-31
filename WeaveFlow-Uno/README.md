# WeaveFlow · Uno R3

A local workstation for an eight-car job shop. The laptop schedules transfers and stores taught commands. One Uno R3 reads five RC522s and drives the PCA9685. The dashboard supplies the operator controls. LEDs, physical controls and buzzer are deferred.

## Try the simulation first

1. Open a terminal in this folder and run `python3 start.py` (Windows with Python installed can use `py start.py`). Leave the terminal running. Close with Ctrl+C.
2. Open [the dashboard](http://127.0.0.1:8765/) in a desktop browser. Use a browser with [Web Serial](https://developer.mozilla.org/en-US/docs/Web/API/Web_Serial_API) such as Chrome or Edge for hardware. Keep the same browser profile and URL for stored settings.
3. Choose FIFO or EDD and start. Simulation defaults to 5×. Pause or reset to compare rules. Download the CSV from Run log **before** resetting, changing jobs, connecting, disconnecting or refreshing. Logs are in memory. Only jobs, UIDs and calibration persist in this browser.
4. Try Teach arm in simulation. Practice poses are kept separate. No physical commands are sent until USB is connected and PWM explicitly enabled.

## Wiring and first power-up

Start with the [plain breadboard view](wiring-3d.html#breadboard). Switch to **Full project** for the USB connection, four three-pin servo plugs and the two-wire DC supply cable. The five readers stay offline. The arm can be taught without readers once servo power has been checked. Automatic operation requires all five readers. The motor and RFID steps below require verified power and signal compatibility before use. Review the [full assembly](wiring-3d.html#project) and [wiring checklist](WIRING.md). The HTML file opens offline in a WebGL 2 browser. Use Next wire, Zoom A and Zoom B. The included GLB is the full model for 3D viewers. Work with a teacher or experienced lab supervisor. Isolate servo power and support the mechanism before changing connections. Keep a physical means of disconnecting servo power within reach throughout testing.

1. In Arduino IDE install Arduino AVR Boards and **MFRC522 by GithubCommunity** (tested compilation with 1.4.12). SPI and Wire come with the core. Select **Arduino Uno**, open [WeaveFlowUno.ino](WeaveFlowUno/WeaveFlowUno.ino), choose the USB port and upload. Close Serial Monitor.
2. Alternatively use Arduino CLI from this folder.

```sh
arduino-cli core install arduino:avr
arduino-cli lib install MFRC522@1.4.12
arduino-cli compile --fqbn arduino:avr:uno WeaveFlowUno
arduino-cli board list
arduino-cli upload -p YOUR_PORT --fqbn arduino:avr:uno WeaveFlowUno
```

3. With PCA logic powered and servo power isolated, click **Connect Uno**. Opening USB can reset the board. Under Jobs & RFID verify all five readers. A dash means empty, ! means a reader fault and ? means no report yet. Test each location independently, then simultaneously. Present one car at Inbound, click Use scan on its row and remove it. Repeat for eight unique tags, then save jobs. Use only one tag per reader.
4. Center and check servos individually with linkages detached before attaching them to the supported arm. **Enable at center** commands the default center pose (`1500 / 1500 / 1500 / 1500 µs`, ramping slowly when re-arming from a previously known pose). Use **Move to center** while armed to return slowly without disabling torque. Verify direction, current and clearance. The per-joint software bounds (Base 350–2850 µs, Shoulder/Elbow 500–2500 µs, Gripper 700–2300 µs) do not guarantee safe mechanical travel. Stop before any binding or hard limit. If the arm cannot safely center, do not enable it assembled.
5. Teach from the connected browser. Use **A/D** for base, **W/S** for shoulder, **↑/↓** for elbow and **Q/E** for grip. Keys lower/raise pulse width in that order. Tap for one step or hold to move continuously, with Shift for fine control. Choose a pose and press Enter or Save pose. The values are commanded pulses. There is no camera, encoder feedback or hand-guided capture.
6. Save Home at travel clearance, Grip open, Grip closed, and Above and Contact for all six positions (15 entries total). Playback uses the first three channels of each station pose and only channel 3 from the grip presets. Home and direct recall use all four channels. Teach Above at a common clear travel height. **Move to pose interpolates directly** so verify the path before recalling. Export the calibration JSON as a backup. Verify every transfer path unloaded under supervision before moving cars. Do not import settings from another arm.
7. Recall Home, clear all stations including Buffer, select the rule and start. Keep the tab foreground. Load the exact requested car only when prompted with the arm stationary. Step clear and confirm. Wait for a collection prompt before removing a finished car. During hardware runs the speed selector is unavailable. Human delays and RFID verification can change the schedule.
8. Space or Hold motion requests a software hold. Pulses may continue and the arm may still move or drop. In a fault, keep clear, use the independent cutoff as needed, support the arm before disabling PWM, inspect all cars and clear the cell. Reset the batch, re-enable at center only when safe, and recall Home. There is no blind mid-transfer resume. Support and power down before disconnecting USB.

## Dispatch and verification

The fixed arrival order is A1, B1, C1, D1, A2, B2, C2, D2. FIFO uses that order. EDD sorts **both loading and eligible moves** by ascending deadline, with FIFO ties and zero deadlines last. Comparisons include the effect of changing load order. Processing times (seconds) are displayed in Jobs & RFID. Each location holds one car. WIP is limited to two in processing, Buffer or on the arm. A blocked car can move to Buffer only when there is no direct move. A pickup from Buffer continues the same route.

The first load is at 5 s. A nominal transfer lasts 8 s with pickup at 4 s and placement at 7.3 s. Rest lasts 2 s. Simulation loads 5 s after Inbound clears and collects 5 s after delivery. Completion for lateness is placement at Outbound. The run clock ends at final collection. Hardware waits for operator confirmation and uses a presence check after placement. Buffer has no reader, so check it visually. The map is schematic.

| Sample simulation | Transfers | Final collection | Late |
|---|---:|---:|---:|
| FIFO | 33 | 350.5 s | 3 |
| EDD | 32 | 346.5 s | 0 |

Both totals are 0.1 s earlier than the supplied 350.6 s and 346.6 s references. This implementation ticks in integer tenths and allows events on the exact boundary. Recheck both schedules after changing deadlines. These are software results, not measured performance.

Run `node test.cjs` for scheduling regressions. The optional browser checks in tests require Playwright and Chromium installed locally, with the server running. Run `node tests/browser.cjs` and `node tests/mock-usb.cjs`. The mock acknowledges motion immediately to test messaging and fault handling only.

## USB interface

115200 baud, newline ASCII. HELLO returns READY 1. SCAN reports TAG i UID for reader indices 0–4 in wiring order. Changes are also reported automatically. PING returns PONG. ARM centers a disarmed controller. MOVE takes four pulses in µs and duration in ms (40–10000). DONE marks completion of commanded interpolation. STOP holds the last output and returns STOPPED. DISARM attempts full PWM off and returns OFF on success. ERR signals failure. The firmware freezes interpolation after 1.8 s without a valid host command. Neither an acknowledgement nor a heartbeat proves physical position.

## 3D guide maintenance

The finished wiring-3d.html includes the three board photos, Three.js and all geometry, so opening it requires no installation. For changes, edit model/bench.js, model/pins.js or model/frame.html. With Node, Python 3 and a POSIX shell, install three@0.174.0 and esbuild@0.28.2 in a development environment and run `sh model/build.sh`. Use Save GLB to refresh the static model. Run `node tests/wiring.cjs` with Playwright and Chromium installed to verify the interactive sequence. The Three.js license is in model/three-LICENSE.txt.

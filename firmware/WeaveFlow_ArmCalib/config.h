#pragma once
#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// WeaveFlow — Arduino UNO R4 Minima 4-DOF Arm Calibration Config
// Matched 1-to-1 to final WeaveFlow ESP32 PWM timing specification.
//
// HOW THIS FILE CONNECTS TO THE WEAVEFLOW PROJECT:
// WeaveFlow is a 4-station mini automotive assembly line (plus Buffer & Outbound)
// that demonstrates Smart Logistics (Auto-ID via RFID, Job Shop Scheduling with
// FIFO vs. SPT, Postponement, CONWIP anti-deadlock, and Deviation Control).
//
// Before the final ESP32 controller can autonomously move 4 car variants (A/B/C/D)
// between the 6 stations, we must calibrate the 4-DOF acrylic MeArm robotic arm
// using "point-teaching" (teaching exact safe servo angles on real hardware).
// This file (`config.h`) is the single source of truth for:
//   1. Hardware PWM timing (locked 1-to-1 with the final ESP32 firmware),
//   2. Mechanical safety bounds that protect the acrylic frame & SG90 servos,
//   3. The exact 6-station factory layout (Stations 0..5), and
//   4. The 12-phase (8000 ms) robot transfer cycle that directly determines
//      robot utilization and bottleneck behavior in Job Shop Scheduling tests.
// ============================================================================

// --- Serial ---
// 115200 baud gives fast, low-latency (<0.2 ms) serial
// communication between the PC teleop HUD (`arm_teleop.py`) and UNO R4,
// ensuring instant E-STOP responsiveness during calibration.
static constexpr uint32_t SERIAL_BAUD       = 115200UL;
static constexpr size_t   SERIAL_BUF_SIZE   = 96;

// --- PCA9685 Hardware Timing (Exact ESP32 Match) ---
// 1-to-1 ESP32 PORTABILITY:
// Standard hobby servos read pulse width in microseconds (500–2400 us at 50 Hz),
// NOT abstract "degrees". Because PCA9685 boards have an internal oscillator
// (~27 MHz), both this UNO R4 calibration sketch and the final WeaveFlow ESP32
// firmware MUST use the exact same oscillator frequency, PWM frequency, and
// microsecond range. That guarantees an angle taught here (e.g., 105 deg for
// INBOUND) lands on the exact same millimeter coordinate on the ESP32 diorama.
static constexpr uint8_t  PCA9685_I2C_ADDR  = 0x40;
static constexpr uint32_t PCA9685_OSC_FREQ  = 27000000UL; // 27 MHz oscillator
static constexpr float    PCA9685_PWM_FREQ  = 50.0f;      // 50 Hz servo PWM
static constexpr uint16_t SERVO_US_MIN      = 500;        // 0 deg   -> 500 us
static constexpr uint16_t SERVO_US_MAX      = 2400;       // 180 deg -> 2400 us

// --- Channel Mapping (4-DOF Acrylic MeArm + 4x SG90) ---
// 4-DOF KINEMATIC ROLES ON THE DIORAMA:
// The 6 factory stations are arranged along a 180-deg arc (R = 120 mm) around
// the arm's base:
//   - CH 0 (Base / DE):     Rotates horizontally to aim at each of the 6 stations.
//   - CH 1 (Shoulder / VAI) & CH 2 (Elbow / KHUYU): Work together via a
//     parallelogram linkage to lift to safe travel height (TREN) or lower to
//     pick/place a 44x34x12 mm car model (DUOI) right over the RC522 RFID pad.
//   - CH 3 (Gripper / KEP): Opens/closes the geared claw around the car body.
// (On the final ESP32 board, PCA9685 channels 4..10 drive the 7 status LEDs.)
enum JointChannel : uint8_t {
  CH_BASE     = 0, // DE    - Base rotation
  CH_SHOULDER = 1, // VAI   - Shoulder lift
  CH_ELBOW    = 2, // KHUYU - Elbow / forearm reach
  CH_GRIPPER  = 3, // KEP   - Geared claw gripper
  NUM_JOINTS  = 4
};

static const char* const JOINT_NAMES[NUM_JOINTS] = {
  "DE (Base)",
  "VAI (Shoulder)",
  "KHUYU (Elbow)",
  "KEP (Gripper)"
};

// --- Direction Inversion Flags (Jog Direction ONLY) ---
// IMPORTANT:
// INVERT[ch] ONLY flips keyboard/jog direction (+/-) for operator ergonomics.
// All stored, displayed, and exported angles are RAW PCA9685 angles
// (0..180 deg -> 500..2400 us) so EXPORT transfers 1-to-1 to ESP32 firmware.
//
// Depending on which side a servo horn is mounted on the
// acrylic MeArm, increasing the PWM angle might move the arm down instead of up.
// By isolating `INVERT` to keyboard jogging only, the operator gets intuitive
// controls (`w` = up, `a` = left) while the exported C++ arrays stay raw and
// bug-free when pasted into the ESP32 firmware.
static constexpr bool INVERT[NUM_JOINTS] = {
  false, // CH 0: Base     (true if 'a'/'d' feels reversed)
  false, // CH 1: Shoulder (true if 'w'/'s' feels reversed)
  false, // CH 2: Elbow    (true if 'r'/'f' feels reversed)
  false  // CH 3: Gripper  (true if 'q'/'e' feels reversed)
};

// --- Hard Physical Bounds (SG90 end-stop protection) ---
// OPEN-LOOP SAFETY:
// SG90/MG90S servos are open-loop (no encoder feedback). Commanding 0 deg or
// 180 deg can slam the internal plastic/metal gear stops and stall the motor,
// drawing excessive current or stripping gears. These hard limits can NEVER be
// bypassed—even by `NUDGE` or `LIMIT`.
static constexpr int HARD_MIN_DEG = 5;
static constexpr int HARD_MAX_DEG = 175;

// --- Conservative Boot Soft Limits (Safe around 90 deg neutral) ---
// Expand carefully 1-2 deg at a time via NUDGE while observing acrylic links.
//
// On an assembled acrylic MeArm, the parallelogram rods
// mechanically block Shoulder, Elbow, and Gripper well before 0..180 deg.
// Booting with tight, conservative ranges around 90 deg prevents accidental
// frame cracking during first bring-up; the operator can safely expand them 1-2 deg
// at a time with `NUDGE` and lock them with `MARK MIN/MAX`.
static constexpr int DEFAULT_GOC_MIN[NUM_JOINTS] = { 60, 75, 75, 75 };
static constexpr int DEFAULT_GOC_MAX[NUM_JOINTS] = { 120, 115, 115, 105 };

// --- Default Neutral / Home Pose ---
static constexpr int DEFAULT_POSE[NUM_JOINTS] = { 90, 90, 90, 90 };
static constexpr int DEFAULT_KEP_MO           = 90;
static constexpr int DEFAULT_KEP_DONG         = 90;

// --- Optional Coupled Shoulder + Elbow Linkage Guard ---
// On an acrylic MeArm parallelogram linkage, Shoulder (CH 1) and Elbow (CH 2)
// can bind mechanically even when each joint is within its solo [min, max].
// Measure safe (shoulder + elbow) and (shoulder - elbow) bounds during bring-up,
// then set COUPLED_GUARD_ENABLED = true and fill in your measured values.
//
// KINEMATIC COUPLING:
// This demonstrates a classic robotics constraint: in a closed-chain (parallel)
// linkage, the safe workspace is NOT a simple rectangle of [S_min..S_max] x
// [E_min..E_max]. Constraining both the sum (S+E) and difference (S-E) creates
// a tighter polygonal safe zone that prevents links from colliding.
static constexpr bool COUPLED_GUARD_ENABLED = false;
static constexpr int  COUPLED_SUM_MIN       = 120; // min allowed (shoulder + elbow)
static constexpr int  COUPLED_SUM_MAX       = 240; // max allowed (shoulder + elbow)
static constexpr int  COUPLED_DIFF_MIN      = -60; // min allowed (shoulder - elbow)
static constexpr int  COUPLED_DIFF_MAX      =  60; // max allowed (shoulder - elbow)

// --- Motion, Jog & Safety Timing ---
// Motion & timing rationale:
// - SMOOTH_STEP_MS (20 ms) matches the 50 Hz servo refresh rate (1/50 s = 20 ms),
//   so every PWM frame gets a freshly interpolated smoothstep angle.
// - ARM_STAGGER_MS (40 ms) engages servos one by one to avoid a simultaneous
//   inrush current spike that could brown out the power supply.
// - BASE_ALIGN_WARN_DEG (3 deg) warns if TREN and DUOI have mismatched Base
//   angles, which would cause the gripper to drag a car sideways off the RFID pad.
static constexpr uint16_t SMOOTH_STEP_MS        = 20;   // 50 Hz smoothstep update
static constexpr uint16_t JOG_MIN_INTERVAL_MS   = 40;   // Max 25 jogs/sec
static constexpr uint16_t ARM_STAGGER_MS        = 40;   // Stagger channel engagement
static constexpr int      NUDGE_MAX_DELTA_DEG   = 2;    // Safety cap on NUDGE
static constexpr int      BASE_ALIGN_WARN_DEG   = 3;    // Warn if TREN/DUOI Base differs >3 deg
static constexpr uint16_t SET_MS_PER_DEG        = 18;   // ~55 deg/s smooth SET/GOTO
static constexpr uint16_t SET_MIN_DURATION_MS   = 150;
static constexpr uint16_t SET_MAX_DURATION_MS   = 1600;

static constexpr int STEP_FINE_DEG   = 1;
static constexpr int STEP_MEDIUM_DEG = 3;
static constexpr int STEP_COARSE_DEG = 5;

// --- Station Definitions (0..5 Exact WeaveFlow Order) ---
// WEAVEFLOW MINI-FACTORY TOPOLOGY:
// These 6 indices map directly to the physical diorama & Job Shop routes:
//   0: INBOUND      — Entry slot (RC522 #1) where cars are loaded & identified.
//   1: PAINT        — Paint booth (RC522 #2): 8s (A), 12s (B-postponed), 10s (C), 6s (D).
//   2: DOOR & GLASS — Assembly (RC522 #3): 6s (A, B, C); skipped by D (Golf Cart).
//   3: WHEELS       — Wheel station (RC522 #4): 4s (A, B, D), 8s (C-Light Truck).
//   4: BUFFER       — Temporary holding slot (NO RFID): prevents circular deadlock
//                     under CONWIP (WIPmax = 2) when 2 cars overlap in Case 2!
//   5: OUTBOUND     — Exit slot (RC522 #5) for finished cars & KPI completion.
static constexpr uint8_t NUM_STATIONS = 6;

static const char* const STATION_LABELS[NUM_STATIONS] = {
  "0: INBOUND (Vao)",
  "1: PAINT (Son)",
  "2: DOOR & GLASS (Cua & Kinh)",
  "3: WHEELS (Banh xe)",
  "4: BUFFER (O cho)",
  "5: OUTBOUND (Xuat hang)"
};

// UTF-8 labels for C++ export comments
static const char* const STATION_EXPORT_COMMENTS[NUM_STATIONS] = {
  "0: INBOUND (Vào)",
  "1: PAINT (Sơn)",
  "2: DOOR & GLASS (Cửa & Kính)",
  "3: WHEELS (Bánh xe)",
  "4: BUFFER (Ô chờ)",
  "5: OUTBOUND (Xuất hàng)"
};

// --- 12-Phase 8000 ms Transfer Profile (Exact WeaveFlow Spec) ---
// Sum = 300+500+1200+700+400+200+700+1500+800+300+700+700 = 8000 ms
//
// WHY 8000 ms MATTERS FOR JOB SHOP SCHEDULING:
// Every single inter-station move (e.g., INBOUND -> PAINT or PAINT -> BUFFER)
// takes exactly 8.0 seconds across these 12 deterministic phases.
// In WeaveFlow's Case 2 experiment (2 overlapping cars), compare this 8 s
// material-handling time against station processing times (4 s to 12 s):
// because one shared robot serves all 6 stations, overlapping two cars causes
// the system bottleneck to shift from the Paint station to the robotic arm!
// Also notice the vertical lift/lower phases (TREN <-> DUOI): lifting straight
// up before rotating prevents knocking over neighboring cars on the diorama.
static constexpr uint8_t  NUM_TRANSFER_PHASES = 12;
static constexpr uint16_t PHA_MS[NUM_TRANSFER_PHASES] = {
  300,  // Phase 0:  Open gripper (KEP_MO)
  500,  // Phase 1:  Move to NGHI
  1200, // Phase 2:  Move to TREN[from]
  700,  // Phase 3:  Lower to DUOI[from]
  400,  // Phase 4:  Close gripper (KEP_DONG)
  200,  // Phase 5:  Dwell / grip settle
  700,  // Phase 6:  Lift to TREN[from]
  1500, // Phase 7:  Travel to TREN[to]
  800,  // Phase 8:  Lower to DUOI[to]
  300,  // Phase 9:  Open gripper (KEP_MO)
  700,  // Phase 10: Lift to TREN[to]
  700   // Phase 11: Return to NGHI
};

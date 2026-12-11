#pragma once
#include <Arduino.h>
#include <stdint.h>

// ============================================================================
// WeaveFlow — Arduino UNO R4 Minima 4-DOF Arm Calibration Config
// Matched 1-to-1 to final WeaveFlow ESP32 PWM timing specification.
// ============================================================================

// --- Serial ---
static constexpr uint32_t SERIAL_BAUD       = 115200UL;
static constexpr size_t   SERIAL_BUF_SIZE   = 96;

// --- PCA9685 Hardware Timing (Exact ESP32 Match) ---
static constexpr uint8_t  PCA9685_I2C_ADDR  = 0x40;
static constexpr uint32_t PCA9685_OSC_FREQ  = 27000000UL; // 27 MHz oscillator
static constexpr float    PCA9685_PWM_FREQ  = 50.0f;      // 50 Hz servo PWM
static constexpr uint16_t SERVO_US_MIN      = 500;        // 0 deg   -> 500 us
static constexpr uint16_t SERVO_US_MAX      = 2400;       // 180 deg -> 2400 us

// --- Channel Mapping (4-DOF Acrylic MeArm + 4x SG90) ---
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
static constexpr bool INVERT[NUM_JOINTS] = {
  false, // CH 0: Base     (true if 'a'/'d' feels reversed)
  false, // CH 1: Shoulder (true if 'w'/'s' feels reversed)
  false, // CH 2: Elbow    (true if 'r'/'f' feels reversed)
  false  // CH 3: Gripper  (true if 'q'/'e' feels reversed)
};

// --- Hard Physical Bounds (SG90 end-stop protection) ---
static constexpr int HARD_MIN_DEG = 5;
static constexpr int HARD_MAX_DEG = 175;

// --- Conservative Boot Soft Limits (Safe around 90 deg neutral) ---
// Expand carefully 1-2 deg at a time via NUDGE while observing acrylic links.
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
static constexpr bool COUPLED_GUARD_ENABLED = false;
static constexpr int  COUPLED_SUM_MIN       = 120; // min allowed (shoulder + elbow)
static constexpr int  COUPLED_SUM_MAX       = 240; // max allowed (shoulder + elbow)
static constexpr int  COUPLED_DIFF_MIN      = -60; // min allowed (shoulder - elbow)
static constexpr int  COUPLED_DIFF_MAX      =  60; // max allowed (shoulder - elbow)

// --- Motion, Jog & Safety Timing ---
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

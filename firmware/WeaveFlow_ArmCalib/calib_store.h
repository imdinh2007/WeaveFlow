#pragma once
#include <Arduino.h>
#include <stdlib.h>
#include "config.h"

// ============================================================================
// WeaveFlow — In-RAM Calibration Store & ESP32 C++ Exporter
// Stores raw PCA9685 angles (0..180 deg -> 500..2400 us) for 1-to-1 transfer.
//
// POINT-TEACHING DATA MODEL:
// Instead of relying on fragile inverse kinematics (which drifts when acrylic
// links flex or servo horns are off by a few degrees), WeaveFlow uses
// "Point-Teaching" (like industrial teach-pendant robots):
//   - For each of the 6 diorama slots (0..5), we store ONE Base angle `DE[st]`
//     plus TWO {Shoulder, Elbow} pairs:
//       * `TREN[st]` ("above"): safe clearance height above the car/station
//       * `DUOI[st]` ("below"): exact pick/place height centered on the RFID pad
//   - Plus `KEP_MO` / `KEP_DONG` (gripper open/closed) and `NGHI` (rest pose).
//
// Because Arduino UNO R4 RAM resets on power loss, this class also supports
// dumping (`DUMP`) and reloading (`LOAD`) its entire state to/from the PC JSON
// backup (`calibration_profile.json`), and exporting ready-to-paste C++ arrays
// (`EXPORT`) for the final WeaveFlow ESP32 Job Shop controller.
// ============================================================================

class CalibStore {
public:
  // Learned mechanical soft limits for each joint (CH 0..3).
  int gocMin[NUM_JOINTS];
  int gocMax[NUM_JOINTS];

  // Gripper open (release) & closed (firm hold without motor buzz).
  int KEP_MO;
  int KEP_DONG;

  // 6-station waypoint table:
  // Sharing a single `DE[st]` per station ensures vertical pick/place motion
  // along a clean radial line above each RC522 RFID reader.
  int DE[NUM_STATIONS];
  int TREN[NUM_STATIONS][2]; // {Shoulder, Elbow}
  int DUOI[NUM_STATIONS][2]; // {Shoulder, Elbow}
  int NGHI[3];               // {Base, Shoulder, Elbow}

  // "Saved" flags act as safety interlocks: the firmware
  // refuses to run `GOTO` or `TEST` on any station that hasn't been taught yet.
  bool nghiSaved;
  bool kepMoSaved;
  bool kepDongSaved;
  bool trenSaved[NUM_STATIONS];
  bool duoiSaved[NUM_STATIONS];

  CalibStore() {
    resetDefaults();
  }

  void resetDefaults() {
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      gocMin[ch] = DEFAULT_GOC_MIN[ch];
      gocMax[ch] = DEFAULT_GOC_MAX[ch];
    }

    KEP_MO   = DEFAULT_KEP_MO;
    KEP_DONG = DEFAULT_KEP_DONG;

    NGHI[0] = DEFAULT_POSE[CH_BASE];
    NGHI[1] = DEFAULT_POSE[CH_SHOULDER];
    NGHI[2] = DEFAULT_POSE[CH_ELBOW];

    for (uint8_t st = 0; st < NUM_STATIONS; ++st) {
      DE[st]        = DEFAULT_POSE[CH_BASE];
      TREN[st][0]   = DEFAULT_POSE[CH_SHOULDER];
      TREN[st][1]   = DEFAULT_POSE[CH_ELBOW];
      DUOI[st][0]   = DEFAULT_POSE[CH_SHOULDER];
      DUOI[st][1]   = DEFAULT_POSE[CH_ELBOW];
      baseTren_[st] = DEFAULT_POSE[CH_BASE];
      baseDuoi_[st] = DEFAULT_POSE[CH_BASE];
      trenSaved[st] = false;
      duoiSaved[st] = false;
    }

    nghiSaved    = false;
    kepMoSaved   = false;
    kepDongSaved = false;
  }

  // Clamps any requested target into the joint's safe soft
  // window [gocMin, gocMax] before sending PWM to the PCA9685.
  int clampToSoftLimit(uint8_t ch, int angle) const {
    if (ch >= NUM_JOINTS) return angle;
    if (angle < gocMin[ch]) return gocMin[ch];
    if (angle > gocMax[ch]) return gocMax[ch];
    return angle;
  }

  bool setLimit(uint8_t ch, int minDeg, int maxDeg) {
    if (ch >= NUM_JOINTS) return false;
    if (minDeg < HARD_MIN_DEG || maxDeg > HARD_MAX_DEG) return false;
    if (minDeg > maxDeg) return false;
    gocMin[ch] = minDeg;
    gocMax[ch] = maxDeg;
    return true;
  }

  // `markMin` / `markMax` let the operator lock the exact safe
  // end-stop after backing off 2-3 deg from mechanical binding during `NUDGE`.
  bool markMin(uint8_t ch, int curDeg) {
    if (ch >= NUM_JOINTS) return false;
    if (curDeg < HARD_MIN_DEG || curDeg > HARD_MAX_DEG) return false;
    if (curDeg > gocMax[ch]) return false;
    gocMin[ch] = curDeg;
    return true;
  }

  bool markMax(uint8_t ch, int curDeg) {
    if (ch >= NUM_JOINTS) return false;
    if (curDeg < HARD_MIN_DEG || curDeg > HARD_MAX_DEG) return false;
    if (curDeg < gocMin[ch]) return false;
    gocMax[ch] = curDeg;
    return true;
  }

  // Called by NUDGE when intentionally exploring 1-2 deg past soft limits
  bool expandLimitIfNeeded(uint8_t ch, int deg) {
    if (ch >= NUM_JOINTS) return false;
    if (deg < HARD_MIN_DEG || deg > HARD_MAX_DEG) return false;
    bool expanded = false;
    if (deg < gocMin[ch]) {
      gocMin[ch] = deg;
      expanded = true;
    }
    if (deg > gocMax[ch]) {
      gocMax[ch] = deg;
      expanded = true;
    }
    return expanded;
  }

  void saveNghi(int b, int s, int e) {
    NGHI[0]   = b;
    NGHI[1]   = s;
    NGHI[2]   = e;
    nghiSaved = true;
  }

  void saveKepMo(int angle) {
    KEP_MO     = angle;
    kepMoSaved = true;
  }

  void saveKepDong(int angle) {
    KEP_DONG     = angle;
    kepDongSaved = true;
  }

  // VERTICAL ALIGNMENT CHECK (TREN vs. DUOI):
  // When saving `TREN` (hover) and `DUOI` (pick/place) for a station, we compare
  // the Base angle recorded at both heights. If they differ by > BASE_ALIGN_WARN_DEG
  // (3 deg), the robot would descend at an angle and risk knocking the car off
  // the RFID antenna (~5 mm read tolerance through the 3 mm Formex deck).
  bool saveTren(uint8_t st, int b, int s, int e, bool* baseMismatchWarn = nullptr, int* baseDiffOut = nullptr) {
    if (st >= NUM_STATIONS) return false;
    DE[st]        = b;
    TREN[st][0]   = s;
    TREN[st][1]   = e;
    baseTren_[st] = b;
    trenSaved[st] = true;

    if (duoiSaved[st]) {
      int diff = abs(baseTren_[st] - baseDuoi_[st]);
      if (baseDiffOut) *baseDiffOut = diff;
      if (baseMismatchWarn) *baseMismatchWarn = (diff > BASE_ALIGN_WARN_DEG);
    } else {
      if (baseDiffOut) *baseDiffOut = 0;
      if (baseMismatchWarn) *baseMismatchWarn = false;
    }
    return true;
  }

  bool saveDuoi(uint8_t st, int b, int s, int e, bool* baseMismatchWarn = nullptr, int* baseDiffOut = nullptr) {
    if (st >= NUM_STATIONS) return false;
    DE[st]        = b;
    DUOI[st][0]   = s;
    DUOI[st][1]   = e;
    baseDuoi_[st] = b;
    duoiSaved[st] = true;

    if (trenSaved[st]) {
      int diff = abs(baseTren_[st] - baseDuoi_[st]);
      if (baseDiffOut) *baseDiffOut = diff;
      if (baseMismatchWarn) *baseMismatchWarn = (diff > BASE_ALIGN_WARN_DEG);
    } else {
      if (baseDiffOut) *baseDiffOut = 0;
      if (baseMismatchWarn) *baseMismatchWarn = false;
    }
    return true;
  }

  // --- Sync / Load Helpers (used by arm_teleop.py LOAD commands) ---
  bool loadKep(int mo, int dong, bool moSavedFlag = true, bool dongSavedFlag = true) {
    if (mo < HARD_MIN_DEG || mo > HARD_MAX_DEG) return false;
    if (dong < HARD_MIN_DEG || dong > HARD_MAX_DEG) return false;
    KEP_MO       = mo;
    KEP_DONG     = dong;
    kepMoSaved   = moSavedFlag;
    kepDongSaved = dongSavedFlag;
    return true;
  }

  bool loadNghi(int b, int s, int e, bool savedFlag = true) {
    if (!inHardBounds(b) || !inHardBounds(s) || !inHardBounds(e)) return false;
    NGHI[0]   = b;
    NGHI[1]   = s;
    NGHI[2]   = e;
    nghiSaved = savedFlag;
    return true;
  }

  bool loadTren(uint8_t st, int b, int s, int e, bool savedFlag = true) {
    if (st >= NUM_STATIONS) return false;
    if (!inHardBounds(b) || !inHardBounds(s) || !inHardBounds(e)) return false;
    DE[st]        = b;
    TREN[st][0]   = s;
    TREN[st][1]   = e;
    baseTren_[st] = b;
    trenSaved[st] = savedFlag;
    return true;
  }

  bool loadDuoi(uint8_t st, int b, int s, int e, bool savedFlag = true) {
    if (st >= NUM_STATIONS) return false;
    if (!inHardBounds(b) || !inHardBounds(s) || !inHardBounds(e)) return false;
    DE[st]        = b;
    DUOI[st][0]   = s;
    DUOI[st][1]   = e;
    baseDuoi_[st] = b;
    duoiSaved[st] = savedFlag;
    return true;
  }

  uint8_t trenMask() const {
    uint8_t m = 0;
    for (uint8_t i = 0; i < NUM_STATIONS; ++i) {
      if (trenSaved[i]) m |= (1U << i);
    }
    return m;
  }

  uint8_t duoiMask() const {
    uint8_t m = 0;
    for (uint8_t i = 0; i < NUM_STATIONS; ++i) {
      if (duoiSaved[i]) m |= (1U << i);
    }
    return m;
  }

  // PRE-FLIGHT READINESS INTERLOCK:
  // Before executing a 12-phase transfer (`TEST <from> <to>`), we verify that
  // every waypoint involved in the move (NGHI, KEP_MO, KEP_DONG, plus TREN and
  // DUOI for both source and destination stations) has been explicitly taught.
  // This prevents the arm from blindly driving to default {90,90,90} angles and
  // colliding with the diorama or RFID fixtures.
  bool canRunTest(uint8_t from, uint8_t to, Print& out) const {
    if (from >= NUM_STATIONS || to >= NUM_STATIONS) {
      out.println(F("[ERR] Station index must be 0..5."));
      return false;
    }
    bool ok = true;
    if (!nghiSaved) {
      out.println(F("[ERR] NGHI chua duoc luu (chay SAVE NGHI truoc)."));
      ok = false;
    }
    if (!kepMoSaved) {
      out.println(F("[ERR] KEP_MO chua duoc luu (chay SAVE KEP_MO truoc)."));
      ok = false;
    }
    if (!kepDongSaved) {
      out.println(F("[ERR] KEP_DONG chua duoc luu (chay SAVE KEP_DONG truoc)."));
      ok = false;
    }
    if (!trenSaved[from]) {
      out.print(F("[ERR] TREN[")); out.print(from); out.println(F("] chua duoc luu."));
      ok = false;
    }
    if (!duoiSaved[from]) {
      out.print(F("[ERR] DUOI[")); out.print(from); out.println(F("] chua duoc luu."));
      ok = false;
    }
    if (!trenSaved[to]) {
      out.print(F("[ERR] TREN[")); out.print(to); out.println(F("] chua duoc luu."));
      ok = false;
    }
    if (!duoiSaved[to]) {
      out.print(F("[ERR] DUOI[")); out.print(to); out.println(F("] chua duoc luu."));
      ok = false;
    }
    return ok;
  }

  // Machine-readable full calibration profile dump for arm_teleop.py JSON sync
  // PC BACKUP PROTOCOL:
  // Lines prefixed with `@` are structured telemetry parsed by `arm_teleop.py`
  // to persist RAM calibration into `calibration_profile.json` on the PC so
  // power-cycling the UNO R4 never loses taught station coordinates.
  void printProfileDump(Print& out) const {
    out.println(F("@PROFILE_BEGIN"));
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      out.print(F("@PROF LIMIT "));
      out.print(ch); out.print(' ');
      out.print(gocMin[ch]); out.print(' ');
      out.println(gocMax[ch]);
    }
    out.print(F("@PROF KEP "));
    out.print(KEP_MO); out.print(' ');
    out.print(KEP_DONG); out.print(' ');
    out.print(kepMoSaved ? 1 : 0); out.print(' ');
    out.println(kepDongSaved ? 1 : 0);

    out.print(F("@PROF NGHI "));
    out.print(NGHI[0]); out.print(' ');
    out.print(NGHI[1]); out.print(' ');
    out.print(NGHI[2]); out.print(' ');
    out.println(nghiSaved ? 1 : 0);

    for (uint8_t st = 0; st < NUM_STATIONS; ++st) {
      out.print(F("@PROF ST "));
      out.print(st); out.print(' ');
      out.print(DE[st]); out.print(' ');
      out.print(TREN[st][0]); out.print(' ');
      out.print(TREN[st][1]); out.print(' ');
      out.print(trenSaved[st] ? 1 : 0); out.print(' ');
      out.print(DUOI[st][0]); out.print(' ');
      out.print(DUOI[st][1]); out.print(' ');
      out.println(duoiSaved[st] ? 1 : 0);
    }
    out.println(F("@PROFILE_END"));
  }

  // Copy-paste-ready WeaveFlow ESP32 C++ configuration block
  // BRIDGE TO FINAL WEAVEFLOW ESP32 FIRMWARE:
  // Prints valid C++ arrays (`gocMin`, `gocMax`, `KEP_MO`, `KEP_DONG`, `DE`,
  // `TREN`, `DUOI`, `NGHI`) in the exact station order expected by the final
  // ESP32 Job Shop controller & Digital Twin Web Dashboard.
  void printWeaveFlowConfig(Print& out) const {
    out.println(F("// ============================================================================"));
    out.println(F("// WeaveFlow ESP32 Calibration Config (Raw PCA9685 Angles: 500-2400 us @ 50Hz)"));
    out.println(F("// Exported from WeaveFlow_ArmCalib (Arduino UNO R4 Minima)"));
    out.println(F("// ============================================================================"));
    out.println();

    out.println(F("// Order: { Base (CH0), Shoulder (CH1), Elbow (CH2), Gripper (CH3) }"));
    out.print(F("int gocMin[4] = { "));
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
      out.print(gocMin[i]);
      if (i + 1 < NUM_JOINTS) out.print(F(", "));
    }
    out.println(F(" };"));

    out.print(F("int gocMax[4] = { "));
    for (uint8_t i = 0; i < NUM_JOINTS; ++i) {
      out.print(gocMax[i]);
      if (i + 1 < NUM_JOINTS) out.print(F(", "));
    }
    out.println(F(" };"));
    out.println();

    out.print(F("int KEP_MO   = ")); out.print(KEP_MO);
    out.println(kepMoSaved ? F(";") : F("; // [UNSAVED]"));
    out.print(F("int KEP_DONG = ")); out.print(KEP_DONG);
    out.println(kepDongSaved ? F(";") : F("; // [UNSAVED]"));
    out.println();

    out.println(F("// Stations 0..5: INBOUND, PAINT, DOOR & GLASS, WHEELS, BUFFER, OUTBOUND"));
    out.print(F("int DE[6] = { "));
    for (uint8_t st = 0; st < NUM_STATIONS; ++st) {
      out.print(DE[st]);
      if (st + 1 < NUM_STATIONS) out.print(F(", "));
    }
    out.println(F(" };"));
    out.println();

    out.println(F("// { Shoulder, Elbow } safe-height above each station"));
    out.println(F("int TREN[6][2] = {"));
    for (uint8_t st = 0; st < NUM_STATIONS; ++st) {
      out.print(F("  { "));
      out.print(TREN[st][0]); out.print(F(", ")); out.print(TREN[st][1]);
      out.print(st + 1 < NUM_STATIONS ? F(" }, // ") : F(" }  // "));
      out.print(STATION_EXPORT_COMMENTS[st]);
      if (!trenSaved[st]) out.print(F(" [UNSAVED]"));
      out.println();
    }
    out.println(F("};"));
    out.println();

    out.println(F("// { Shoulder, Elbow } pick/place pose at each station"));
    out.println(F("int DUOI[6][2] = {"));
    for (uint8_t st = 0; st < NUM_STATIONS; ++st) {
      out.print(F("  { "));
      out.print(DUOI[st][0]); out.print(F(", ")); out.print(DUOI[st][1]);
      out.print(st + 1 < NUM_STATIONS ? F(" }, // ") : F(" }  // "));
      out.print(STATION_EXPORT_COMMENTS[st]);
      if (!duoiSaved[st]) out.print(F(" [UNSAVED]"));
      out.println();
    }
    out.println(F("};"));
    out.println();

    out.println(F("// { Base, Shoulder, Elbow } home/rest pose"));
    out.print(F("int NGHI[3] = { "));
    out.print(NGHI[0]); out.print(F(", "));
    out.print(NGHI[1]); out.print(F(", "));
    out.print(NGHI[2]);
    out.println(nghiSaved ? F(" };") : F(" }; // [UNSAVED]"));
    out.println(F("// ============================================================================"));
  }

private:
  int baseTren_[NUM_STATIONS];
  int baseDuoi_[NUM_STATIONS];

  static bool inHardBounds(int deg) {
    return (deg >= HARD_MIN_DEG && deg <= HARD_MAX_DEG);
  }
};

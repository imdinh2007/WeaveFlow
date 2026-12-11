#pragma once
#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <math.h>
#include <stdint.h>
#include "config.h"
#include "calib_store.h"

// ============================================================================
// WeaveFlow — PCA9685 Servo Driver Abstraction
// - Boot-safe detached initialization (setPWM(ch, 0, 0))
// - Exact 50 Hz / 27 MHz osc / 500-2400 us pulse mapping
// - Per-channel & global arming with staggered engagement
// - Soft-limit clamping + optional coupled Shoulder/Elbow linkage guard
// - Rate-limited jogging + smoothstep 20 ms interpolation with instant E-STOP
// ============================================================================

using EstopCheckFn = bool (*)();

class ServoDriver {
public:
  ServoDriver()
    : pwm_(PCA9685_I2C_ADDR),
      armedMask_(0),
      pcaDetected_(false) {
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      curAngle_[ch]  = static_cast<float>(DEFAULT_POSE[ch]);
      lastJogMs_[ch] = 0;
    }
  }

  // Initialize I2C + PCA9685 and guarantee all channels start DETACHED (PWM=0).
  // Returns true if PCA9685 responded at PCA9685_I2C_ADDR.
  bool initDetached() {
    Wire.begin();

    Wire.beginTransmission(PCA9685_I2C_ADDR);
    pcaDetected_ = (Wire.endTransmission() == 0);

    if (pcaDetected_) {
      pwm_.begin();
      pwm_.setOscillatorFrequency(PCA9685_OSC_FREQ);
      pwm_.setPWMFreq(PCA9685_PWM_FREQ);
      delay(10);
    }

    // Mandatory boot safety invariant: cut PWM on all 4 channels
    estopDetachAll();
    return pcaDetected_;
  }

  bool isPcaDetected() const { return pcaDetected_; }
  uint8_t armedMask() const { return armedMask_; }
  bool isAnyArmed() const { return armedMask_ != 0; }
  bool isAllArmed() const { return (armedMask_ & 0x0F) == 0x0F; }
  bool isChannelArmed(uint8_t ch) const {
    return (ch < NUM_JOINTS) && ((armedMask_ & (1U << ch)) != 0);
  }

  int currentAngleInt(uint8_t ch) const {
    if (ch >= NUM_JOINTS) return 90;
    return static_cast<int>(lroundf(curAngle_[ch]));
  }

  float currentAngleFloat(uint8_t ch) const {
    if (ch >= NUM_JOINTS) return 90.0f;
    return curAngle_[ch];
  }

  // Convert raw angle [0..180 deg] to pulse width [500..2400 us]
  static uint16_t angleToMicros(float deg) {
    if (deg < 0.0f)   deg = 0.0f;
    if (deg > 180.0f) deg = 180.0f;
    float us = static_cast<float>(SERVO_US_MIN) +
               (deg / 180.0f) * static_cast<float>(SERVO_US_MAX - SERVO_US_MIN);
    return static_cast<uint16_t>(lroundf(us));
  }

  // Optional coupled Shoulder (CH 1) + Elbow (CH 2) acrylic linkage safety guard
  static bool checkCoupledGuard(int shoulderDeg, int elbowDeg, Print* errOut = nullptr) {
    if (!COUPLED_GUARD_ENABLED) return true;
    int sum  = shoulderDeg + elbowDeg;
    int diff = shoulderDeg - elbowDeg;
    if (sum < COUPLED_SUM_MIN || sum > COUPLED_SUM_MAX ||
        diff < COUPLED_DIFF_MIN || diff > COUPLED_DIFF_MAX) {
      if (errOut) {
        errOut->print(F("[SAFETY] Coupled Shoulder+Elbow guard blocked (S="));
        errOut->print(shoulderDeg);
        errOut->print(F(", E="));
        errOut->print(elbowDeg);
        errOut->print(F(", sum="));
        errOut->print(sum);
        errOut->print(F(", diff="));
        errOut->print(diff);
        errOut->println(F(")."));
      }
      return false;
    }
    return true;
  }

  // Immediate E-STOP: cut PWM on all 4 channels via setPWM(ch, 0, 0)
  void estopDetachAll() {
    if (pcaDetected_) {
      for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
        pwm_.setPWM(ch, 0, 0);
      }
    }
    armedMask_ = 0;
  }

  // Detach a single channel safely
  bool disarmChannel(uint8_t ch) {
    if (ch >= NUM_JOINTS) return false;
    if (pcaDetected_) {
      pwm_.setPWM(ch, 0, 0);
    }
    armedMask_ &= static_cast<uint8_t>(~(1U << ch));
    return true;
  }

  // Arm a single channel (optionally specifying initial target angle)
  bool armChannel(uint8_t ch, const CalibStore& store, bool hasAngle, int angleDeg, Print& out) {
    if (ch >= NUM_JOINTS) {
      out.println(F("[ERR] Channel must be 0..3."));
      return false;
    }
    if (!pcaDetected_ && !initDetached()) {
      out.println(F("[ERR] PCA9685 khong phan hoi tai I2C 0x40! Kiem tra day VCC(5V)/GND/SDA(A4)/SCL(A5)."));
      return false;
    }

    int target = hasAngle ? angleDeg : currentAngleInt(ch);
    target = store.clampToSoftLimit(ch, target);
    if (target < HARD_MIN_DEG) target = HARD_MIN_DEG;
    if (target > HARD_MAX_DEG) target = HARD_MAX_DEG;

    // Validate coupled guard if the partner linkage servo is already armed
    if (ch == CH_SHOULDER && isChannelArmed(CH_ELBOW)) {
      if (!checkCoupledGuard(target, currentAngleInt(CH_ELBOW), &out)) return false;
    } else if (ch == CH_ELBOW && isChannelArmed(CH_SHOULDER)) {
      if (!checkCoupledGuard(currentAngleInt(CH_SHOULDER), target, &out)) return false;
    }

    armedMask_ |= static_cast<uint8_t>(1U << ch);
    writeAngleClamped(ch, static_cast<float>(target), store);
    return true;
  }

  // Arm all 4 channels at their current clamped targets with brief staggered engagement
  bool armServos(const CalibStore& store, Print& out, EstopCheckFn estopCheck) {
    if (!pcaDetected_ && !initDetached()) {
      out.println(F("[ERR] PCA9685 khong phan hoi tai I2C 0x40! Kiem tra day VCC(5V)/GND/SDA(A4)/SCL(A5)."));
      return false;
    }

    int clamped[NUM_JOINTS];
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      clamped[ch] = store.clampToSoftLimit(ch, currentAngleInt(ch));
    }

    if (!checkCoupledGuard(clamped[CH_SHOULDER], clamped[CH_ELBOW], &out)) {
      return false;
    }

    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      if (estopCheck && estopCheck()) {
        estopDetachAll();
        out.println(F("[ESTOP] Aborted during ARM sequence! All channels DETACHED."));
        return false;
      }
      armedMask_ |= static_cast<uint8_t>(1U << ch);
      writeAngleClamped(ch, static_cast<float>(clamped[ch]), store);

      if (ch + 1 < NUM_JOINTS) {
        uint32_t t0 = millis();
        while (millis() - t0 < ARM_STAGGER_MS) {
          if (estopCheck && estopCheck()) {
            estopDetachAll();
            out.println(F("[ESTOP] Aborted during ARM sequence! All channels DETACHED."));
            return false;
          }
        }
      }
    }
    return true;
  }

  // Write a single channel clamped to soft & hard bounds. Returns false if blocked.
  bool writeAngleClamped(uint8_t ch, float deg, const CalibStore& store, Print* errOut = nullptr) {
    if (ch >= NUM_JOINTS || !isChannelArmed(ch)) return false;

    float lo = static_cast<float>(max(store.gocMin[ch], HARD_MIN_DEG));
    float hi = static_cast<float>(min(store.gocMax[ch], HARD_MAX_DEG));
    if (deg < lo) deg = lo;
    if (deg > hi) deg = hi;

    if (COUPLED_GUARD_ENABLED && isChannelArmed(CH_SHOULDER) && isChannelArmed(CH_ELBOW)) {
      int s = (ch == CH_SHOULDER) ? static_cast<int>(lroundf(deg)) : currentAngleInt(CH_SHOULDER);
      int e = (ch == CH_ELBOW)    ? static_cast<int>(lroundf(deg)) : currentAngleInt(CH_ELBOW);
      if (!checkCoupledGuard(s, e, errOut)) return false;
    }

    uint16_t us = angleToMicros(deg);
    pwm_.writeMicroseconds(ch, us);
    curAngle_[ch] = deg;
    return true;
  }

  // Rate-limited single-channel keyboard jog.
  // INVERT[ch] flips ONLY logicalDir (+1 / -1); stored angle remains raw PCA9685 deg.
  bool jogChannel(uint8_t ch, int logicalDir, int stepDeg, const CalibStore& store, Print& out) {
    if (ch >= NUM_JOINTS) return false;
    if (!isChannelArmed(ch)) {
      out.print(F("[ERR] CH ")); out.print(ch);
      out.println(F(" chua ARM! Nhan 'g' hoac chay 'ARM <ch>' truoc."));
      return false;
    }

    uint32_t now = millis();
    if (now - lastJogMs_[ch] < JOG_MIN_INTERVAL_MS) {
      return false; // Rate-limit rapid key repeat
    }
    lastJogMs_[ch] = now;

    int signedDir = INVERT[ch] ? -logicalDir : logicalDir;
    int cur       = currentAngleInt(ch);
    int desired   = cur + signedDir * stepDeg;
    int clamped   = store.clampToSoftLimit(ch, desired);

    if (clamped == cur && desired != cur) {
      out.print(F("[LIMIT] CH ")); out.print(ch);
      out.print(F(" cham gioi han mem ["));
      out.print(store.gocMin[ch]); out.print(F("..")); out.print(store.gocMax[ch]);
      out.println(F("]. Dung 'NUDGE <ch> +-1' de mo rong an toan."));
      return false;
    }

    if (!writeAngleClamped(ch, static_cast<float>(clamped), store, &out)) {
      return false;
    }
    return true;
  }

  // Carefully nudge 1-2 deg to discover acrylic mechanical end-stops.
  // Auto-expands soft limit within [HARD_MIN_DEG, HARD_MAX_DEG].
  bool nudgeChannel(uint8_t ch, int delta, CalibStore& store, Print& out) {
    if (ch >= NUM_JOINTS) {
      out.println(F("[ERR] Channel must be 0..3."));
      return false;
    }
    if (!isChannelArmed(ch)) {
      out.print(F("[ERR] CH ")); out.print(ch);
      out.println(F(" chua ARM! Chay 'ARM <ch>' hoac 'g' truoc khi NUDGE."));
      return false;
    }
    if (delta == 0 || abs(delta) > NUDGE_MAX_DELTA_DEG) {
      out.print(F("[ERR] NUDGE chi cho phep delta trong [-"));
      out.print(NUDGE_MAX_DELTA_DEG);
      out.print(F("..+"));
      out.print(NUDGE_MAX_DELTA_DEG);
      out.println(F("] do (khac 0)."));
      return false;
    }

    int nextDeg = currentAngleInt(ch) + delta;
    if (nextDeg < HARD_MIN_DEG || nextDeg > HARD_MAX_DEG) {
      out.print(F("[SAFETY] Cham gioi han cung SG90 ["));
      out.print(HARD_MIN_DEG); out.print(F("..")); out.print(HARD_MAX_DEG);
      out.println(F("]."));
      return false;
    }

    if (COUPLED_GUARD_ENABLED && isChannelArmed(CH_SHOULDER) && isChannelArmed(CH_ELBOW)) {
      int s = (ch == CH_SHOULDER) ? nextDeg : currentAngleInt(CH_SHOULDER);
      int e = (ch == CH_ELBOW)    ? nextDeg : currentAngleInt(CH_ELBOW);
      if (!checkCoupledGuard(s, e, &out)) return false;
    }

    bool expanded = store.expandLimitIfNeeded(ch, nextDeg);
    if (!writeAngleClamped(ch, static_cast<float>(nextDeg), store, &out)) {
      return false;
    }

    if (expanded) {
      out.print(F("[LIMIT EXPANDED] CH ")); out.print(ch);
      out.print(F(" -> [")); out.print(store.gocMin[ch]);
      out.print(F("..")); out.print(store.gocMax[ch]);
      out.println(F("] (dung 'MARK MIN/MAX <ch>' de chot lai sau khi lui bien an toan)."));
    }
    return true;
  }

  // Smoothstep multi-joint interpolation (s = f*f*(3 - 2*f), 20 ms update).
  // Polls estopCheck continuously inside the loop so Space/x/! aborts immediately.
  bool moveSmooth(const float targetAngles[NUM_JOINTS],
                  uint8_t moveMask,
                  uint16_t durationMs,
                  const CalibStore& store,
                  EstopCheckFn estopCheck,
                  Print& out) {
    // Check that all requested channels are armed
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      if ((moveMask & (1U << ch)) && !isChannelArmed(ch)) {
        out.print(F("[ERR] CH ")); out.print(ch);
        out.println(F(" chua ARM! Khong the chay moveSmooth."));
        return false;
      }
    }

    float start[NUM_JOINTS];
    float goal[NUM_JOINTS];
    for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
      start[ch] = curAngle_[ch];
      if (moveMask & (1U << ch)) {
        goal[ch] = static_cast<float>(store.clampToSoftLimit(ch, static_cast<int>(lroundf(targetAngles[ch]))));
      } else {
        goal[ch] = curAngle_[ch];
      }
    }

    // Pre-check coupled guard at destination
    if (COUPLED_GUARD_ENABLED && isChannelArmed(CH_SHOULDER) && isChannelArmed(CH_ELBOW)) {
      if (!checkCoupledGuard(static_cast<int>(lroundf(goal[CH_SHOULDER])),
                             static_cast<int>(lroundf(goal[CH_ELBOW])), &out)) {
        return false;
      }
    }

    if (durationMs < SMOOTH_STEP_MS) {
      durationMs = SMOOTH_STEP_MS;
    }

    uint32_t tStart = millis();
    uint32_t tLastStep = tStart;

    while (true) {
      if (estopCheck && estopCheck()) {
        estopDetachAll();
        out.println(F("[ESTOP] Motion aborted mid-move! All channels DETACHED."));
        return false;
      }

      uint32_t now = millis();
      uint32_t elapsed = now - tStart;

      if (elapsed >= durationMs) {
        // Final exact target step (coupled guard already verified for goal pair)
        for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
          if (moveMask & (1U << ch)) {
            writeClampedHardware_(ch, goal[ch], store);
          }
        }
        return true;
      }

      if (now - tLastStep >= SMOOTH_STEP_MS) {
        tLastStep = now;
        float f = static_cast<float>(elapsed) / static_cast<float>(durationMs);
        if (f < 0.0f) f = 0.0f;
        if (f > 1.0f) f = 1.0f;
        float s = f * f * (3.0f - 2.0f * f);

        float nextPos[NUM_JOINTS];
        for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
          nextPos[ch] = (moveMask & (1U << ch))
            ? (start[ch] + (goal[ch] - start[ch]) * s)
            : curAngle_[ch];
        }

        if (COUPLED_GUARD_ENABLED && isChannelArmed(CH_SHOULDER) && isChannelArmed(CH_ELBOW)) {
          if (!checkCoupledGuard(static_cast<int>(lroundf(nextPos[CH_SHOULDER])),
                                 static_cast<int>(lroundf(nextPos[CH_ELBOW])), &out)) {
            estopDetachAll();
            out.println(F("[SAFETY] Motion aborted by coupled linkage guard! All channels DETACHED."));
            return false;
          }
        }

        for (uint8_t ch = 0; ch < NUM_JOINTS; ++ch) {
          if (moveMask & (1U << ch)) {
            writeClampedHardware_(ch, nextPos[ch], store);
          }
        }
      }
    }
  }

  // Dwell helper (e.g., Phase 5 grip settle) with continuous E-STOP polling
  bool dwellWithEstop(uint16_t durationMs, EstopCheckFn estopCheck, Print& out) {
    uint32_t tStart = millis();
    while (millis() - tStart < durationMs) {
      if (estopCheck && estopCheck()) {
        estopDetachAll();
        out.println(F("[ESTOP] Motion aborted during dwell! All channels DETACHED."));
        return false;
      }
    }
    return true;
  }

  // Clamp cached current angles after a soft-limit shrink (and re-write if armed)
  void enforceLimitsAfterUpdate(uint8_t ch, const CalibStore& store) {
    if (ch >= NUM_JOINTS) return;
    int clamped = store.clampToSoftLimit(ch, currentAngleInt(ch));
    curAngle_[ch] = static_cast<float>(clamped);
    if (isChannelArmed(ch)) {
      writeAngleClamped(ch, curAngle_[ch], store);
    }
  }

private:
  void writeClampedHardware_(uint8_t ch, float deg, const CalibStore& store) {
    if (ch >= NUM_JOINTS || !isChannelArmed(ch)) return;
    float lo = static_cast<float>(max(store.gocMin[ch], HARD_MIN_DEG));
    float hi = static_cast<float>(min(store.gocMax[ch], HARD_MAX_DEG));
    if (deg < lo) deg = lo;
    if (deg > hi) deg = hi;
    pwm_.writeMicroseconds(ch, angleToMicros(deg));
    curAngle_[ch] = deg;
  }

  Adafruit_PWMServoDriver pwm_;
  uint8_t  armedMask_;
  bool     pcaDetected_;
  float    curAngle_[NUM_JOINTS];
  uint32_t lastJogMs_[NUM_JOINTS];
};

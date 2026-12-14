/**
 * @file Crossing.h
 * @brief Hardware-independent grade-crossing controller (gates, lamps, bell).
 *
 * The controller is a pure state machine: it is told the time and the
 * requests, and it exposes the *desired* state of every output. It never
 * touches a pin, so it can be unit-tested on a PC (`pio test -e native`).
 * The sketch (src/main.cpp) copies those outputs onto the real hardware.
 *
 * Sequence:
 * @verbatim
 *   OPEN --close--> WARNING --timer--> LOWERING --done--> CLOSED
 *   CLOSED/LOWERING --open--> RAISING --done--> OPEN
 *   WARNING --open--> OPEN           (gates never moved)
 *   RAISING --close--> LOWERING      (another train while the gates rise)
 * @endverbatim
 *
 * Lamps flash from the start of WARNING until the gates are fully up again.
 * The bell starts with the lamps and stops either when the gates reach the
 * bottom (BellMode::WarningOnly) or when they start to rise (Continuous).
 */
#ifndef CROSSING_H
#define CROSSING_H

#include <stdint.h>
#include "CrossingConfig.h"

namespace crossing {

constexpr uint8_t  kNumGates   = 2;
constexpr uint8_t  kGateSteps  = CROSSING_GATE_STEPS;
constexpr uint32_t kWarningMs  = CROSSING_WARNING_MS;
constexpr uint32_t kLowerStepMs = CROSSING_GATE_LOWER_MS / CROSSING_GATE_STEPS;
constexpr uint32_t kRaiseStepMs = CROSSING_GATE_RAISE_MS / CROSSING_GATE_STEPS;
constexpr uint32_t kSettleMs   = CROSSING_SERVO_SETTLE_MS;

static_assert(kGateSteps > 0 && kGateSteps <= 255, "CROSSING_GATE_STEPS must be 1..255");
static_assert(kLowerStepMs > 0 && kRaiseStepMs > 0, "gate travel time must be >= CROSSING_GATE_STEPS ms");

enum class BellMode : uint8_t {
  WarningOnly = CROSSING_BELL_MODE_WARNING,
  Continuous  = CROSSING_BELL_MODE_CONTINUOUS,
};

/// User-configurable settings, as stored in EEPROM and edited via the CDI.
struct Settings {
  uint8_t  openAngle[kNumGates];    ///< degrees, 0..CROSSING_MAX_ANGLE
  uint8_t  closedAngle[kNumGates];  ///< degrees, 0..CROSSING_MAX_ANGLE
  BellMode bellMode;
  uint16_t flashFpm;                ///< flashes per minute per lamp

  /// Factory defaults.
  static Settings defaults();

  /// Replace every out-of-range field with its factory default.
  void sanitize();

  /// Time between lamp toggles. One flash per lamp is one full A/B cycle,
  /// i.e. two toggles, so interval = 30000 / fpm  (60 fpm -> 500 ms).
  uint16_t flashIntervalMs() const { return (uint16_t)(30000UL / flashFpm); }

  /// True if any gate angle differs from @p other.
  bool anglesDiffer(const Settings& other) const;
};

/// Convert a servo angle in degrees to a pulse width in microseconds, exactly
/// as Arduino's Servo::write() does with the default pulse range.
uint16_t angleToMicros(uint8_t degrees);

class Controller {
 public:
  enum class State : uint8_t { Open, Warning, Lowering, Closed, Raising };

  /// Start with the gates open. Servos are made active so they snap to the
  /// open position (their real position is unknown at power-up).
  void begin(const Settings& s, uint32_t now);

  /// Queue a request; it is acted on by the next update(). A later request
  /// replaces an earlier one that has not been handled yet.
  void requestClose() { request_ = Request::Close; }
  void requestOpen()  { request_ = Request::Open; }

  /// Advance the state machine. Call as often as possible from loop().
  void update(uint32_t now);

  /// Install new settings (e.g. after a configuration write). Takes effect
  /// immediately; if the gates are at rest and an angle changed, the servos
  /// are re-activated so they move to the new angle (live tuning).
  void applySettings(const Settings& s, uint32_t now);

  // ---- Desired outputs ----
  State    state()        const { return state_; }
  uint8_t  gatePos()      const { return gatePos_; }   ///< 0 = open .. kGateSteps = closed
  bool     lampsOn()      const { return flashing_; }
  bool     lampPhase()    const { return flashPhase_; } ///< false: lamp A lit, true: lamp B lit
  bool     bellOn()       const { return bell_; }
  bool     servosActive() const { return servosActive_; }
  /// Pulse width for @p gate (0 or 1) at the current gate position.
  uint16_t servoMicros(uint8_t gate) const;
  const Settings& settings() const { return settings_; }

 private:
  enum class Request : uint8_t { None, Close, Open };

  void enter(State s, uint32_t now);
  void handleRequest(uint32_t now);
  void runState(uint32_t now);
  void runFlasher(uint32_t now);
  void runServoIdle(uint32_t now);
  bool stepToward(uint8_t target, uint32_t interval, uint32_t now);
  void startFlashing(uint32_t now);
  void finishOpen(uint32_t now);
  void activateServos(uint32_t now);
  bool atRest() const { return state_ == State::Open || state_ == State::Closed; }

  Settings settings_ = Settings::defaults();
  uint16_t flashIntervalMs_ = 500;
  State    state_   = State::Open;
  Request  request_ = Request::None;
  uint8_t  gatePos_ = 0;
  bool     flashing_ = false;
  bool     flashPhase_ = false;
  bool     bell_ = false;
  bool     servosActive_ = false;
  uint32_t stateStart_ = 0;
  uint32_t lastStep_ = 0;
  uint32_t lastFlash_ = 0;
  uint32_t servoIdleSince_ = 0;
};

}  // namespace crossing

#endif // CROSSING_H

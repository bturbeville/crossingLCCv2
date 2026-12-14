/**
 * @file Crossing.cpp
 * @brief Implementation of the hardware-independent crossing controller.
 */
#include "Crossing.h"

namespace crossing {

// ---------------------------------------------------------------- Settings --

Settings Settings::defaults() {
  Settings s;
  s.openAngle[0]   = CROSSING_DEF_G1_OPEN_ANGLE;
  s.closedAngle[0] = CROSSING_DEF_G1_CLOSED_ANGLE;
  s.openAngle[1]   = CROSSING_DEF_G2_OPEN_ANGLE;
  s.closedAngle[1] = CROSSING_DEF_G2_CLOSED_ANGLE;
  s.bellMode       = static_cast<BellMode>(CROSSING_DEF_BELL_MODE);
  s.flashFpm       = CROSSING_DEF_FLASH_FPM;
  return s;
}

void Settings::sanitize() {
  const Settings d = defaults();
  for (uint8_t g = 0; g < kNumGates; g++) {
    if (openAngle[g]   > CROSSING_MAX_ANGLE) openAngle[g]   = d.openAngle[g];
    if (closedAngle[g] > CROSSING_MAX_ANGLE) closedAngle[g] = d.closedAngle[g];
  }
  if (static_cast<uint8_t>(bellMode) > CROSSING_BELL_MODE_CONTINUOUS) bellMode = d.bellMode;
  if (flashFpm < CROSSING_MIN_FLASH_FPM || flashFpm > CROSSING_MAX_FLASH_FPM) flashFpm = d.flashFpm;
}

bool Settings::anglesDiffer(const Settings& o) const {
  for (uint8_t g = 0; g < kNumGates; g++) {
    if (openAngle[g] != o.openAngle[g] || closedAngle[g] != o.closedAngle[g]) return true;
  }
  return false;
}

uint16_t angleToMicros(uint8_t deg) {
  if (deg > CROSSING_MAX_ANGLE) deg = CROSSING_MAX_ANGLE;
  // Same integer arithmetic as Arduino's map(deg, 0, 180, 544, 2400).
  return (uint16_t)((uint32_t)deg * (CROSSING_SERVO_MAX_US - CROSSING_SERVO_MIN_US)
                    / CROSSING_MAX_ANGLE + CROSSING_SERVO_MIN_US);
}

// -------------------------------------------------------------- Controller --

void Controller::begin(const Settings& s, uint32_t now) {
  settings_ = s;
  settings_.sanitize();
  flashIntervalMs_ = settings_.flashIntervalMs();
  request_    = Request::None;
  gatePos_    = 0;
  flashing_   = false;
  flashPhase_ = false;
  bell_       = false;
  activateServos(now);
  enter(State::Open, now);
}

void Controller::applySettings(const Settings& s, uint32_t now) {
  Settings next = s;
  next.sanitize();
  const bool anglesChanged = next.anglesDiffer(settings_);
  settings_ = next;
  flashIntervalMs_ = settings_.flashIntervalMs();

  // Gates at rest: move straight to the new angle so it can be tuned live.
  // (While moving, the new angles are picked up on the next step anyway.)
  if (anglesChanged && atRest()) activateServos(now);

  // In warning-only mode the bell must not ring once the gates are down.
  if (settings_.bellMode == BellMode::WarningOnly && state_ == State::Closed) bell_ = false;
}

uint16_t Controller::servoMicros(uint8_t gate) const {
  const int32_t from = angleToMicros(settings_.openAngle[gate]);
  const int32_t to   = angleToMicros(settings_.closedAngle[gate]);
  // Interpolate in microseconds rather than whole degrees: a 45 degree throw
  // then moves in 100 small steps instead of 45 visible 1-degree jerks.
  return (uint16_t)(from + (to - from) * (int32_t)gatePos_ / kGateSteps);
}

void Controller::update(uint32_t now) {
  handleRequest(now);
  runState(now);
  runFlasher(now);
  runServoIdle(now);
}

// ---- internals ----

void Controller::enter(State s, uint32_t now) {
  state_      = s;
  stateStart_ = now;
  lastStep_   = now;
}

void Controller::activateServos(uint32_t now) {
  servosActive_   = true;
  servoIdleSince_ = now;   // only counts once the gates are at rest
}

void Controller::startFlashing(uint32_t now) {
  if (flashing_) return;
  flashing_   = true;
  flashPhase_ = false;
  lastFlash_  = now;
}

void Controller::finishOpen(uint32_t now) {
  flashing_   = false;
  flashPhase_ = false;
  bell_       = false;
  servoIdleSince_ = now;
  enter(State::Open, now);
}

void Controller::handleRequest(uint32_t now) {
  const Request r = request_;
  if (r == Request::None) return;
  request_ = Request::None;

  if (r == Request::Close) {
    switch (state_) {
      case State::Open:                 // train approaching: warn first
        startFlashing(now);
        bell_ = true;
        enter(State::Warning, now);
        break;
      case State::Raising:              // another train while rising: go back down
        bell_ = true;
        activateServos(now);
        enter(State::Lowering, now);
        break;
      default:                          // already warning, lowering or closed
        break;
    }
  } else {  // Request::Open
    switch (state_) {
      case State::Warning:              // gates never moved
        finishOpen(now);
        break;
      case State::Lowering:
      case State::Closed:
        bell_ = false;
        activateServos(now);
        enter(State::Raising, now);
        break;
      default:                          // already open or raising
        break;
    }
  }
}

void Controller::runState(uint32_t now) {
  switch (state_) {
    case State::Warning:
      if (now - stateStart_ >= kWarningMs) {
        activateServos(now);
        enter(State::Lowering, now);
      }
      break;

    case State::Lowering:
      if (stepToward(kGateSteps, kLowerStepMs, now)) {
        if (settings_.bellMode == BellMode::WarningOnly) bell_ = false;
        servoIdleSince_ = now;
        enter(State::Closed, now);
      }
      break;

    case State::Raising:
      if (stepToward(0, kRaiseStepMs, now)) finishOpen(now);  // lamps flash until fully up
      break;

    default:
      break;
  }
}

// Move gatePos_ one step toward target once per interval. The schedule is
// advanced by exactly one interval per step, so a brief stall in loop()
// (e.g. a CAN transmit) is caught up and the total travel time stays
// accurate. After a long stall it resynchronises instead of racing.
// Returns true once the target has been reached.
bool Controller::stepToward(uint8_t target, uint32_t interval, uint32_t now) {
  if (gatePos_ == target) return true;
  if (now - lastStep_ >= interval) {
    lastStep_ += interval;
    if (now - lastStep_ >= interval) lastStep_ = now;
    gatePos_ += (target > gatePos_) ? 1 : -1;
  }
  return gatePos_ == target;
}

void Controller::runFlasher(uint32_t now) {
  if (!flashing_ || now - lastFlash_ < flashIntervalMs_) return;
  lastFlash_ += flashIntervalMs_;                              // steady rate despite jitter
  if (now - lastFlash_ >= flashIntervalMs_) lastFlash_ = now;  // resync after a long stall
  flashPhase_ = !flashPhase_;
}

void Controller::runServoIdle(uint32_t now) {
#if CROSSING_DETACH_WHEN_IDLE
  if (servosActive_ && atRest() && now - servoIdleSince_ >= kSettleMs) servosActive_ = false;
#else
  (void)now;
#endif
}

}  // namespace crossing

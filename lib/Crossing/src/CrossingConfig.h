/**
 * @file CrossingConfig.h
 * @brief Compile-time defaults, limits and timing for the crossing controller.
 *
 * These are plain macros (not constexpr) because main.cpp stringifies several
 * of them into the CDI XML, so the limits shown in JMRI always match the
 * limits the firmware enforces.
 *
 * Any value wrapped in #ifndef can be overridden from platformio.ini, e.g.
 *     build_flags = -DCROSSING_GATE_LOWER_MS=6000UL
 */
#ifndef CROSSING_CONFIG_H
#define CROSSING_CONFIG_H

// ---- Factory defaults for the user (CDI) settings --------------------------
// Written to EEPROM on a factory reset, and substituted for any out-of-range
// value found in EEPROM (e.g. on a node upgraded from firmware v0.2).
#define CROSSING_DEF_G1_OPEN_ANGLE     0
#define CROSSING_DEF_G1_CLOSED_ANGLE  45
#define CROSSING_DEF_G2_OPEN_ANGLE     0
#define CROSSING_DEF_G2_CLOSED_ANGLE  45
#define CROSSING_BELL_MODE_WARNING     0   ///< bell stops when the gates are fully down
#define CROSSING_BELL_MODE_CONTINUOUS  1   ///< bell rings until the gates start to rise
#define CROSSING_DEF_BELL_MODE         CROSSING_BELL_MODE_WARNING
#define CROSSING_DEF_FLASH_FPM        60   ///< flashes per minute, per lamp

// ---- Limits ----------------------------------------------------------------
#define CROSSING_MAX_ANGLE           180
#define CROSSING_MIN_FLASH_FPM        20
#define CROSSING_MAX_FLASH_FPM       120

// ---- Timing (milliseconds) -------------------------------------------------
#ifndef CROSSING_WARNING_MS
#define CROSSING_WARNING_MS        500UL   ///< lights + bell before the gates start down
#endif
#ifndef CROSSING_GATE_LOWER_MS
#define CROSSING_GATE_LOWER_MS    4000UL   ///< full travel time, open -> closed
#endif
#ifndef CROSSING_GATE_RAISE_MS
#define CROSSING_GATE_RAISE_MS    3000UL   ///< full travel time, closed -> open
#endif
#ifndef CROSSING_SERVO_SETTLE_MS
#define CROSSING_SERVO_SETTLE_MS   500UL   ///< keep pulsing this long after a move ends
#endif

// ---- Behaviour -------------------------------------------------------------
#ifndef CROSSING_DETACH_WHEN_IDLE
#define CROSSING_DETACH_WHEN_IDLE      1   ///< 1 = stop servo pulses at rest (stops jitter/hum)
#endif
#ifndef CROSSING_GATE_STEPS
#define CROSSING_GATE_STEPS          100   ///< travel resolution: 0 = open, STEPS = closed
#endif

// ---- Servo pulse range -----------------------------------------------------
// Must match the Arduino Servo library defaults used by Servo::attach(pin),
// so an angle maps to exactly the same pulse width it did with Servo::write().
#define CROSSING_SERVO_MIN_US        544
#define CROSSING_SERVO_MAX_US       2400

#endif // CROSSING_CONFIG_H

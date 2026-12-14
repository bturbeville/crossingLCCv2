// Unit tests for lib/Crossing. Run on a PC with:   pio test -e native
#include <unity.h>
#include <Crossing.h>

using namespace crossing;
using State = Controller::State;

static Controller c;
static uint32_t t;   // simulated millis()

// Advance simulated time by ms, calling update() every `tick` ms.
static void run(uint32_t ms, uint32_t tick = 1) {
  for (uint32_t end = t + ms; t != end;) {
    const uint32_t step = (end - t < tick) ? (end - t) : tick;
    t += step;
    c.update(t);
  }
}

// Run until the state changes (or a timeout) and return elapsed ms.
static uint32_t runUntil(State s, uint32_t tick = 1, uint32_t limit = 20000) {
  const uint32_t start = t;
  while (c.state() != s && t - start < limit) run(tick, tick);
  return t - start;
}

static void startAt(uint32_t now, Settings s = Settings::defaults()) {
  c = Controller();
  t = now;
  c.begin(s, t);
}

void setUp() { startAt(1000); }
void tearDown() {}

// ---------------------------------------------------------------- Settings --

void test_angle_to_micros_matches_servo_write() {
  // Arduino Servo::write(a) == writeMicroseconds(map(a, 0, 180, 544, 2400))
  TEST_ASSERT_EQUAL_UINT16(544,  angleToMicros(0));
  TEST_ASSERT_EQUAL_UINT16(1008, angleToMicros(45));
  TEST_ASSERT_EQUAL_UINT16(1472, angleToMicros(90));
  TEST_ASSERT_EQUAL_UINT16(2400, angleToMicros(180));
  TEST_ASSERT_EQUAL_UINT16(2400, angleToMicros(250));   // clamped
}

void test_sanitize_replaces_out_of_range_values() {
  Settings s;
  s.openAngle[0] = 181; s.closedAngle[0] = 255;
  s.openAngle[1] = 10;  s.closedAngle[1] = 180;
  s.bellMode = static_cast<BellMode>(7);
  s.flashFpm = 0xFFFF;   // blank EEPROM
  s.sanitize();
  TEST_ASSERT_EQUAL_UINT8(CROSSING_DEF_G1_OPEN_ANGLE,   s.openAngle[0]);
  TEST_ASSERT_EQUAL_UINT8(CROSSING_DEF_G1_CLOSED_ANGLE, s.closedAngle[0]);
  TEST_ASSERT_EQUAL_UINT8(10,  s.openAngle[1]);
  TEST_ASSERT_EQUAL_UINT8(180, s.closedAngle[1]);
  TEST_ASSERT_EQUAL(BellMode::WarningOnly, s.bellMode);
  TEST_ASSERT_EQUAL_UINT16(CROSSING_DEF_FLASH_FPM, s.flashFpm);

  s.flashFpm = CROSSING_MIN_FLASH_FPM - 1; s.sanitize();
  TEST_ASSERT_EQUAL_UINT16(CROSSING_DEF_FLASH_FPM, s.flashFpm);
  s.flashFpm = CROSSING_MAX_FLASH_FPM; s.sanitize();
  TEST_ASSERT_EQUAL_UINT16(CROSSING_MAX_FLASH_FPM, s.flashFpm);
}

void test_flash_interval() {
  Settings s = Settings::defaults();
  s.flashFpm = 60;  TEST_ASSERT_EQUAL_UINT16(500, s.flashIntervalMs());
  s.flashFpm = 45;  TEST_ASSERT_EQUAL_UINT16(666, s.flashIntervalMs());
  s.flashFpm = 120; TEST_ASSERT_EQUAL_UINT16(250, s.flashIntervalMs());
}

// -------------------------------------------------------------- Power-up --

void test_power_up_is_open_and_quiet() {
  TEST_ASSERT_EQUAL(State::Open, c.state());
  TEST_ASSERT_EQUAL_UINT8(0, c.gatePos());
  TEST_ASSERT_FALSE(c.lampsOn());
  TEST_ASSERT_FALSE(c.bellOn());
  TEST_ASSERT_TRUE(c.servosActive());                 // snap to open
  TEST_ASSERT_EQUAL_UINT16(angleToMicros(0), c.servoMicros(0));
  run(kSettleMs - 1);
  TEST_ASSERT_TRUE(c.servosActive());
  run(1);
  TEST_ASSERT_FALSE(c.servosActive());                // detached at rest
}

// ------------------------------------------------------- Normal sequence --

void test_close_sequence_warning_only_bell() {
  run(kSettleMs);
  c.requestClose();
  run(1);
  TEST_ASSERT_EQUAL(State::Warning, c.state());
  TEST_ASSERT_TRUE(c.lampsOn());
  TEST_ASSERT_TRUE(c.bellOn());
  TEST_ASSERT_FALSE(c.servosActive());                // gates hold during warning
  TEST_ASSERT_EQUAL_UINT8(0, c.gatePos());

  TEST_ASSERT_UINT32_WITHIN(1, kWarningMs, runUntil(State::Lowering) + 1);
  TEST_ASSERT_TRUE(c.servosActive());

  const uint32_t travel = runUntil(State::Closed);
  TEST_ASSERT_UINT32_WITHIN(2, CROSSING_GATE_LOWER_MS, travel);
  TEST_ASSERT_EQUAL_UINT8(kGateSteps, c.gatePos());
  TEST_ASSERT_EQUAL_UINT16(angleToMicros(45), c.servoMicros(0));
  TEST_ASSERT_FALSE(c.bellOn());                      // warning-only: stops at bottom
  TEST_ASSERT_TRUE(c.lampsOn());                      // lamps keep flashing

  run(kSettleMs);
  TEST_ASSERT_FALSE(c.servosActive());
}

void test_open_sequence() {
  c.requestClose(); runUntil(State::Closed); run(kSettleMs);
  c.requestOpen();
  run(1);
  TEST_ASSERT_EQUAL(State::Raising, c.state());
  TEST_ASSERT_TRUE(c.servosActive());
  TEST_ASSERT_TRUE(c.lampsOn());                      // lamps flash until fully up
  const uint32_t travel = runUntil(State::Open);
  TEST_ASSERT_UINT32_WITHIN(2, CROSSING_GATE_RAISE_MS, travel);
  TEST_ASSERT_EQUAL_UINT8(0, c.gatePos());
  TEST_ASSERT_FALSE(c.lampsOn());
  TEST_ASSERT_FALSE(c.bellOn());
  run(kSettleMs);
  TEST_ASSERT_FALSE(c.servosActive());
}

void test_continuous_bell_rings_until_gates_rise() {
  Settings s = Settings::defaults();
  s.bellMode = BellMode::Continuous;
  startAt(0, s);
  c.requestClose(); runUntil(State::Closed); run(5000);
  TEST_ASSERT_TRUE(c.bellOn());
  c.requestOpen(); run(1);
  TEST_ASSERT_FALSE(c.bellOn());
  TEST_ASSERT_TRUE(c.lampsOn());
}

// ----------------------------------------------------------- Edge cases --

void test_open_during_warning_cancels_without_moving() {
  run(kSettleMs);
  c.requestClose(); run(kWarningMs / 2);
  c.requestOpen();  run(1);
  TEST_ASSERT_EQUAL(State::Open, c.state());
  TEST_ASSERT_FALSE(c.lampsOn());
  TEST_ASSERT_FALSE(c.bellOn());
  TEST_ASSERT_FALSE(c.servosActive());
  TEST_ASSERT_EQUAL_UINT8(0, c.gatePos());
}

void test_close_while_raising_goes_back_down() {
  c.requestClose(); runUntil(State::Closed);
  c.requestOpen();  run(CROSSING_GATE_RAISE_MS / 2);
  const uint8_t mid = c.gatePos();
  TEST_ASSERT_TRUE(mid > 0 && mid < kGateSteps);
  TEST_ASSERT_FALSE(c.bellOn());

  c.requestClose(); run(1);
  TEST_ASSERT_EQUAL(State::Lowering, c.state());
  TEST_ASSERT_TRUE(c.bellOn());
  TEST_ASSERT_TRUE(c.lampsOn());
  runUntil(State::Closed);
  TEST_ASSERT_EQUAL_UINT8(kGateSteps, c.gatePos());
}

void test_open_while_lowering_reverses() {
  c.requestClose(); runUntil(State::Lowering); run(CROSSING_GATE_LOWER_MS / 4);
  const uint8_t pos = c.gatePos();
  c.requestOpen(); run(1);
  TEST_ASSERT_EQUAL(State::Raising, c.state());
  TEST_ASSERT_FALSE(c.bellOn());
  TEST_ASSERT_TRUE(c.gatePos() <= pos);
  runUntil(State::Open);
  TEST_ASSERT_EQUAL_UINT8(0, c.gatePos());
}

void test_repeated_requests_are_ignored() {
  c.requestClose(); run(kWarningMs / 2);
  c.requestClose(); run(1);                           // must not restart the warning
  TEST_ASSERT_UINT32_WITHIN(2, kWarningMs / 2, runUntil(State::Lowering));
  c.requestOpen(); runUntil(State::Open); run(kSettleMs);
  c.requestOpen(); run(1);
  TEST_ASSERT_EQUAL(State::Open, c.state());
  TEST_ASSERT_FALSE(c.servosActive());
}

void test_last_request_wins_before_update() {
  run(kSettleMs);
  c.requestClose(); c.requestOpen(); run(1);
  TEST_ASSERT_EQUAL(State::Open, c.state());
  TEST_ASSERT_FALSE(c.lampsOn());
}

// ---------------------------------------------------------------- Flasher --

void test_lamps_alternate_at_configured_rate() {
  c.requestClose(); run(1);
  TEST_ASSERT_FALSE(c.lampPhase());                   // lamp A lit first
  int toggles = 0; bool last = c.lampPhase();
  for (int i = 0; i < 10000; i++) {                   // 10 s
    run(1);
    if (c.lampPhase() != last) { toggles++; last = c.lampPhase(); }
  }
  TEST_ASSERT_EQUAL_INT(20, toggles);                 // 60 fpm -> 2 toggles / s
}

void test_flasher_holds_rate_under_loop_jitter() {
  c.requestClose(); run(1);
  int toggles = 0; bool last = c.lampPhase();
  for (int i = 0; i < 1000; i++) {                    // 10 s in 10 ms ticks
    run(10, 10);
    if (c.lampPhase() != last) { toggles++; last = c.lampPhase(); }
  }
  TEST_ASSERT_EQUAL_INT(20, toggles);
}

// ----------------------------------------------------------------- Timing --

void test_travel_time_accurate_with_slow_loop() {
  // A stalled loop (e.g. 15 ms CAN transmits) must not stretch gate travel.
  c.requestClose(); runUntil(State::Lowering, 15);
  const uint32_t travel = runUntil(State::Closed, 15);
  TEST_ASSERT_UINT32_WITHIN(30, CROSSING_GATE_LOWER_MS, travel);
}

void test_millis_rollover() {
  startAt(0xFFFFFFFFUL - 2000);
  c.requestClose();
  runUntil(State::Closed);
  TEST_ASSERT_EQUAL(State::Closed, c.state());
  c.requestOpen();
  TEST_ASSERT_UINT32_WITHIN(2, CROSSING_GATE_RAISE_MS, runUntil(State::Open));
}

// ---------------------------------------------------- Live configuration --

void test_angle_change_at_rest_moves_servo_immediately() {
  c.requestClose(); runUntil(State::Closed); run(kSettleMs);
  TEST_ASSERT_FALSE(c.servosActive());
  Settings s = Settings::defaults();
  s.closedAngle[1] = 60;
  c.applySettings(s, t);
  TEST_ASSERT_TRUE(c.servosActive());
  TEST_ASSERT_EQUAL_UINT16(angleToMicros(60), c.servoMicros(1));
  run(kSettleMs);
  TEST_ASSERT_FALSE(c.servosActive());
}

void test_non_angle_change_does_not_wake_servos() {
  run(kSettleMs);
  Settings s = Settings::defaults();
  s.flashFpm = 45;
  c.applySettings(s, t);
  TEST_ASSERT_FALSE(c.servosActive());
}

void test_switching_to_warning_only_silences_bell_when_closed() {
  Settings s = Settings::defaults();
  s.bellMode = BellMode::Continuous;
  startAt(0, s);
  c.requestClose(); runUntil(State::Closed);
  TEST_ASSERT_TRUE(c.bellOn());
  s.bellMode = BellMode::WarningOnly;
  c.applySettings(s, t);
  TEST_ASSERT_FALSE(c.bellOn());
}

void test_reversed_angles_supported() {
  Settings s = Settings::defaults();
  s.openAngle[0] = 120; s.closedAngle[0] = 30;        // servo mounted the other way
  startAt(0, s);
  TEST_ASSERT_EQUAL_UINT16(angleToMicros(120), c.servoMicros(0));
  c.requestClose(); runUntil(State::Closed);
  TEST_ASSERT_EQUAL_UINT16(angleToMicros(30), c.servoMicros(0));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_angle_to_micros_matches_servo_write);
  RUN_TEST(test_sanitize_replaces_out_of_range_values);
  RUN_TEST(test_flash_interval);
  RUN_TEST(test_power_up_is_open_and_quiet);
  RUN_TEST(test_close_sequence_warning_only_bell);
  RUN_TEST(test_open_sequence);
  RUN_TEST(test_continuous_bell_rings_until_gates_rise);
  RUN_TEST(test_open_during_warning_cancels_without_moving);
  RUN_TEST(test_close_while_raising_goes_back_down);
  RUN_TEST(test_open_while_lowering_reverses);
  RUN_TEST(test_repeated_requests_are_ignored);
  RUN_TEST(test_last_request_wins_before_update);
  RUN_TEST(test_lamps_alternate_at_configured_rate);
  RUN_TEST(test_flasher_holds_rate_under_loop_jitter);
  RUN_TEST(test_travel_time_accurate_with_slow_loop);
  RUN_TEST(test_millis_rollover);
  RUN_TEST(test_angle_change_at_rest_moves_servo_immediately);
  RUN_TEST(test_non_angle_change_does_not_wake_servos);
  RUN_TEST(test_switching_to_warning_only_silences_bell_when_closed);
  RUN_TEST(test_reversed_angles_supported);
  return UNITY_END();
}

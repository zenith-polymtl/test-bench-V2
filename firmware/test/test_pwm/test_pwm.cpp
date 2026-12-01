// Tests the IPwm contract through MockPwm. The Teensy implementation cannot run on a PC; it
// follows the same contract and is checked by compiling it for the Teensy.
#include <unity.h>

#include "hal/mock/mock_pwm.hpp"

using namespace hal;

namespace {
// Typical ESC signal (telemetrie.md 2.5: 1000 to 2000 us). The frequency is NOT in the docs:
// 50 Hz is only a test value, the real one is an open point of the ESC driver.
constexpr PwmConfig ESC_CONFIG{50, 1000, 2000, 1000};
}  // namespace

void setUp() {}
void tearDown() {}

void test_config_validation() {
    TEST_ASSERT_TRUE(isValidPwmConfig(ESC_CONFIG));
    PwmConfig c = ESC_CONFIG;

    c = ESC_CONFIG;
    c.frequency_hz = 0;
    TEST_ASSERT_FALSE(isValidPwmConfig(c));
    c = ESC_CONFIG;
    c.min_pulse_us = 0;  // 0 is reserved for "no output"
    TEST_ASSERT_FALSE(isValidPwmConfig(c));
    c = ESC_CONFIG;
    c.min_pulse_us = 2001;  // min above max
    TEST_ASSERT_FALSE(isValidPwmConfig(c));
    c = ESC_CONFIG;
    c.initial_pulse_us = 999;  // initial below min
    TEST_ASSERT_FALSE(isValidPwmConfig(c));
    c = ESC_CONFIG;
    c.initial_pulse_us = 2001;  // initial above max
    TEST_ASSERT_FALSE(isValidPwmConfig(c));
    c = ESC_CONFIG;
    c.frequency_hz = 500;  // period 2000 us: a 2000 us pulse would never go low
    TEST_ASSERT_FALSE(isValidPwmConfig(c));
    c.frequency_hz = 400;  // period 2500 us
    TEST_ASSERT_TRUE(isValidPwmConfig(c));
}

void test_nothing_is_output_before_begin() {
    MockPwm pwm(ESC_CONFIG);
    TEST_ASSERT_EQUAL_UINT16(0, pwm.pulseUs());
    TEST_ASSERT_FALSE(pwm.setPulseUs(1500));
    TEST_ASSERT_EQUAL_UINT16(0, pwm.pulseUs());
    TEST_ASSERT_EQUAL_UINT(0, pwm.historySize());
}

void test_invalid_config_refuses_begin() {
    PwmConfig c = ESC_CONFIG;
    c.initial_pulse_us = 0;
    MockPwm pwm(c);
    TEST_ASSERT_FALSE(pwm.begin());
    TEST_ASSERT_EQUAL_UINT16(0, pwm.pulseUs());
    TEST_ASSERT_FALSE(pwm.setPulseUs(1500));
    TEST_ASSERT_EQUAL_UINT(0, pwm.historySize());
}

void test_output_starts_at_initial_pulse() {
    MockPwm pwm(ESC_CONFIG);
    TEST_ASSERT_TRUE(pwm.begin());
    TEST_ASSERT_EQUAL_UINT16(1000, pwm.pulseUs());
    // The very first thing the output ever emitted is the initial pulse (ST-01).
    TEST_ASSERT_EQUAL_UINT(1, pwm.historySize());
    TEST_ASSERT_EQUAL_UINT16(1000, pwm.historyAt(0));
}

void test_set_pulse_applies_and_records_in_order() {
    MockPwm pwm(ESC_CONFIG);
    pwm.begin();
    TEST_ASSERT_TRUE(pwm.setPulseUs(1300));
    TEST_ASSERT_TRUE(pwm.setPulseUs(1700));
    TEST_ASSERT_EQUAL_UINT16(1700, pwm.pulseUs());
    TEST_ASSERT_EQUAL_UINT(3, pwm.historySize());
    TEST_ASSERT_EQUAL_UINT16(1300, pwm.historyAt(1));
    TEST_ASSERT_EQUAL_UINT16(1700, pwm.historyAt(2));
}

void test_range_limits_are_inclusive() {
    MockPwm pwm(ESC_CONFIG);
    pwm.begin();
    TEST_ASSERT_TRUE(pwm.setPulseUs(2000));
    TEST_ASSERT_EQUAL_UINT16(2000, pwm.pulseUs());
    TEST_ASSERT_TRUE(pwm.setPulseUs(1000));
    TEST_ASSERT_EQUAL_UINT16(1000, pwm.pulseUs());
}

void test_out_of_range_is_refused_and_keeps_the_output() {
    MockPwm pwm(ESC_CONFIG);
    pwm.begin();
    pwm.setPulseUs(1400);
    const size_t before = pwm.historySize();

    TEST_ASSERT_FALSE(pwm.setPulseUs(999));
    TEST_ASSERT_FALSE(pwm.setPulseUs(2001));
    TEST_ASSERT_FALSE(pwm.setPulseUs(0));
    TEST_ASSERT_FALSE(pwm.setPulseUs(65535));

    TEST_ASSERT_EQUAL_UINT16(1400, pwm.pulseUs());
    TEST_ASSERT_EQUAL_UINT(before, pwm.historySize());
}

void test_stop_value_is_applied_at_once() {
    // From full power straight to the stop value: the HAL adds no ramp and no delay
    // (ARR-03, SAF-03). The slope limit lives in the ESC driver.
    MockPwm pwm(ESC_CONFIG);
    pwm.begin();
    pwm.setPulseUs(2000);
    TEST_ASSERT_TRUE(pwm.setPulseUs(1000));
    TEST_ASSERT_EQUAL_UINT16(1000, pwm.pulseUs());
    TEST_ASSERT_EQUAL_UINT(3, pwm.historySize());
}

void test_begin_again_returns_to_initial_pulse() {
    MockPwm pwm(ESC_CONFIG);
    pwm.begin();
    pwm.setPulseUs(1800);
    TEST_ASSERT_TRUE(pwm.begin());
    TEST_ASSERT_EQUAL_UINT16(1000, pwm.pulseUs());
}

void test_history_overflow_is_flagged() {
    MockPwm pwm(ESC_CONFIG);
    pwm.begin();
    TEST_ASSERT_FALSE(pwm.historyOverflowed());
    for (size_t i = 0; i < MockPwm::HISTORY_MAX; i++) pwm.setPulseUs(1500);
    TEST_ASSERT_EQUAL_UINT(MockPwm::HISTORY_MAX, pwm.historySize());
    TEST_ASSERT_TRUE(pwm.historyOverflowed());
}

void test_works_through_the_interface() {
    // Code under test only ever sees IPwm, so a mock can replace the Teensy.
    MockPwm mock(ESC_CONFIG);
    mock.begin();
    IPwm& pwm = mock;
    TEST_ASSERT_TRUE(pwm.setPulseUs(1250));
    TEST_ASSERT_EQUAL_UINT16(1250, pwm.pulseUs());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_config_validation);
    RUN_TEST(test_nothing_is_output_before_begin);
    RUN_TEST(test_invalid_config_refuses_begin);
    RUN_TEST(test_output_starts_at_initial_pulse);
    RUN_TEST(test_set_pulse_applies_and_records_in_order);
    RUN_TEST(test_range_limits_are_inclusive);
    RUN_TEST(test_out_of_range_is_refused_and_keeps_the_output);
    RUN_TEST(test_stop_value_is_applied_at_once);
    RUN_TEST(test_begin_again_returns_to_initial_pulse);
    RUN_TEST(test_history_overflow_is_flagged);
    RUN_TEST(test_works_through_the_interface);
    return UNITY_END();
}

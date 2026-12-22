#include "hal/teensy/teensy_pwm.hpp"

#include <Arduino.h>

namespace hal {

namespace {

// analogWriteResolution() is global; 16 is the finest the core offers.
constexpr uint8_t RESOLUTION_BITS = 16;
constexpr uint32_t DUTY_FULL_SCALE = 1u << RESOLUTION_BITS;

// Lowest frequency the FlexPWM timer reaches: its divider is 16 bits with a prescaler of at
// most 128, so 150 MHz (bus clock at the default 600 MHz CPU) / (65535 * 128) = 17.9 Hz.
// Below that the core silently clamps the divider and the frequency is wrong.
constexpr uint16_t MIN_FREQUENCY_HZ = 20;

// QuadTimer pins of the Teensy 4.1 (cores/teensy4/pwm.c, type 2): not supported, see header.
bool isQuadTimerPin(uint8_t pin) {
    return (pin >= 10 && pin <= 15) || pin == 18 || pin == 19;
}

// Mask all interrupts and return the previous mask. Arduino.h does not pull in the CMSIS
// helpers (__get_PRIMASK), so the two instructions are written out. The "memory" clobber
// keeps the compiler from moving the register writes outside the masked section.
inline uint32_t maskInterrupts() {
    uint32_t primask;
    __asm__ volatile("mrs %0, primask\n\tcpsid i" : "=r"(primask)::"memory");
    return primask;
}

inline void restoreInterrupts(uint32_t primask) {
    __asm__ volatile("msr primask, %0" ::"r"(primask) : "memory");
}

}  // namespace

bool TeensyPwm::begin() {
    if (!isValidPwmConfig(config_) || config_.frequency_hz < MIN_FREQUENCY_HZ) return false;
    if (pin_ >= CORE_NUM_DIGITAL || !digitalPinHasPWM(pin_) || isQuadTimerPin(pin_)) {
        return false;
    }

    analogWriteResolution(RESOLUTION_BITS);
    // Frequency first. A PWM pin is not driven until analogWrite() muxes it, and that call
    // is the last step of apply() (cores/teensy4/pwm.c): the first thing the pin ever
    // drives is the initial pulse, never a half-configured one (ST-01).
    // Read from the core source, not yet measured on hardware: check with a scope. The
    // counter is free-running, so the very first pulse may be shorter than the others.
    analogWriteFrequency(pin_, config_.frequency_hz);
    begun_ = true;
    apply(config_.initial_pulse_us);
    return true;
}

bool TeensyPwm::setPulseUs(uint16_t pulse_us) {
    if (!begun_ || pulse_us < config_.min_pulse_us || pulse_us > config_.max_pulse_us) {
        return false;
    }
    apply(pulse_us);
    return true;
}

void TeensyPwm::apply(uint16_t pulse_us) {
    // Duty = pulse * frequency, in 1/65536 of the period, rounded to the nearest. The pulse
    // is below the period (isValidPwmConfig), so the result is below full scale; clamped
    // anyway. Computed before masking interrupts so the masked section stays short.
    const uint64_t scaled =
        static_cast<uint64_t>(pulse_us) * config_.frequency_hz * DUTY_FULL_SCALE;
    uint32_t duty = static_cast<uint32_t>((scaled + 500000u) / 1000000u);
    if (duty >= DUTY_FULL_SCALE) duty = DUTY_FULL_SCALE - 1;

    // analogWrite() updates shared FlexPWM registers (MCTRL, OUTEN) with read-modify-write
    // sequences. If an ISR forced the stop value in the middle of a main-loop write, the
    // main loop could then overwrite it: the kill would be lost. So the whole update runs
    // with interrupts masked, and PRIMASK is RESTORED rather than re-enabled so the call
    // stays correct when it is itself made from an ISR.
    const uint32_t primask = maskInterrupts();
    analogWrite(pin_, static_cast<int>(duty));
    pulse_us_ = pulse_us;
    restoreInterrupts(primask);
}

}  // namespace hal

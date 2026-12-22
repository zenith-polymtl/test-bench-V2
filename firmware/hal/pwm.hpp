#pragma once
// PWM output HAL, written for the ESC: a train of pulses whose WIDTH carries the command
// (telemetrie.md 2.5: pwm_us, 1000 to 2000 us).
//
// The HAL only moves a pulse width. Arming, the slope limit (SAF-04) and the mapping from
// setpoint_pct to microseconds belong to the ESC driver, which sits on top of this.
#include <stdint.h>

namespace hal {

// Settings of ONE output. No default values here: the frequency and the accepted range come
// from the ESC and live as named constants in its driver (with "à confirmer" where the ESC
// documentation does not fix them yet).
struct PwmConfig {
    uint16_t frequency_hz;
    uint16_t min_pulse_us;      // narrowest pulse accepted by setPulseUs()
    uint16_t max_pulse_us;      // widest pulse accepted by setPulseUs()
    uint16_t initial_pulse_us;  // pulse emitted from the very first edge (ST-01)
};

// Shared by the mock and the Teensy implementation, so both refuse the same configs.
// min_pulse_us must be at least 1: pulseUs() == 0 then unambiguously means "no output".
constexpr bool isValidPwmConfig(const PwmConfig& c) {
    return c.frequency_hz > 0 
        && c.min_pulse_us >= 1 
        && c.min_pulse_us <= c.max_pulse_us 
        && c.initial_pulse_us >= c.min_pulse_us 
        && c.initial_pulse_us <= c.max_pulse_us 
        && // The widest pulse must fit in the period, otherwise the output is stuck high.
           c.max_pulse_us < 1000000u / c.frequency_hz;
}

// One IPwm = ONE OUTPUT (pin + settings), like ISpi is one device. The module that wires
// things together picks the pin and the config; begin() is on the concrete classes (it needs
// hardware-specific setup), as for TeensySpi.
class IPwm {
public:
    virtual ~IPwm() = default;

    // Sets the pulse width. Returns false, and leaves the output as it was, if the output
    // was not begun or `pulse_us` is outside [min_pulse_us, max_pulse_us]. Callers must treat
    // false as a failure (SUR-04), never as "applied".
    //
    // No filtering and no delay: the value is applied as given, so a stop (ARR-03, SAF-03)
    // is never slowed down here.
    //
    // Never blocks and touches no bus, so it may also be called from an ISR to force the
    // output to its stop value (AGENTS.md). Whether a forced stop must stay latched against
    // the next call is decided above this layer (ST-05, ARR-04), not here.
    virtual bool setPulseUs(uint16_t pulse_us) = 0;

    // Pulse width currently requested from the hardware, 0 if the output is not running.
    virtual uint16_t pulseUs() const = 0;
};

}  // namespace hal

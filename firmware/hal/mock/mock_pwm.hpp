#pragma once
// Mock IPwm for native tests: no hardware, records every pulse width the code under test
// asked for. Not built into the Teensy firmware.
#include <stddef.h>
#include <stdint.h>

#include "hal/pwm.hpp"

namespace hal {

class MockPwm : public IPwm {
public:
    static constexpr size_t HISTORY_MAX = 64;

    explicit MockPwm(PwmConfig config) : config_(config) {}

    // Starts the output at initial_pulse_us. The initial pulse is the first event of the
    // history, so a test can prove the output was at its safe value from the first edge
    // (ST-01). Returns false (nothing output) if the config is invalid. Calling it again
    // restarts the output at the initial pulse, like a re-initialisation.
    bool begin() {
        if (!isValidPwmConfig(config_)) return false;
        begun_ = true;
        apply(config_.initial_pulse_us);
        return true;
    }

    bool setPulseUs(uint16_t pulse_us) override {
        if (!begun_ || pulse_us < config_.min_pulse_us || pulse_us > config_.max_pulse_us) {
            return false;
        }
        apply(pulse_us);
        return true;
    }

    uint16_t pulseUs() const override { return pulse_us_; }

    // --- Test helpers (not part of IPwm) ---

    size_t historySize() const { return history_size_; }
    uint16_t historyAt(size_t index) const { return history_[index]; }
    bool historyOverflowed() const { return overflowed_; }

private:
    void apply(uint16_t pulse_us) {
        pulse_us_ = pulse_us;
        if (history_size_ < HISTORY_MAX) {
            history_[history_size_++] = pulse_us;
        } else {
            overflowed_ = true;
        }
    }

    PwmConfig config_;
    bool begun_ = false;
    uint16_t pulse_us_ = 0;
    uint16_t history_[HISTORY_MAX] = {};
    size_t history_size_ = 0;
    bool overflowed_ = false;
};

}  // namespace hal

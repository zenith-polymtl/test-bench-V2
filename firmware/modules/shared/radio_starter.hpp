#pragma once
// Starts the nRF24 and keeps retrying until the chip answers. TEST PURPOSES ONLY: lets the
// two boards find each other whenever the radio gets wired or powered, without a reset.
// Shared by both boards (header-only, like interfaces.hpp).
//
// Chosen: retry Device::begin() every RADIO_RETRY_PERIOD_MS, one log line per try, so the
// operator sees the board is alive and when the chip comes up. begin() never waits, and
// calling it again is safe (nrf24.hpp), so a retry costs one short SPI burst.
// Rejected: retrying at every loop pass (floods the SPI bus and the log for nothing; a chip
// that is not wired does not appear in microseconds). Rejected: one try at boot (the
// previous behavior): a radio fixed after boot needed both boards to be reset.

#include "hal/clock.hpp"
#include "hal/nrf24.hpp"
#include "logging/log.hpp"

namespace shared {

// Provisional, test only, not a requirement: often enough to notice a fixed wire at once,
// rare enough to keep the log readable.
constexpr uint32_t RADIO_RETRY_PERIOD_MS = 1000;

class RadioStarter {
public:
    RadioStarter(nrf24::Device& radio, hal::IClock& clock, logging::Logger& logger)
        : radio_(radio), clock_(clock), logger_(logger) {}

    // Call every loop(). Tries begin() at once on the first call, then every
    // RADIO_RETRY_PERIOD_MS until it succeeds. Returns true once the chip was detected
    // (the caller then calls radio.poll() until isReady()).
    bool update() {
        if (started_) return true;
        const uint32_t now_ms = clock_.nowMs();
        if (tries_ > 0 && now_ms - last_try_ms_ < RADIO_RETRY_PERIOD_MS) return false;

        last_try_ms_ = now_ms;
        tries_++;
        started_ = radio_.begin();
        if (started_) {
            LOG_INFO(logger_, "nRF24 ready (try %lu)", static_cast<unsigned long>(tries_));
        } else {
            LOG_WARN(logger_, "nRF24 not detected (try %lu), check the wiring",
                     static_cast<unsigned long>(tries_));
        }
        return started_;
    }

    bool started() const { return started_; }
    uint32_t tries() const { return tries_; }

private:
    nrf24::Device& radio_;
    hal::IClock& clock_;
    logging::Logger& logger_;
    bool started_ = false;
    uint32_t tries_ = 0;
    uint32_t last_try_ms_ = 0;
};

// TEST PURPOSES: one log line with the radio's own view of the link, logged next to the
// "searching" / "waiting" lines until the boards find each other. Hex values, decoded in
// the PR / test notes: obs = lost packets (high nibble) and retries (low nibble), rpd = 1
// when a carrier was seen on the channel, fifo bit 0 = RX empty, bit 4 = TX empty.
inline void logRadioSnapshot(nrf24::Device& radio, logging::Logger& logger) {
    nrf24::DebugSnapshot d{};
    if (!radio.readDebugSnapshot(d)) {
        LOG_WARN(logger, "nRF24 snapshot: read refused");
        return;
    }
    LOG_INFO(logger, "nRF24 cfg=%02x ch=%u rf=%02x st=%02x fifo=%02x obs=%02x rpd=%u aa=%02x ft=%02x dp=%02x",
             d.config, d.rf_ch, d.rf_setup, d.status, d.fifo_status, d.observe_tx, d.rpd & 1u,
             d.en_aa, d.feature, d.dynpd);
}

}  // namespace shared

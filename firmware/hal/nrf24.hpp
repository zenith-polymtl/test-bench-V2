#pragma once
// nRF24L01(+) radio driver, built only on the HAL (ISpi, IGpio, IClock), so it runs and is
// tested on a PC.
//
// Library choice
//   Chosen: our own thin register-level driver.
//   Why: AGENTS.md forbids calling SPI outside the HAL, requires every driver to be testable
//   with mocks, and forbids blocking the critical path.
//   Rejected: RF24 1.4.11 (calls SPI / digitalWrite directly, so it cannot use MockSpi, and
//   blocks with delay() in begin(), powerUp() and on a corrupted payload width). It is still
//   the reference for the register sequence.
//
// Link (srs-commandes-puissance.md, messages.md)
//   Control Teensy = transmitter (PTX), sends commands at 20 Hz (TX-01).
//   Sensor Teensy = receiver (PRX), always listening; its replies ride in the hardware ack
//   payload (telemetrie.md 4). Retransmission and CRC are done by the chip (TX-03).
//   Only pipe 0 is used: there is exactly one controller.
//
// The driver moves bytes. seq / ack, the link watchdog, DEGRADED and the "kill first"
// ordering belong to safety/ and modules/. No IRQ pin: SPI is forbidden in an ISR and every
// SPI command already returns STATUS, so polling costs one byte.
//
// "Not verified on hardware": behaviour taken from the datasheet from memory is marked so.
#include <stddef.h>
#include <stdint.h>

#include "hal/clock.hpp"
#include "hal/gpio.hpp"
#include "hal/spi.hpp"

namespace nrf24 {

// ---------------------------------------------------------------------------
// Fixed properties of the chip
// ---------------------------------------------------------------------------

// SPI mode 0, 10 MHz maximum (RF24_SPI_SPEED in the RF24 library). Pass it to TeensySpi.
constexpr hal::SpiConfig SPI_CONFIG{10000000, hal::SpiMode::Mode0};

constexpr size_t PAYLOAD_MAX_BYTES = 32;  // TX-03
constexpr size_t ADDRESS_BYTES = 5;
constexpr size_t FIFO_DEPTH = 3;  // RX and TX FIFOs
constexpr uint8_t PIPE = 0;
constexpr uint8_t CHANNEL_MAX = 125;  // what the chip accepts
// Channels whose signal stays inside the 2.4 GHz ISM band (2400-2483.5 MHz) at every data
// rate: at 2 Mbps the signal is ~2 MHz wide, so channel 2 spans 2401-2403 MHz and channel 81
// 2480-2482 MHz. Channels 0..1 and 82..125 may spill out of the band: isValidConfig()
// refuses them. Rejected: 0..83 (83 at 2 Mbps reaches 2484 MHz, 0 starts below 2400 MHz).
constexpr uint8_t CHANNEL_ISM_MIN = 2;
constexpr uint8_t CHANNEL_ISM_MAX = 81;
// Channel (à confirmer: not specified by the documents). 76 = 2476 MHz.
// Chosen from a carrier scan at the bench (tools/rf24_check "scan", 2026-12-22): channels
// 72..78 were the quietest window of the band (0 % of the time >= -64 dBm), between Wi-Fi
// channel 11 (busy up to channel 71) and Bluetooth LE advertising channel 39 (2480 MHz, busy
// on 79..81). 76 is in its middle. Rejected: 80 (tried briefly: it IS BLE channel 39,
// measured busy); channels below 72 (Wi-Fi 1, 6 and 11, measured busy); 82..83 (band edge).
// Re-scan where the bench is used: tools/link_matrix.py prints a noise baseline.
constexpr uint8_t DEFAULT_CHANNEL = 76;
static_assert(PAYLOAD_MAX_BYTES == hal::SPI_MAX_DATA_BYTES,
              "a full payload must fit in one SPI frame behind its command byte");

// Time between PWR_UP and the first use of CE. 5 ms is what RF24 waits (RF24_POWERUP_DELAY);
// the datasheet figure is lower (about 1.5 ms, from memory, not verified). Not blocking:
// poll() waits for it across loop iterations.
constexpr uint32_t POWER_UP_DELAY_US = 5000;

// TX-01: command period. TX-04: the worst-case retransmission time must stay below it.
constexpr uint32_t COMMAND_PERIOD_US = 50000;

// A transmitter that gets neither TX_DS nor MAX_RT for this long gives up (dead or reset
// chip). Equal to the command period: the next command replaces the lost one (TX-06).
constexpr uint32_t TX_TIMEOUT_US = COMMAND_PERIOD_US;

// ---------------------------------------------------------------------------
// Link settings: both boards MUST use the same values
// ---------------------------------------------------------------------------

enum class DataRate : uint8_t { Kbps250, Mbps1, Mbps2 };
enum class PaLevel : uint8_t { Min = 0, Low = 1, High = 2, Max = 3 };

struct Config {
    uint8_t address[ADDRESS_BYTES];
    uint8_t channel;            // 0..125, 2400 + channel MHz
    DataRate data_rate;
    PaLevel pa_level;
    uint8_t retry_delay_steps;  // ARD: (n + 1) * 250 us, n = 0..15
    uint8_t retry_count;        // ARC: 0..15
};

// ALL PROVISIONAL (à confirmer): none of these is fixed by the documents yet.
constexpr Config DEFAULT_CONFIG{
    {'Z', 'N', 'T', 'R', 'F'},  // pipe address: open point, messages.md section 8
    DEFAULT_CHANNEL,            // see DEFAULT_CHANNEL
    DataRate::Mbps1,            // not specified (RF24 default)
    // Not specified (RF24 default). Max draws the most current: on the bench, Max decoded
    // ~10x fewer packets than Low (0.3 % vs 1.6-4.4 %), a sign of a marginal 3.3 V supply
    // at the module. Kept at Max until the supply is fixed and the link measured again
    // (tools/link_matrix.py), not lowered to hide the fault.
    PaLevel::Max,
    5,   // ARD 1500 us: open point (SRS commandes section 9), example accepted by TX-04
    15,  // ARC 15: same
};

// Longest time one packet can occupy the radio when every retransmission fails (TX-04):
// each attempt = time on air of a full payload, plus ARD between attempts. Time on air =
// preamble 1 + address 5 + payload 32 + CRC 2 bytes, plus a 9-bit control field.
constexpr uint32_t worstCaseTxUs(const Config& c) {
    const uint32_t bits_on_air = (1 + ADDRESS_BYTES + PAYLOAD_MAX_BYTES + 2) * 8 + 9;
    const uint32_t kbps = c.data_rate == DataRate::Kbps250 ? 250
                          : c.data_rate == DataRate::Mbps1 ? 1000
                                                           : 2000;
    const uint32_t air_us = bits_on_air * 1000 / kbps;
    const uint32_t ard_us = (c.retry_delay_steps + 1u) * 250u;
    return (c.retry_count + 1u) * air_us + c.retry_count * ard_us;
}

// Upper bound only. NOT CHECKED (à confirmer): ack payloads probably also need a MINIMUM ARD
// depending on the data rate and the reply size (datasheet, from memory; RF24 documents no
// figure). Too short an ARD would lose replies, so check it before lowering the default.
constexpr bool isValidConfig(const Config& c) {
    return c.channel >= CHANNEL_ISM_MIN && c.channel <= CHANNEL_ISM_MAX &&
           c.retry_delay_steps <= 15 && c.retry_count <= 15 &&
           worstCaseTxUs(c) < COMMAND_PERIOD_US;  // TX-04
}
static_assert(isValidConfig(DEFAULT_CONFIG), "default radio config breaks TX-04");

// One received payload.
struct Frame {
    uint8_t data[PAYLOAD_MAX_BYTES];
    uint8_t len;
};

// Raw registers read for debugging the link (test purposes): which side fails, and how.
struct DebugSnapshot {
    uint8_t config;       // PRIM_RX, PWR_UP, CRC
    uint8_t rf_ch;
    uint8_t rf_setup;     // data rate, PA level
    uint8_t status;
    uint8_t fifo_status;  // TX / RX FIFO empty / full
    uint8_t observe_tx;   // lost packets (7:4) and retries of the last packet (3:0)
    uint8_t rpd;          // 1: carrier seen on the channel during the last RX
    uint8_t en_aa;
    uint8_t feature;
    uint8_t dynpd;
};

// ---------------------------------------------------------------------------
// Common part of both roles
// ---------------------------------------------------------------------------

class Device {
public:
    // Writes the whole configuration, checks it by reading it back, then starts powering the
    // chip up. Never waits: call poll() every loop until isReady().
    // Returns false (CE stays low) on an invalid config, a refused pin, or a chip that does
    // not read back: absent, unpowered, or still in its power-on reset (about 100 ms after
    // power is applied, from memory, not verified). Calling begin() again later is safe.
    bool begin();

    // Finishes the power-up once POWER_UP_DELAY_US has elapsed.
    void poll();

    bool isReady() const { return state_ == State::Ready; }

    // Reads the configuration back. False = the chip no longer holds it (reset by a
    // brown-out, unplugged, ...): a reset chip is silently deaf, so the caller should check
    // periodically, treat false as invalid data (SUR-04) and call begin() again.
    bool verifyChip();

    // Reads the registers of DebugSnapshot (a few short SPI frames, no wait). For logs only:
    // nothing in the link logic depends on it. False if a read was refused.
    bool readDebugSnapshot(DebugSnapshot& out);

protected:
    enum class Role : uint8_t { Receiver, Transmitter };

    // The SPI device, pins and clock are injected (the module wiring things picks them).
    Device(hal::ISpi& spi, hal::IGpio& gpio, hal::IClock& clock, uint8_t ce_pin,
           const Config& config, Role role)
        : spi_(spi), gpio_(gpio), clock_(clock), config_(config), ce_pin_(ce_pin),
          role_(role) {}
    ~Device() = default;  // never deleted through a Device*

    // Sends a one-byte command and returns STATUS. Returns false if the SPI call was refused
    // or the byte cannot come from a live chip (bit 7 set, e.g. MISO stuck high).
    bool readStatus(uint8_t& status);
    bool command(uint8_t command_byte);
    bool writePayload(uint8_t command_byte, const void* data, size_t len);
    bool writeRegister(uint8_t address, uint8_t value);
    bool readRegister(uint8_t address, uint8_t& value);
    // Reads the oldest payload of the RX FIFO. False if it is empty or unreadable.
    bool readFrame(Frame& frame);

    hal::IClock& clock() { return clock_; }

private:
    enum class State : uint8_t { Off, PoweringUp, Ready };

    // Lets a role forget its own in-flight state when begin() reconfigures the chip.
    virtual void onBegin() = 0;

    bool writeAddress(uint8_t address_register);
    bool addressMatches(uint8_t address_register);
    uint8_t configValue() const;
    uint8_t rfSetupValue() const;
    uint8_t retryValue() const;

    hal::ISpi& spi_;
    hal::IGpio& gpio_;
    hal::IClock& clock_;
    const Config config_;
    const uint8_t ce_pin_;
    const Role role_;
    State state_ = State::Off;
    uint32_t power_up_start_us_ = 0;
};

// ---------------------------------------------------------------------------
// Sensor Teensy
// ---------------------------------------------------------------------------

class Receiver : public Device {
public:
    Receiver(hal::ISpi& spi, hal::IGpio& gpio, hal::IClock& clock, uint8_t ce_pin,
             const Config& config = DEFAULT_CONFIG)
        : Device(spi, gpio, clock, ce_pin, config, Role::Receiver) {}

    // Drains the RX FIFO into `frames`, oldest first, and returns how many were read (0 to
    // FIFO_DEPTH). All of them at once, so the caller can look for CMD_KILL first, before
    // handling any older frame (messages.md 3.4). The array reference forces room for all.
    // A payload with an impossible width flushes the RX FIFO and counts as not received
    // (TX-07 spirit); a command lost this way is repeated at 20 Hz by the controller.
    size_t receive(Frame (&frames)[FIFO_DEPTH]);

    // Preloads the reply that leaves with the hardware ack of the NEXT command (TLM_STATUS /
    // HSK_RESP), so it describes the state one period earlier (telemetrie.md 4).
    // Accepted once after power-up, then once after each receive() that returned frames:
    // every command consumes at most one reply, so the chip's queue cannot fill up with
    // stale telemetry. Returns false if refused (too early, already queued, bad length, TX
    // FIFO full). Never blocks.
    bool queueAckPayload(const void* data, size_t len);

private:
    void onBegin() override;

    bool ack_allowed_ = true;
};

// ---------------------------------------------------------------------------
// Control Teensy
// ---------------------------------------------------------------------------

enum class TxResult : uint8_t {
    Idle,       // nothing in flight
    Pending,    // waiting for the ack
    Delivered,  // hardware ack received
    Failed      // MAX_RT or timeout; the packet is dropped (TX-06)
};

class Transmitter : public Device {
public:
    Transmitter(hal::ISpi& spi, hal::IGpio& gpio, hal::IClock& clock, uint8_t ce_pin,
                const Config& config = DEFAULT_CONFIG)
        : Device(spi, gpio, clock, ce_pin, config, Role::Transmitter) {}

    // Starts sending one command. Returns false if not ready, if the previous packet is still
    // in flight (call update() first) or if len is not 1..32. Never blocks.
    bool send(const void* data, size_t len);

    // Call every loop. Returns what happened to the packet in flight. On Delivered, if the
    // receiver attached a reply, `has_ack` is true and `ack` holds the newest one.
    // On MAX_RT: flushes the TX FIFO and clears the flag, without resending (TX-05, TX-06).
    TxResult update(Frame& ack, bool& has_ack);

private:
    void onBegin() override;
    void abortSend();

    bool pending_ = false;
    uint32_t send_start_us_ = 0;
};

}  // namespace nrf24

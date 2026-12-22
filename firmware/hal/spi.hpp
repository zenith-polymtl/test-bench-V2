#pragma once
#include <stddef.h>
#include <stdint.h>

namespace hal {

// Clock polarity / phase. Named Mode0..Mode3 (not SPI_MODE0..3: Arduino defines those macros).
enum class SpiMode : uint8_t { Mode0 = 0, Mode1, Mode2, Mode3 };

// Settings of ONE device on the bus. Bits are always sent MSB first (all our chips do).
// No default values here: the max clock and the mode come from each chip's datasheet and
// live as named constants in its driver, with the requirement ID.
struct SpiConfig {
    uint32_t clock_hz;
    SpiMode mode;
};

// Upper bound of one transaction: one command byte + 32 data bytes. The largest frame we
// need is a full nRF24L01 payload (32 bytes, TX-03), sent or read behind its command byte in
// the SAME chip-select frame.
// Rejected: 32 (a full payload would not fit). Rejected: including protocol/messages.hpp to
// reuse RF_PAYLOAD_MAX_BYTES (ties a generic bus to the RF protocol; test_spi checks that
// the two stay consistent).
constexpr size_t SPI_COMMAND_BYTES = 1;
constexpr size_t SPI_MAX_DATA_BYTES = 32;
// SPI is synchronous (it blocks while the bytes shift out), but it never waits on an external
// event: 33 bytes at 10 MHz is about 26 us. The cap keeps that worst case explicit
// (AGENTS.md: nothing blocks the critical path). A slower device takes proportionally longer.
constexpr size_t SPI_MAX_TRANSFER_BYTES = SPI_COMMAND_BYTES + SPI_MAX_DATA_BYTES;

// The argument rules of ISpi::transfer(), in ONE place so every implementation (TeensySpi,
// MockSpi) refuses exactly the same calls and the native tests cover the rule that runs on
// the board. The "device not begun" rule is not here: it depends on implementation state.
// Rejected: copying the checks into each class (the two copies could drift apart unseen).
constexpr bool isValidTransfer(const uint8_t* tx, const uint8_t* rx, size_t len) {
    return len != 0 && len <= SPI_MAX_TRANSFER_BYTES && (tx != nullptr || rx != nullptr);
}

// One ISpi = ONE DEVICE on a bus (bus + chip-select + settings), not the bus itself.
// The chips have different modes and clocks, and binding them to the object means a driver
// cannot use the wrong settings or leave CS low (which would corrupt the next device's frame).
// Never call from an ISR (AGENTS.md).
class ISpi {
public:
    virtual ~ISpi() = default;

    // ONE chip-select-framed, full-duplex transaction: CS low, `len` bytes, CS high.
    //   tx == nullptr -> sends 0x00 bytes (pure read)
    //   rx == nullptr -> received bytes are discarded (pure write)
    // Returns false = the request was REFUSED: nothing sent, `rx` untouched. Happens only if
    // len == 0, len > SPI_MAX_TRANSFER_BYTES, tx and rx are both null, or the device is not
    // ready (begin() not called). It never means a bus or chip fault.
    // Returns true = the bytes were clocked out. It does NOT mean the chip answered: SPI has
    // no acknowledgment, so a dead or unplugged chip still gives true, with garbage in `rx`.
    // The caller must treat false as invalid data AND validate the data received after true;
    // invalid data counts as out of bounds (SUR-04).
    // bool kept so a refused call cannot pass off a stale `rx` as a reading. Rejected: void
    // (the driver could not tell that nothing happened).
    // Register framing (e.g. address | 0x80 to read on the ICM-42688) belongs to the drivers.
    virtual bool transfer(const uint8_t* tx, uint8_t* rx, size_t len) = 0;
};

}  // namespace hal

#pragma once
// Teensy 4.1 implementation of ISpi. The only place that touches SPIClass and the
// chip-select pin.
#include "hal/spi.hpp"

class SPIClass;  // Teensy core type (SPI, SPI1, SPI2), forward-declared.

namespace hal {

class TeensySpi : public ISpi {
public:
    // `bus` and `cs_pin` are injected (not hard-wired), so the same class serves any device on
    // any SPI port and the pin choice stays in the module that wires things together, like
    // TeensyUart(HardwareSerial&).
    //
    // `miso_pin`: the pin the bus reads from, when it is not the port's default. On the
    // Teensy 4.1, SPI1's default MISO is pin 1, and pin 39 is the alternate one: wiring MISO
    // to 39 without selecting it reads pin 1, and every read returns garbage (seen on the
    // board: "nRF24 not detected" with MISO on 39). The pin belongs to the bus, so every
    // device sharing a bus must pass the same value.
    // Chosen: a constructor argument with a "keep the default" value, so the pin choice stays
    // in the module's pins.hpp. Rejected: calling SPI1.setMISO() from the module (AGENTS.md:
    // SPIClass only in the HAL).
    static constexpr uint8_t DEFAULT_MISO = 0xFF;

    TeensySpi(SPIClass& bus, uint8_t cs_pin, SpiConfig config, uint8_t miso_pin = DEFAULT_MISO)
        : bus_(bus), cs_pin_(cs_pin), config_(config), miso_pin_(miso_pin) {}

    // Call once from setup(). Safe to call for several devices sharing a bus. Until then
    // transfer() refuses everything.
    void begin();

    bool transfer(const uint8_t* tx, uint8_t* rx, size_t len) override;

private:
    SPIClass& bus_;
    uint8_t cs_pin_;
    SpiConfig config_;
    uint8_t miso_pin_;
    bool begun_ = false;
};

}  // namespace hal

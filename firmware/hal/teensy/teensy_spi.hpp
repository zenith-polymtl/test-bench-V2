#pragma once
// Teensy 4.1 implementation of ISpi. The only place that touches SPIClass and the
// chip-select pin.
#include "hal/spi.hpp"

class SPIClass;  // Teensy core type (SPI, SPI1, SPI2), forward-declared.

namespace hal {

struct SpiBusPins {
    static constexpr uint8_t DEFAULT_PIN = 0xFF;

    uint8_t mosi = DEFAULT_PIN;
    uint8_t miso = DEFAULT_PIN;
    uint8_t sck = DEFAULT_PIN;

    static constexpr SpiBusPins withMiso(uint8_t pin) {
        return {DEFAULT_PIN, pin, DEFAULT_PIN};
    }
};

class TeensySpi : public ISpi {
public:
    // `bus`, `cs_pin` and optional alternate `bus_pins` are injected (not hard-wired), so
    // the same class serves any device on any SPI port and the pin choice stays in the module
    // that wires things together, like TeensyUart(HardwareSerial&).
    //
    // Chosen: pass alternate bus pins (e.g. SPI1 MISO 39 instead of the Teensy 4.1 default
    // pin 1) through TeensySpi instead of calling `SPI1.setMISO()` in the module, because
    // AGENTS.md forbids touching SPIClass directly outside the HAL.
    TeensySpi(SPIClass& bus, uint8_t cs_pin, SpiConfig config, SpiBusPins bus_pins = {})
        : bus_(bus), cs_pin_(cs_pin), config_(config), bus_pins_(bus_pins) {}

    // Call once from setup(). Safe to call for several devices sharing a bus. Until then
    // transfer() refuses everything.
    void begin();

    bool transfer(const uint8_t* tx, uint8_t* rx, size_t len) override;

private:
    SPIClass& bus_;
    uint8_t cs_pin_;
    SpiConfig config_;
    SpiBusPins bus_pins_;
    bool begun_ = false;
};

}  // namespace hal

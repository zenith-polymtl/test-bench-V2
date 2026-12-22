#pragma once
// Log sink that sends the lines over a UART, through the HAL (hal::IUart).
//
// Chosen: build on IUart, which is already non-blocking and all-or-nothing (a line is sent
// whole or refused, never cut in half). Outside the HAL nobody touches Serial (AGENTS.md).
// Rejected: calling Serial.print() directly (it can block when the buffer is full).
//
// Which physical port: the HAL's TeensyUart wraps a HardwareSerial (Serial1, Serial2...),
// e.g. a USB-serial adapter on a UART pair; TeensyUsbSerial wraps the Teensy's native USB
// `Serial` (read on the PC with `pio device monitor`).

#include "hal/uart.hpp"
#include "logging/log.hpp"

namespace logging {

class SerialSink : public ILogSink {
public:
    explicit SerialSink(hal::IUart& uart) : uart_(uart) {}

    bool tryWrite(const char* line, size_t len) override {
        return uart_.tryWrite(reinterpret_cast<const uint8_t*>(line), len);
    }

private:
    hal::IUart& uart_;
};

}  // namespace logging

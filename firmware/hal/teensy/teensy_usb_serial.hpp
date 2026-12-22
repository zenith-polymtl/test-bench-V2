#pragma once
// Teensy 4.1 implementation of IUart over the native USB port (the `Serial` object, a
// virtual COM port on the PC). The only place that touches usb_serial_class.
//
// Chosen: a separate class next to TeensyUart, because USB `Serial` is a usb_serial_class,
// not a HardwareSerial, so TeensyUart(HardwareSerial&) cannot take it. Being an IUart, it
// plugs into logging::SerialSink unchanged: the log reaches the PC over the same cable used
// to flash, no USB-serial adapter needed.
// Rejected: a template TeensyUart<Port> (the two ports block in different ways, see the
// .cpp, so the non-blocking checks are not the same). Rejected: Serial.print() in the
// modules (AGENTS.md: Serial only through the HAL; print() can block).

#include "hal/uart.hpp"

class usb_serial_class;  // Teensy core type (Serial), forward-declared.

namespace hal {

// How long DTR must have been raised before a line is sent. Needed because pyserial (so
// `pio device monitor`) raises DTR and THEN empties its input buffer when it opens the port:
// lines sent in between are discarded (read in pyserial's serialposix.py; the gap measured
// about 1 ms on macOS). Lost boot lines were seen on the board, but another monitor had the
// port open at the time, so this race is not proven to be their cause. The Teensy core
// waits 15 ms for the same reason (`operator bool`, usb_serial.h); 50 ms adds margin, still
// unnoticeable for a debug log. Provisional, not a requirement.
constexpr uint32_t USB_DTR_SETTLE_MS = 50;

class TeensyUsbSerial : public IUart {
public:
    explicit TeensyUsbSerial(usb_serial_class& port) : port_(port) {}

    // Refuses the line (returns false) when no program on the PC has had the port open for
    // USB_DTR_SETTLE_MS, or when the USB TX buffers lack room for the whole line. Never waits.
    // A refused line stays queued in the Logger, so the boot lines come out once a monitor
    // opens the port.
    bool tryWrite(const uint8_t* data, size_t len) override;

private:
    usb_serial_class& port_;
};

}  // namespace hal

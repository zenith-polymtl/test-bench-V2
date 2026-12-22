#include "hal/teensy/teensy_usb_serial.hpp"

#include <Arduino.h>

namespace hal {

bool TeensyUsbSerial::tryWrite(const uint8_t* data, size_t len) {
    if (len == 0) return true;
    if (data == nullptr) return false;

    // From the Teensy 4 core (cores/teensy4/usb_serial.c), read, not measured on hardware:
    // usb_serial_write() waits up to 120 ms (TX_TIMEOUT_MSEC) for a free TX buffer when the
    // PC is not reading. Two checks keep it from ever waiting:
    //
    // 1. DTR: the PC raises it when a program (pio device monitor...) opens the port. With
    //    nobody listening the line would only fill the buffers, so it is refused right away.
    //    It must also have been up for USB_DTR_SETTLE_MS (see the .hpp): the core stamps
    //    usb_cdc_line_rtsdtr_millis on every DTR / RTS change, the same value `operator bool`
    //    checks. Rejected: `operator bool` itself (calls yield(), and its 15 ms is fixed).
    // 2. availableForWrite(): free bytes in the TX buffers that write() can fill without
    //    waiting (core comment). The whole line must fit, all-or-nothing like TeensyUart.
    //
    // Rejected: Serial.write() alone, trusting its return value (it waits before returning).
    if (!port_.dtr()) return false;
    if (millis() - usb_cdc_line_rtsdtr_millis < USB_DTR_SETTLE_MS) return false;
    const int free_bytes = port_.availableForWrite();
    if (free_bytes < 0 || static_cast<size_t>(free_bytes) < len) return false;

    port_.write(data, len);
    return true;
}

}  // namespace hal

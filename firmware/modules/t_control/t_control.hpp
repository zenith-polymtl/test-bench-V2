#pragma once
#include <Arduino.h>
#include <SPI.h>

#include "pins.hpp"
#include "handshake.hpp"
#include "hal/nrf24.hpp"
#include "hal/teensy/teensy_clock.hpp"
#include "hal/teensy/teensy_gpio.hpp"
#include "hal/teensy/teensy_spi.hpp"
#include "hal/teensy/teensy_uart.hpp"
#include "logging/log.hpp"
#include "logging/serial_sink.hpp"
#include "protocol/messages.hpp"
#include "modules/shared/interfaces.hpp"

namespace t_control {
  // Baud rate of the debug log. Provisional: not a requirement, any rate the adapter supports.
  constexpr uint32_t LOG_BAUD_BPS = 115200;

  class Tcontrol { 
    public:
      void setup();
      void loop();

    private:
      hal::TeensyClock clock_;
      hal::TeensyGpio gpio_;
      // Debug log on Serial1 (pins 0 / 1, free on this board), read through a USB-serial
      // adapter. Port à confirmer. The Teensy's USB `Serial` has no HAL wrapper yet.
      hal::TeensyUart log_uart_{Serial1};
      logging::SerialSink log_sink_{log_uart_};
      logging::Logger logger_{clock_, log_sink_};
      hal::TeensySpi nrf_spi{SPI1, pins::NRF_CS, nrf24::SPI_CONFIG};
      nrf24::Transmitter radio{nrf_spi, gpio_, clock_, pins::NRF_CE};
      Handshake handshake{radio, clock_, logger_};
      bool radio_wired = false;
  };
}  // namespace t_control


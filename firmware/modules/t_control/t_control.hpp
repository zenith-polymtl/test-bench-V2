#pragma once
#include <Arduino.h>
#include <SPI.h>

#include "pins.hpp"
#include "handshake.hpp"
#include "hal/nrf24.hpp"
#include "hal/teensy/teensy_clock.hpp"
#include "hal/teensy/teensy_gpio.hpp"
#include "hal/teensy/teensy_spi.hpp"
#include "hal/teensy/teensy_usb_serial.hpp"
#include "logging/log.hpp"
#include "logging/serial_sink.hpp"
#include "protocol/messages.hpp"
#include "modules/shared/interfaces.hpp"
#include "modules/shared/radio_starter.hpp"

namespace t_control {
  class Tcontrol { 
    public:
      void setup();
      void loop();

    private:
      hal::TeensyClock clock_;
      hal::TeensyGpio gpio_;
      // Debug log on the native USB port (`Serial`), read on the PC with
      // `pio device monitor -e tcontrol`, over the same cable used to flash.
      // Rejected: Serial1 + a USB-serial adapter (extra hardware on the bench for a debug log).
      hal::TeensyUsbSerial log_uart_{Serial};
      logging::SerialSink log_sink_{log_uart_};
      logging::Logger logger_{clock_, log_sink_};
      hal::TeensySpi nrf_spi{
          SPI1, pins::NRF_CS, nrf24::SPI_CONFIG,
          hal::SpiBusPins::withMiso(pins::SPI1_MISO)};
      nrf24::Transmitter radio{nrf_spi, gpio_, clock_, pins::NRF_CE};
      shared::RadioStarter radio_starter{radio, clock_, logger_};
      Handshake handshake{radio, clock_, logger_};
      bool radio_wired = false;
      bool search_started = false;
  };
}  // namespace t_control


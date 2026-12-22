#pragma once
#include <Arduino.h>
#include <SPI.h>
#include <string.h>

#include "pins.hpp"
#include "self_test.hpp"
#include "hal/nrf24.hpp"
#include "hal/teensy/teensy_clock.hpp"
#include "hal/teensy/teensy_gpio.hpp"
#include "hal/teensy/teensy_spi.hpp"
#include "hal/teensy/teensy_uart.hpp"
#include "logging/log.hpp"
#include "logging/serial_sink.hpp"
#include "protocol/messages.hpp"
#include "modules/shared/interfaces.hpp"

namespace t_bench {
  // Baud rate of the debug log. Provisional: not a requirement, any rate the adapter supports.
  constexpr uint32_t LOG_BAUD_BPS = 115200;

  class Tbench {
    public:
      void setup();
      void poll();
    
    private:
      bool radio_wired_ = false;
      SelfTestResult result_ = {};
      // TODO: replace with a real self test
      StubSelfTest self_test_;
      hal::TeensyClock clock_;
      hal::TeensyGpio gpio_;
      // Debug log on Serial3 (pins 15 RX / 14 TX, unused in the pin table), read through a
      // USB-serial adapter. Serial1 is the link to the Raspberry Pi. Port à confirmer. The
      // Teensy's USB `Serial` has no HAL wrapper yet.
      hal::TeensyUart log_uart_{Serial3};
      logging::SerialSink log_sink_{log_uart_};
      logging::Logger logger_{clock_, log_sink_};
      hal::TeensySpi nrf_spi_{SPI1, pins::NRF_CS, nrf24::SPI_CONFIG};
      nrf24::Receiver radio_{nrf_spi_, gpio_, clock_, pins::NRF_CE}; 
      
      void pollRadio();
      void onFrame();
  };
}

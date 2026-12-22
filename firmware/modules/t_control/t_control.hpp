#pragma once
#include <Arduino.h>
#include <SPI.h>

#include "pins.hpp"
#include "handshake.hpp"
#include "hal/nrf24.hpp"
#include "hal/teensy/teensy_clock.hpp"
#include "hal/teensy/teensy_gpio.hpp"
#include "hal/teensy/teensy_spi.hpp"
#include "protocol/messages.hpp"
#include "modules/shared/interfaces.hpp"

namespace t_control {
  class Tcontrol { 
    public:
      void setup();
      void loop();

    private:
      hal::TeensyClock clock_;
      hal::TeensyGpio gpio_;
      hal::TeensySpi nrf_spi{SPI1, pins::NRF_CS, nrf24::SPI_CONFIG};
      nrf24::Transmitter radio{nrf_spi, gpio_, clock_, pins::NRF_CE};
      Handshake handshake{radio, clock_};
      bool radio_wired = false;
  };
}  // namespace t_control


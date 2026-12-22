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
#include "protocol/messages.hpp"
#include "modules/shared/interfaces.hpp"

namespace t_bench {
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
      hal::TeensySpi nrf_spi_{SPI1, pins::NRF_CS, nrf24::SPI_CONFIG};
      nrf24::Receiver radio_{nrf_spi_, gpio_, clock_, pins::NRF_CE}; 
      
      void onFrame();
  };
}

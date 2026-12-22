#include <Arduino.h>
#include <SPI.h>

#include "t_bench.hpp"
#include "hal/teensy/teensy_clock.hpp"
#include "hal/teensy/teensy_gpio.hpp"
#include "hal/teensy/teensy_spi.hpp"
#include "hal/teensy/teensy_usb_serial.hpp"
#include "logging/serial_sink.hpp"

namespace {
  hal::TeensyClock teensy_clock;
  hal::TeensyGpio teensy_gpio;
  hal::TeensySpi nrf_spi{
      SPI1, t_bench::pins::NRF_CS, nrf24::SPI_CONFIG,
      hal::SpiBusPins::withMiso(t_bench::pins::SPI1_MISO)};
  nrf24::Receiver radio{nrf_spi, teensy_gpio, teensy_clock, t_bench::pins::NRF_CE};

  hal::TeensyUsbSerial log_uart{Serial};
  logging::SerialSink log_sink{log_uart};
  logging::Logger logger{teensy_clock, log_sink};

  t_bench::StubSelfTest self_test;

  t_bench::Tbench bench{radio, teensy_clock, logger, self_test};
}

void setup() {
  // USB `Serial` needs no begin(): the core starts it before setup().
  // Boot greeting with the build time, to confirm the new firmware is the one running.
  LOG_INFO(logger, "hi from the sensor Teensy (built %s %s)", __DATE__, __TIME__);

  if (t_bench::pins::isAssigned(t_bench::pins::NRF_CS)
      && t_bench::pins::isAssigned(t_bench::pins::NRF_CE)) {
    nrf_spi.begin();
  }

  bench.setup();
}

void loop() {
  bench.poll();
}

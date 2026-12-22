#include "t_control.hpp"

namespace t_control {

  void Tcontrol::setup() {
    // USB `Serial` needs no begin(): the core starts it before setup().

    // Boot greeting with the build time, to confirm the new firmware is the one running.
    // On USB it stays queued (log.hpp) until a monitor opens the port, so it is not missed.
    LOG_INFO(logger_, "hi from the control Teensy (built %s %s)", __DATE__, __TIME__);

    radio_wired = pins::isAssigned(pins::NRF_CS) 
               && pins::isAssigned(pins::NRF_CE);
    if (!radio_wired) {
      LOG_WARN(logger_, "nRF24 pins unassigned, radio disabled");
      return;
    }

    nrf_spi.begin();
    // The radio itself is started from loop() by radio_starter, which retries until the
    // chip answers.
  }

  void Tcontrol::loop() {
    if (radio_wired && radio_starter.update()) {
      // TEMPORARY, for the hardware test: the search starts as soon as the radio is up and
      // never gives up. The real trigger is the start button (PRE-03), bounded by ABT-01.
      if (!search_started) {
        handshake.start();
        search_started = true;
      }
      radio.poll();
      handshake.update(false);
    }
    logger_.flush();   // logging comes last in the loop
  }
}

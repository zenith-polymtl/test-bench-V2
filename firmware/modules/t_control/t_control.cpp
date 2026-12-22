#include "t_control.hpp"

namespace t_control {

  void Tcontrol::setup() {
    log_uart_.begin(LOG_BAUD_BPS);   // first, so the lines below can leave

    radio_wired = pins::isAssigned(pins::NRF_CS) 
               && pins::isAssigned(pins::NRF_CE);
    if (!radio_wired) {
      LOG_WARN(logger_, "nRF24 pins unassigned, radio disabled");
      return;
    }

    nrf_spi.begin();
    if (radio.begin()) LOG_INFO(logger_, "nRF24 ready");
    else LOG_ERROR(logger_, "nRF24 not detected, check the wiring");

    // TEMPORARY, for the hardware test: the real trigger is the start button (PRE-03).
    handshake.start();
  }

  void Tcontrol::loop() {
    if (radio_wired) {
      radio.poll();
      handshake.update(false);
    }
    logger_.flush();   // logging comes last in the loop
  }
}

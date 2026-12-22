#include "t_control.hpp"

namespace t_control {

  void Tcontrol::setup() {
    radio_wired = pins::isAssigned(pins::NRF_CS) 
               && pins::isAssigned(pins::NRF_CE);
    if (!radio_wired) return;

    nrf_spi.begin();
    radio.begin();
  }

  void Tcontrol::loop() {
    if (!radio_wired) return;
    radio.poll();
    handshake.update(false);
  }
}

#pragma once
#include <string.h>

#include "pins.hpp"
#include "self_test.hpp"
#include "hal/clock.hpp"
#include "hal/nrf24.hpp"
#include "logging/log.hpp"
#include "protocol/messages.hpp"

namespace t_bench {
  // Baud rate of the debug log. Provisional: not a requirement, any rate the adapter supports.
  constexpr uint32_t LOG_BAUD_BPS = 115200;

  // How long a refused HSK_RESP keeps being retried before it is dropped. Provisional: the
  // handshake timeout is an open point (ABT-01, à confirmer); 500 ms is 10 command periods.
  // Chosen: a time bound, because one loop() pass lasts microseconds, so a count of attempts
  // would run out almost at once. Rejected: retrying forever, a stale reply could leave much
  // later and describe a state that no longer holds.
  constexpr uint32_t HSK_RESP_RETRY_WINDOW_MS = 500;

  class Tbench {
    public:
      Tbench(nrf24::Receiver& radio,
             hal::IClock& clock,
             logging::Logger& logger,
             ISelfTest& self_test)
             : radio_(radio),
               clock_(clock),
               logger_(logger),
               self_test_(self_test)
      {}
      void setup();
      void poll();

    private:
      nrf24::Receiver& radio_;
      hal::IClock& clock_;
      logging::Logger& logger_;
      ISelfTest& self_test_;

      bool radio_wired_ = false;
      SelfTestResult result_ = {};

      protocol::HskResp pending_resp_ = {};
      bool resp_pending_ = false;
      bool resp_refusal_logged_ = false;
      uint32_t resp_pending_since_ms_ = 0;

      void pollRadio();
      void trySendResp();
      void onFrame();
  };
}

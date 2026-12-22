#include "t_bench.hpp"

namespace t_bench {
  void Tbench::setup() {
    log_uart_.begin(LOG_BAUD_BPS);   // first, so the lines below can leave

    radio_wired_ = pins::isAssigned(pins::NRF_CS)
               && pins::isAssigned(pins::NRF_CE);
    if (!radio_wired_) {
      LOG_WARN(logger_, "nRF24 pins unassigned, radio disabled");
      return;
    }

    nrf_spi_.begin();
    if (radio_.begin()) LOG_INFO(logger_, "nRF24 ready");
    else LOG_ERROR(logger_, "nRF24 not detected, check the wiring");
  }

  void Tbench::poll() {
      pollRadio();
      trySendResp();
      logger_.flush();   // logging comes last in the loop
  }

  void Tbench::pollRadio() {
      if (!radio_wired_) return;
      radio_.poll();   

      nrf24::Frame frames[nrf24::FIFO_DEPTH];
      const size_t n = radio_.receive(frames);

      // TODO: scan all n frames for CMD_KILL here, before handling any other

      for (size_t i = 0; i < n; i++) {
          if (frames[i].len != sizeof(protocol::CmdStart)) {
              LOG_WARN(logger_, "dropped frame with unexpected length %u", static_cast<unsigned>(frames[i].len));
              continue;
          }

          protocol::CmdStart msg;
          memcpy(&msg, frames[i].data, sizeof(msg));

          if (msg.hdr.type == static_cast<uint8_t>(protocol::MsgType::CMD_START))
              onFrame();
      }
  }

  void Tbench::onFrame() {
    LOG_INFO(logger_, "CMD_START received");
    self_test_.poll(result_);
    LOG_INFO(logger_, "self-test %s (fail_mask=0x%04x)", result_.passed ? "passed" : "FAILED",
             static_cast<unsigned>(result_.fail_mask));

    protocol::HskResp resp{};
    resp.type          = static_cast<uint8_t>(protocol::MsgType::HSK_RESP);
    resp.state         = static_cast<uint8_t>(result_.passed ? protocol::SystemState::LINK
                                                     : protocol::SystemState::SHUTDOWN);
    resp.error_code    = static_cast<uint16_t>(protocol::ErrorCode::NONE);
    resp.selftest_fail = result_.fail_mask;
    resp.cells         = result_.cells;
    resp.fw_version    = protocol::PROTOCOL_VERSION;
    resp.voltage       = result_.voltage;

    // Handed to the radio by trySendResp(), which retries if the radio refuses. A new
    // CMD_START replaces a reply still waiting: the controller repeating it means it is
    // still waiting for the answer, so the latest one is the one to send.
    pending_resp_ = resp;
    resp_pending_ = true;
    resp_refusal_logged_ = false;
    resp_pending_since_ms_ = clock_.nowMs();
  }

  // Called every loop(). queueAckPayload() can refuse (too early, already queued, TX FIFO
  // full) and the reply is sent only once, so a refusal must not lose it. Retried until the
  // radio accepts it, but no longer than HSK_RESP_RETRY_WINDOW_MS.
  void Tbench::trySendResp() {
    if (!resp_pending_) return;

    if (radio_.queueAckPayload(&pending_resp_, sizeof(pending_resp_))) {
      LOG_INFO(logger_, "HSK_RESP queued (state=%u)", static_cast<unsigned>(pending_resp_.state));
      resp_pending_ = false;
      return;
    }

    if (!resp_refusal_logged_) {   // once, not at every loop pass
      LOG_WARN(logger_, "HSK_RESP refused by the radio, retrying");
      resp_refusal_logged_ = true;
    }
    if (clock_.nowMs() - resp_pending_since_ms_ >= HSK_RESP_RETRY_WINDOW_MS) {   // unsigned subtraction
      LOG_ERROR(logger_, "HSK_RESP dropped after %u ms, the radio kept refusing it",
                static_cast<unsigned>(HSK_RESP_RETRY_WINDOW_MS));
      resp_pending_ = false;
    }
  }
}

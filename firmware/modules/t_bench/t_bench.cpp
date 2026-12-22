#include "t_bench.hpp"

namespace t_bench {
  void Tbench::setup() {
    radio_wired_ = pins::isAssigned(pins::NRF_CS)
               && pins::isAssigned(pins::NRF_CE);
    if (!radio_wired_) return;

    nrf_spi_.begin();
    radio_.begin();
  }

  void Tbench::poll() {
      if (!radio_wired_) return;
      radio_.poll();   

      nrf24::Frame frames[nrf24::FIFO_DEPTH];
      const size_t n = radio_.receive(frames);

      // TODO: scan all n frames for CMD_KILL here, before handling any other

      for (size_t i = 0; i < n; i++) {
          if (frames[i].len != sizeof(protocol::CmdStart)) continue;

          protocol::CmdStart msg;
          memcpy(&msg, frames[i].data, sizeof(msg));

          if (msg.hdr.type == static_cast<uint8_t>(protocol::MsgType::CMD_START))
              onFrame();
      }
  }

  void Tbench::onFrame() {
    self_test_.poll(result_);

    protocol::HskResp resp{};
    resp.type          = static_cast<uint8_t>(protocol::MsgType::HSK_RESP);
    resp.state         = static_cast<uint8_t>(result_.passed ? protocol::SystemState::LINK
                                                     : protocol::SystemState::SHUTDOWN);
    resp.error_code    = static_cast<uint16_t>(protocol::ErrorCode::NONE);
    resp.selftest_fail = result_.fail_mask;
    resp.cells         = result_.cells;
    resp.fw_version    = protocol::PROTOCOL_VERSION;
    resp.voltage       = result_.voltage;

    // TODO: queueAckPayload() can refuse (too early, already queued, TX FIFO full) and
    // HSK_RESP is only sent once, so a refusal loses it. Keep resp in a member and retry
    // every loop until it returns true.
    radio_.queueAckPayload(&resp, sizeof(resp));
  }
}

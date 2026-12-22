#pragma once

#include "hal/nrf24.hpp"
#include "hal/clock.hpp"
#include "protocol/messages.hpp"
#include "modules/shared/interfaces.hpp"

namespace t_control {

  class Handshake {
    public:
        Handshake(nrf24::Transmitter& radio, hal::IClock& clock) : radio_(radio), clock_(clock) {}

        void start() {
            state_ = HandshakeState::Sending;
            last_send_us_ = clock_.nowUs() - nrf24::COMMAND_PERIOD_US;  
        }

        HandshakeState update(bool arming_switch_on) {
            if (state_ != HandshakeState::Sending) return state_;

            nrf24::Frame ack; 
            bool has_ack = false;
            if (radio_.update(ack, has_ack) == nrf24::TxResult::Delivered && has_ack)
                handleAck();
            if (state_ != HandshakeState::Sending) return state_;

            if (clock_.nowUs() - last_send_us_ >= nrf24::COMMAND_PERIOD_US) {   // 20 Hz (TX-01)
                const protocol::CmdStart msg = makeCmdStart(arming_switch_on);
                if (radio_.send(&msg, sizeof(msg))) last_send_us_ = clock_.nowUs();
            }
            return state_;
        }

    private:
        // TODO: type, length, fw_version, state checks as before
        void static handleAck() {}
        nrf24::Transmitter& radio_;
        hal::IClock& clock_;
        HandshakeState state_ = HandshakeState::Idle;
        uint32_t last_send_us_ = 0;
        protocol::CmdStart static makeCmdStart(bool arming_switch_status) {
            protocol::CmdStart msg{};   // zero-filled, so seq = 0 (HSK-02)
            msg.hdr.type  = static_cast<uint8_t>(protocol::MsgType::CMD_START);
            // The flag is a state sent in every command (messages.md 3.1). The bench refuses
            // the start if it is set (PRE-04); the reserved bits stay 0.
            msg.hdr.flags = arming_switch_status ? protocol::cmd_flags::ARMING_SWITCH_ON : 0;
            return msg;
        }
    };
}

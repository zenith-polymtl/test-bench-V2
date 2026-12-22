#pragma once

#include <string.h>

#include "hal/nrf24.hpp"
#include "hal/clock.hpp"
#include "protocol/messages.hpp"
#include "logging/log.hpp"
#include "modules/shared/interfaces.hpp"
#include "modules/shared/radio_starter.hpp"

namespace t_control {

  // How often the search is summed up in the log. Provisional, test only, not a requirement.
  constexpr uint32_t SEARCH_LOG_PERIOD_MS = 1000;

  class Handshake {
    public:
        Handshake(nrf24::Transmitter& radio, hal::IClock& clock, logging::Logger& logger)
            : radio_(radio), clock_(clock), logger_(logger) {}

        // Starts the search: CMD_START at 20 Hz until the bench answers, with no time limit.
        // TEST PURPOSES ONLY: ABT-01 requires a maximum delay per step (à confirmer) and an
        // abort past it; endless searching stands in until that delay is decided.
        void start() {
            state_ = HandshakeState::Sending;
            LOG_INFO(logger_, "handshake: searching for the bench");
            last_send_us_ = clock_.nowUs() - nrf24::COMMAND_PERIOD_US;
            start_ms_ = clock_.nowMs();
            last_summary_ms_ = start_ms_;
            sent_ = 0;
            acked_ = 0;
        }

        HandshakeState state() const { return state_; }
        uint32_t sent() const { return sent_; }
        uint32_t acked() const { return acked_; }

        HandshakeState update(bool arming_switch_on) {
            if (state_ != HandshakeState::Sending) return state_;

            nrf24::Frame ack; 
            bool has_ack = false;
            const nrf24::TxResult result = radio_.update(ack, has_ack);
            // A try that is not acked is not logged one by one: at 20 Hz that is 20 lines a
            // second. The search is summed up once per SEARCH_LOG_PERIOD_MS instead.
            if (result == nrf24::TxResult::Delivered) {
                acked_++;
                if (has_ack) {
                    LOG_INFO(logger_, "handshake: reply received (%u bytes)", static_cast<unsigned>(ack.len));
                    handleAck(ack);
                }
                // Acked without a reply: the bench heard it. Its HSK_RESP rides on the ack of
                // the NEXT CMD_START (nRF24 ack payload), so keep sending.
            }
            if (state_ != HandshakeState::Sending) return state_;

            if (clock_.nowUs() - last_send_us_ >= nrf24::COMMAND_PERIOD_US) {   // 20 Hz (TX-01)
                const protocol::CmdStart msg = makeCmdStart(arming_switch_on);
                if (radio_.send(&msg, sizeof(msg))) {
                    last_send_us_ = clock_.nowUs();
                    sent_++;
                }
            }

            const uint32_t now_ms = clock_.nowMs();
            if (now_ms - last_summary_ms_ >= SEARCH_LOG_PERIOD_MS) {   // unsigned subtraction
                last_summary_ms_ = now_ms;
                LOG_INFO(logger_, "handshake: searching, %lu sent, %lu acked (%lu s)",
                         static_cast<unsigned long>(sent_), static_cast<unsigned long>(acked_),
                         static_cast<unsigned long>((now_ms - start_ms_) / 1000));
                shared::logRadioSnapshot(radio_, logger_);   // test purposes
            }
            return state_;
        }

    private:
        // Reads the reply to CMD_START (HSK-01, messages.md 4.2). Anything that is not a
        // well-formed HSK_RESP is ignored and the handshake keeps waiting. A well-formed one
        // ends it: Done if the bench is ready, Failed otherwise.
        void handleAck(const nrf24::Frame& ack) {
            if (ack.len != sizeof(protocol::HskResp)) {
                LOG_WARN(logger_, "handshake: reply ignored, unexpected length %u", static_cast<unsigned>(ack.len));
                return;
            }
            protocol::HskResp resp;
            memcpy(&resp, ack.data, sizeof(resp));
            if (resp.type != static_cast<uint8_t>(protocol::MsgType::HSK_RESP)) {
                LOG_WARN(logger_, "handshake: reply ignored, type 0x%02x is not HSK_RESP", static_cast<unsigned>(resp.type));
                return;
            }

            // Other formats cannot be trusted, so refuse to continue (messages.md 4.2).
            if (resp.fw_version != protocol::PROTOCOL_VERSION) {
                LOG_ERROR(logger_, "handshake: bench fw_version %u, ours %u",
                          static_cast<unsigned>(resp.fw_version), static_cast<unsigned>(protocol::PROTOCOL_VERSION));
                state_ = HandshakeState::Failed;
                return;
            }

            // Fail-safe (SUR-04): only a clean LINK counts as ready. SHUTDOWN is a refusal or a
            // failed self-test; LINK together with failed checks is contradictory, so invalid.
            const bool ready = resp.state == static_cast<uint8_t>(protocol::SystemState::LINK)
                            && resp.selftest_fail == 0;
            if (ready) {
                LOG_INFO(logger_, "handshake: bench ready (cells=%u, voltage=%u x 0.01 V)",
                         static_cast<unsigned>(resp.cells), static_cast<unsigned>(resp.voltage));
                state_ = HandshakeState::Done;
            } else {
                LOG_ERROR(logger_, "handshake: bench refused (state=%u, error=0x%04x, failed checks=0x%04x)",
                          static_cast<unsigned>(resp.state), static_cast<unsigned>(resp.error_code),
                          static_cast<unsigned>(resp.selftest_fail));
                state_ = HandshakeState::Failed;
            }
        }
        nrf24::Transmitter& radio_;
        hal::IClock& clock_;
        logging::Logger& logger_;
        HandshakeState state_ = HandshakeState::Idle;
        uint32_t last_send_us_ = 0;
        uint32_t start_ms_ = 0;
        uint32_t last_summary_ms_ = 0;
        uint32_t sent_ = 0;    // CMD_START handed to the radio since start()
        uint32_t acked_ = 0;   // of those, acknowledged by the bench's radio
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

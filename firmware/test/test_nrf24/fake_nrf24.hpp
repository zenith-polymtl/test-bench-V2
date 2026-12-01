#pragma once
// Fake nRF24L01 behind MockSpi: registers, FIFOs and STATUS, enough to test the driver.
// It encodes OUR READING of the datasheet (in particular the ack payload life cycle in
// onAirReceive()): it proves the driver is consistent with that reading, not that the real
// chip behaves this way. To check on hardware.
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "hal/mock/mock_spi.hpp"
#include "hal/nrf24.hpp"
#include "hal/nrf24_registers.hpp"

namespace fake {

using nrf24::Frame;
namespace reg = nrf24::reg;
namespace cmd = nrf24::cmd;
namespace bits = nrf24::bits;

struct Fifo {
    Frame items[nrf24::FIFO_DEPTH] = {};
    size_t count = 0;

    bool push(const uint8_t* data, size_t len) {
        if (count >= nrf24::FIFO_DEPTH) return false;
        memcpy(items[count].data, data, len);
        items[count].len = static_cast<uint8_t>(len);
        count++;
        return true;
    }
    void pop() {
        if (count == 0) return;
        for (size_t i = 1; i < count; i++) items[i - 1] = items[i];
        count--;
    }
};

struct Chip {
    // --- Test controls ---
    bool present = true;
    uint8_t absent_byte = 0x00;  // what MISO reads when absent (0x00 or 0xFF)
    bool plus = true;            // false: FEATURE / DYNPD locked until ACTIVATE
    uint8_t forced_width = 0;    // non zero: R_RX_PL_WID answers this

    // --- State ---
    uint8_t regs[0x20] = {};
    uint8_t rx_addr_p0[nrf24::ADDRESS_BYTES] = {};
    uint8_t tx_addr[nrf24::ADDRESS_BYTES] = {};
    uint8_t irq = 0;
    bool activated = false;
    Fifo rx;
    Fifo tx;
    bool ack_in_flight = false;
    unsigned flush_tx_count = 0;
    unsigned flush_rx_count = 0;
    unsigned payload_writes = 0;
    uint8_t last_payload_command = 0;
    bool resend_triggered = false;  // MAX_RT cleared with the packet still queued

    void attach(hal::MockSpi& spi) { spi.setResponder(&Chip::respond, this); }

    // Power loss: registers back to reset values, FIFOs empty.
    void reset() {
        memset(regs, 0, sizeof(regs));
        irq = 0;
        activated = false;
        rx.count = 0;
        tx.count = 0;
        ack_in_flight = false;
    }

    // Receiver side: a NEW command arrives. The reply sent with the previous command is now
    // confirmed and removed; the next queued one leaves with this ack. Returns false if no
    // reply was attached.
    bool onAirReceive(const void* data, size_t len, Frame& reply) {
        if (ack_in_flight) {
            tx.pop();
            ack_in_flight = false;
        }
        rx.push(static_cast<const uint8_t*>(data), len);
        irq |= bits::ST_RX_DR;
        if (tx.count == 0) return false;
        reply = tx.items[0];
        ack_in_flight = true;
        return true;
    }

    // Transmitter side: the packet was acked, with an optional reply.
    void onAirDelivered(const void* reply, size_t len) {
        tx.pop();
        irq |= bits::ST_TX_DS;
        if (reply != nullptr) {
            rx.push(static_cast<const uint8_t*>(reply), len);
            irq |= bits::ST_RX_DR;
        }
    }

    // Transmitter side: every retransmission failed. The packet stays in the TX FIFO.
    void onAirMaxRetries() { irq |= bits::ST_MAX_RT; }

    uint8_t status() const {
        uint8_t value = irq;
        const uint8_t pipe = rx.count > 0 ? 0 : bits::RX_P_NO_EMPTY;
        value |= static_cast<uint8_t>(pipe << bits::ST_RX_P_NO_SHIFT);
        if (tx.count >= nrf24::FIFO_DEPTH) value |= bits::ST_TX_FULL;
        return value;
    }

private:
    static void respond(void* ctx, const uint8_t* in, uint8_t* out, size_t len) {
        static_cast<Chip*>(ctx)->handle(in, out, len);
    }

    void handle(const uint8_t* in, uint8_t* out, size_t len) {
        if (!present) {
            memset(out, absent_byte, len);
            return;
        }
        out[0] = status();  // always shifted out while the command byte goes in
        const uint8_t c = in[0];
        if ((c & 0xE0) == cmd::R_REGISTER) {
            readReg(c & cmd::REGISTER_MASK, out + 1, len - 1);
        } else if ((c & 0xE0) == cmd::W_REGISTER) {
            writeReg(c & cmd::REGISTER_MASK, in + 1, len - 1);
        } else if (c == cmd::ACTIVATE) {
            if (!plus && len == 2 && in[1] == cmd::ACTIVATE_KEY) activated = !activated;
        } else if (c == cmd::R_RX_PL_WID) {
            if (len > 1) out[1] = forced_width != 0 ? forced_width : rx.items[0].len;
        } else if (c == cmd::R_RX_PAYLOAD) {
            if (rx.count > 0) memcpy(out + 1, rx.items[0].data, len - 1);
            rx.pop();
        } else if (c == cmd::W_TX_PAYLOAD || (c & 0xF8) == cmd::W_ACK_PAYLOAD) {
            payload_writes++;
            last_payload_command = c;
            tx.push(in + 1, len - 1);
        } else if (c == cmd::FLUSH_TX) {
            flush_tx_count++;
            tx.count = 0;
            ack_in_flight = false;
        } else if (c == cmd::FLUSH_RX) {
            flush_rx_count++;
            rx.count = 0;
        }
    }

    uint8_t* addressRegister(uint8_t address) {
        if (address == reg::RX_ADDR_P0) return rx_addr_p0;
        if (address == reg::TX_ADDR) return tx_addr;
        return nullptr;
    }

    void readReg(uint8_t address, uint8_t* out, size_t len) {
        if (const uint8_t* a = addressRegister(address)) {
            memcpy(out, a, len);
        } else if (len > 0) {
            out[0] = address == reg::STATUS ? status() : regs[address];
        }
    }

    void writeReg(uint8_t address, const uint8_t* in, size_t len) {
        if (uint8_t* a = addressRegister(address)) {
            memcpy(a, in, len);
            return;
        }
        if (len == 0) return;
        if (address == reg::STATUS) {
            if ((in[0] & irq & bits::ST_MAX_RT) != 0 && tx.count > 0) resend_triggered = true;
            irq &= static_cast<uint8_t>(~(in[0] & bits::ST_IRQ_FLAGS));
            return;
        }
        const bool locked = !plus && !activated;
        if (locked && (address == reg::FEATURE || address == reg::DYNPD)) return;
        regs[address] = in[0];
    }
};

}  // namespace fake

#pragma once
// nRF24L01(+) SPI commands, register addresses and bits (only what the driver uses).
// Values cross-checked with nRF24L01.h of the RF24 library 1.4.11.
//
// Why not include that header: it #defines short names (ARD, ARC, AW, CD, RX_DR, EN_AA, ...)
// as macros, which would silently break any C++ identifier with the same name.
#include <stdint.h>

namespace nrf24 {

namespace cmd {
constexpr uint8_t R_REGISTER = 0x00;  // OR with the register address
constexpr uint8_t W_REGISTER = 0x20;  // OR with the register address
constexpr uint8_t ACTIVATE = 0x50;    // non-plus chips only: unlocks FEATURE / DYNPD
constexpr uint8_t ACTIVATE_KEY = 0x73;
constexpr uint8_t R_RX_PL_WID = 0x60;  // width of the oldest received payload
constexpr uint8_t R_RX_PAYLOAD = 0x61;
constexpr uint8_t W_TX_PAYLOAD = 0xA0;
constexpr uint8_t W_ACK_PAYLOAD = 0xA8;  // OR with the pipe number
constexpr uint8_t FLUSH_TX = 0xE1;
constexpr uint8_t FLUSH_RX = 0xE2;
constexpr uint8_t NOP = 0xFF;  // does nothing; the chip still answers with STATUS
constexpr uint8_t REGISTER_MASK = 0x1F;
}  // namespace cmd

namespace reg {
constexpr uint8_t CONFIG = 0x00;
constexpr uint8_t EN_AA = 0x01;
constexpr uint8_t EN_RXADDR = 0x02;
constexpr uint8_t SETUP_AW = 0x03;
constexpr uint8_t SETUP_RETR = 0x04;
constexpr uint8_t RF_CH = 0x05;
constexpr uint8_t RF_SETUP = 0x06;
constexpr uint8_t STATUS = 0x07;
constexpr uint8_t OBSERVE_TX = 0x08;  // PLOS_CNT (lost packets, bits 7:4) | ARC_CNT (retries, 3:0)
constexpr uint8_t RPD = 0x09;         // bit 0: a carrier >= -64 dBm was seen during the last RX
constexpr uint8_t RX_ADDR_P0 = 0x0A;
constexpr uint8_t TX_ADDR = 0x10;
constexpr uint8_t FIFO_STATUS = 0x17;
constexpr uint8_t DYNPD = 0x1C;
constexpr uint8_t FEATURE = 0x1D;
}  // namespace reg

namespace bits {
// CONFIG
constexpr uint8_t PRIM_RX = 1u << 0;
constexpr uint8_t PWR_UP = 1u << 1;
constexpr uint8_t CRC_2_BYTES = 1u << 2;
constexpr uint8_t EN_CRC = 1u << 3;
// STATUS
constexpr uint8_t ST_TX_FULL = 1u << 0;
constexpr uint8_t ST_RX_P_NO_SHIFT = 1;
constexpr uint8_t ST_RX_P_NO_MASK = 0x07;
constexpr uint8_t ST_MAX_RT = 1u << 4;
constexpr uint8_t ST_TX_DS = 1u << 5;
constexpr uint8_t ST_RX_DR = 1u << 6;
constexpr uint8_t ST_RESERVED = 1u << 7;  // always 0 on a live chip
constexpr uint8_t ST_IRQ_FLAGS = ST_MAX_RT | ST_TX_DS | ST_RX_DR;  // write 1 to clear
constexpr uint8_t RX_P_NO_EMPTY = 0x07;
// RF_SETUP
constexpr uint8_t RF_LNA_HCURR = 1u << 0;  // non-plus chips; "don't care" on the plus
constexpr uint8_t RF_PWR_SHIFT = 1;
constexpr uint8_t RF_DR_HIGH = 1u << 3;
constexpr uint8_t RF_DR_LOW = 1u << 5;
// FEATURE
constexpr uint8_t EN_ACK_PAY = 1u << 1;
constexpr uint8_t EN_DPL = 1u << 2;
// SETUP_RETR
constexpr uint8_t ARD_SHIFT = 4;
}  // namespace bits

}  // namespace nrf24

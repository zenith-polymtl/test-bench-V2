#pragma once
// Pin map of the CONTROL Teensy (operator interface). The nRF24 pins come from the team's pin
// table, checked against the real wiring (CE differs, see below); every other value is a
// placeholder (à confirmer).
//
// Choices (AGENTS.md: "Document implementation choices")
//   Chosen: one `constexpr uint8_t` per signal, in one header per board.
//   Why: IGpio, TeensySpi and nrf24::Transmitter all take a raw `uint8_t` pin, so no cast is
//   needed; the two boards have different maps; AGENTS.md asks for named constexpr values.
//   Rejected: `enum class Pin` (needs a static_cast at every call, and does not stop CE / CS
//   from being swapped since both would be a `Pin`). Revisit only if the HAL takes a Pin type.
//
// Fail-safe default: every pin is UNASSIGNED, which is >= hal::GPIO_PIN_COUNT, so IGpio
// refuses it (gpio.hpp). Using a pin that was never filled in fails visibly instead of
// driving a wrong pin. Replace the value and drop the "à confirmer" mark once checked on the
// real wiring, and say so in the PR.
#include <stdint.h>

#include "hal/gpio.hpp"

namespace t_control {
namespace pins {

constexpr uint8_t UNASSIGNED = hal::GPIO_PIN_COUNT;
constexpr bool isAssigned(uint8_t pin) { return pin < hal::GPIO_PIN_COUNT; }

// --- nRF24L01 (SPI bus, see hal/nrf24.hpp) ---------------------------------------------
// SPI1 bus (MOSI 26, SCK 27, MISO 39), chosen in the module, not listed here.
constexpr uint8_t NRF_CS = 38;  // CSN, from the pin table
// The pin table said 23, but nothing is wired to 23 on the control board: CE is on 36, like
// the sensor board. Follows the real wiring; the pin table must be updated to match.
constexpr uint8_t NRF_CE = 36;
// SPI1 reads on pin 39, its ALTERNATE MISO: the default is pin 1. Passed to TeensySpi,
// which selects it (teensy_spi.hpp). Every device on SPI1 must use the same value.
constexpr uint8_t SPI1_MISO = 39;  // from the pin table
// No IRQ pin: the driver polls STATUS over SPI.

// --- Operator inputs ----------------------------------------------------------------
constexpr uint8_t ARMING_SWITCH = UNASSIGNED;  // à confirmer; input, bit 0 of every command (3.1)
constexpr uint8_t START_BUTTON = UNASSIGNED;   // à confirmer; PRE-03, manual start of the sequence
constexpr uint8_t ARM_CONFIRM = UNASSIGNED;    // à confirmer; ARM-02: confirmation after the switch
constexpr uint8_t KILL_BUTTON = UNASSIGNED;    // à confirmer; sends CMD_KILL (not the hardware kill)
// Setpoint potentiometer: analog input. The HAL has no analog interface yet, so no pin is
// listed; add one when that interface exists.

// --- Operator outputs ---------------------------------------------------------------
constexpr uint8_t ARMING_SWITCH_LAMP = UNASSIGNED;  // à confirmer; ARM-04, lit while ARMED

// Not in this file, on purpose:
//   - the hardware kill switch (SAF-02): independent of the firmware, so no pin;
//   - the display: type and bus not decided yet, add its pins once they are.

}  // namespace pins
}  // namespace t_control

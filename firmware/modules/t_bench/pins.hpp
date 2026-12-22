#pragma once
// Pin map of the SENSOR Teensy (motor, sensors, safety). The nRF24 and IMU pins come from the
// team's pin table (not yet checked on the board); every other value is a placeholder
// (à confirmer). Same rules as
// modules/t_control/pins.hpp: constexpr uint8_t per signal, UNASSIGNED by default so IGpio
// refuses the pin (fail-safe), and each value is confirmed against the real wiring.
//
// The legacy main used IMU CS 37, ESC 2, nRF CE 3, nRF CS 4, all marked "TODO: confirm".
// They are not copied here: nothing confirms them.
#include <stdint.h>

#include "hal/gpio.hpp"

namespace t_bench {
namespace pins {

constexpr uint8_t UNASSIGNED = hal::GPIO_PIN_COUNT;
constexpr bool isAssigned(uint8_t pin) { return pin < hal::GPIO_PIN_COUNT; }

// --- nRF24L01 (SPI1 bus: MOSI 26, SCK 27, MISO 39; see hal/nrf24.hpp) ------------------
constexpr uint8_t NRF_CS = 38;  // CSN, from the pin table
constexpr uint8_t NRF_CE = 36;  // from the pin table
// SPI1 reads on pin 39, its ALTERNATE MISO: the default is pin 1. Passed to TeensySpi,
// which selects it (teensy_spi.hpp). Every device on SPI1 must use the same value.
constexpr uint8_t SPI1_MISO = 39;  // from the pin table

// --- Sensors ------------------------------------------------------------------------
constexpr uint8_t IMU_CS = 34;  // ICM-42688-P on SPI1 (shared with the nRF24), from the pin table
// Load cell ADC: only used if the SPI option is chosen (README: NAU7802 or ADS1256). The
// NAU7802 is I2C (address 0x2A) and needs no pin here.
constexpr uint8_t LOAD_CELL_ADC_CS = UNASSIGNED;    // à confirmer; SPI ADC only
constexpr uint8_t LOAD_CELL_ADC_DRDY = UNASSIGNED;  // à confirmer; SPI ADC only (TST-01.ADC2-*)

// --- Motor ----------------------------------------------------------------------------
constexpr uint8_t ESC_PWM = UNASSIGNED;  // à confirmer; must be a PWM-capable pin

// --- Power chain (srs-sequence-demarrage.md section 4) -----------------------------------
// Outputs must idle in the OPEN state at boot (ST-01, PRE-02): drive them with
// configureOutput(pin, GpioLevel::Low) if the MOSFET board is active-high. The polarity
// itself is à confirmer.
constexpr uint8_t PRECHARGE = UNASSIGNED;         // à confirmer; PWR-02, PWR-05
constexpr uint8_t CONTACTOR = UNASSIGNED;         // à confirmer; PWR-03
constexpr uint8_t CONTACTOR_FEEDBACK = UNASSIGNED;  // à confirmer; PWR-06 ("si disponible")

// --- Safety inputs (how they are wired is an open point, srs-sequence-demarrage.md) -------
constexpr uint8_t ESTOP_SENSE = UNASSIGNED;      // à confirmer; PRE-05, ABT-02
constexpr uint8_t INTERLOCK_SENSE = UNASSIGNED;  // à confirmer; PRE-05, ABT-02

// Not in this file, on purpose:
//   - CAN (PM08-CAN): the pins are fixed by the Teensy CAN peripheral; which one (CAN1 or
//     CAN2) is still à confirmer and belongs to the module that wires the bus;
//   - UART to the Pi: fixed by the serial port chosen (Serial1, ...);
//   - SD card: Teensy 4.1 built-in slot, no pin to choose;
//   - the hardware kill switch (SAF-02): independent of the firmware, so no pin.

}  // namespace pins
}  // namespace t_bench

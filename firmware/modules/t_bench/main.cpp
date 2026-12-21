// Placeholder entry point of the SENSOR Teensy (env:sensor).
//
// The real one will wire the HAL, the drivers and the safety logic together and replace this
// file. Until then the board does nothing on purpose: no pin is configured, so no output is
// driven (fail-safe: motor off, contactor open, see ST-01 / PRE-02). Nothing here blocks or
// touches hardware.
#include <Arduino.h>

void setup() {}

void loop() {}

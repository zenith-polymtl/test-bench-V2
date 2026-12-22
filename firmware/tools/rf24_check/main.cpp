// RF24 reference test: is the nRF24 link broken by the HARDWARE or by OUR DRIVER?
//
// Runs the RF24 library (the reference driver for these modules) on the same pins and with
// the same link settings as our firmware (hal/nrf24.hpp DEFAULT_CONFIG): channel 76, 1 Mbps,
// PA max, 2-byte CRC, address "ZNTRF", auto-ack, ARD 1500 us / ARC 15, dynamic payloads,
// replies in the ack payload.
//   - RF24 fails too  -> hardware (antennas, modules, crystal, supply): our code is cleared.
//   - RF24 works      -> our driver differs somewhere: compare the register dump printed at
//                        boot with our "nRF24 cfg=..." line.
//
// TEST TOOL, not firmware: built only by env:rf24_tx / env:rf24_rx, never by tbench or
// tcontrol. It calls Serial and RF24 (which drives SPI) directly, which AGENTS.md forbids in
// the firmware: acceptable here because the point is to bypass our HAL and driver entirely.
//
//   make flash-both ENVS=rf24_tx,rf24_rx
//   make monitor-both
#include <Arduino.h>
#include <RF24.h>
#include <SPI.h>

// RF24 #defines printf as Serial.printf on Teensy (RF24_arch_config.h): plain printf() below
// prints to the USB serial port.

namespace {
// Same wiring as both boards (modules/t_*/pins.hpp).
constexpr uint8_t PIN_CE = 36;
constexpr uint8_t PIN_CSN = 38;
constexpr uint8_t PIN_SPI1_MISO = 39;  // SPI1's alternate MISO (the default is pin 1)

// Same link settings as nrf24::DEFAULT_CONFIG by default. Power, channel and data rate can
// be changed at flash time to narrow the fault down, one at a time, e.g.:
//   RF24_TEST="-DRF24_PA=RF24_PA_LOW" make flash-both ENVS=rf24_tx,rf24_rx
//   RF24_TEST="-DRF24_CH=110"          (2510 MHz: above every Wi-Fi channel)
//   RF24_TEST="-DRF24_RATE=RF24_250KBPS"
// BOTH boards must get the same values: flash them in the same command.
#ifndef RF24_PA
#define RF24_PA RF24_PA_MAX   // RF24_PA_MIN, RF24_PA_LOW, RF24_PA_HIGH, RF24_PA_MAX
#endif
#ifndef RF24_CH
#define RF24_CH 76            // 0..125, 2400 + n MHz
#endif
#ifndef RF24_RATE
#define RF24_RATE RF24_1MBPS  // RF24_250KBPS, RF24_1MBPS, RF24_2MBPS
#endif
const uint8_t ADDRESS[5] = {'Z', 'N', 'T', 'R', 'F'};
constexpr uint8_t CHANNEL = RF24_CH;
#define RF24_STR2(x) #x
#define RF24_STR(x) RF24_STR2(x)
// Printed in every report line, so the log says which settings each result belongs to.
const char* const SETTINGS = "ch=" RF24_STR(RF24_CH) " " RF24_STR(RF24_PA) " " RF24_STR(RF24_RATE);
constexpr uint8_t ARD_STEPS = 5;   // (5 + 1) * 250 us = 1500 us
constexpr uint8_t ARC_COUNT = 15;

constexpr uint32_t SEND_PERIOD_MS = 50;      // 20 Hz, like CMD_START
constexpr uint32_t REPORT_PERIOD_MS = 1000;

RF24 radio(PIN_CE, PIN_CSN);
uint32_t last_report_ms = 0;

#if defined(RF24_ROLE_TX)
const char* const ROLE = "TX";
uint32_t sent = 0, acked = 0, ack_payloads = 0, last_send_ms = 0, last_reply = 0;
#else
const char* const ROLE = "RX";
uint32_t received = 0, rpd_hits = 0, rpd_samples = 0, last_value = 0;
#endif

void printDetails() {
    static char details[1024];  // sprintfPrettyDetails needs up to ~870 bytes
    radio.sprintfPrettyDetails(details);
    Serial.println(details);
}
}  // namespace

void setup() {
    Serial.begin(115200);
    // Test tool only: wait (at most 3 s) for a monitor, so the boot report is not missed.
    while (!Serial && millis() < 3000) {
    }
    printf("hi from rf24_check %s (built %s %s) %s\n", ROLE, __DATE__, __TIME__, SETTINGS);
    if (CrashReport) Serial.print(CrashReport);  // a crash before the last reboot, if any

    SPI1.setMISO(PIN_SPI1_MISO);  // before begin(), which routes the pins
    // RF24::begin(&SPI1) expects the bus to be started already (RF24.h). Without this, the
    // first SPI1 access hits an unclocked peripheral and the board freezes before printing.
    SPI1.begin();
    printf("SPI1 started, starting RF24...\n");
    if (!radio.begin(&SPI1)) {
        Serial.println("RF24: radio hardware not responding (SPI / wiring / power)");
    }
    radio.setChannel(CHANNEL);
    radio.setDataRate(RF24_RATE);
    radio.setPALevel(RF24_PA);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAddressWidth(sizeof(ADDRESS));
    radio.setRetries(ARD_STEPS, ARC_COUNT);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();

#if defined(RF24_ROLE_TX)
    radio.openWritingPipe(ADDRESS);
    radio.stopListening();
#else
    radio.openReadingPipe(1, ADDRESS);
    uint32_t reply = 0;
    radio.writeAckPayload(1, &reply, sizeof(reply));  // first ack carries something
    radio.startListening();
#endif
    printDetails();
}

void loop() {
    const uint32_t now_ms = millis();

#if defined(RF24_ROLE_TX)
    if (now_ms - last_send_ms >= SEND_PERIOD_MS) {
        last_send_ms = now_ms;
        sent++;
        // Blocking write() (waits for the ack or for ARC retries): fine in a test tool.
        if (radio.write(&sent, sizeof(sent))) {
            acked++;
            while (radio.available()) {
                radio.read(&last_reply, sizeof(last_reply));
                ack_payloads++;
            }
        }
    }
    if (now_ms - last_report_ms >= REPORT_PERIOD_MS) {
        last_report_ms = now_ms;
        printf("[%lu ms] TX %s: %lu sent, %lu acked, %lu ack payloads (last reply %lu), "
                      "retries of last=%u\n",
                      now_ms, SETTINGS, sent, acked, ack_payloads, last_reply,
                      static_cast<unsigned>(radio.getARC()));
    }
#else
    // Carrier detector: RPD = 1 when >= -64 dBm is on the channel right now. Sampled
    // continuously: counts how often the TX's carrier reaches us, even if no packet decodes.
    rpd_samples++;
    if (radio.testRPD()) rpd_hits++;

    uint8_t pipe = 0;
    while (radio.available(&pipe)) {
        const uint8_t len = radio.getDynamicPayloadSize();
        uint32_t value = 0;
        radio.read(&value, len < sizeof(value) ? len : sizeof(value));
        last_value = value;
        received++;
        radio.writeAckPayload(1, &received, sizeof(received));  // reply rides the next ack
    }
    if (now_ms - last_report_ms >= REPORT_PERIOD_MS) {
        last_report_ms = now_ms;
        printf("[%lu ms] RX %s: %lu received (last value %lu), carrier seen %lu / %lu samples\n",
                      now_ms, SETTINGS, received, last_value, rpd_hits, rpd_samples);
        rpd_hits = 0;
        rpd_samples = 0;
    }
#endif
}

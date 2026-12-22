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
// or, to sweep power / channel / direction automatically (see link_matrix.py):
//   make link-matrix
#include <Arduino.h>
// Before RF24.h: RF24's nRF24L01.h #defines register names (RF_CH, RPD...) that would
// clash with our headers.
#include "hal/nrf24.hpp"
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
// be changed at flash time (boot defaults), e.g.:
//   RF24_TEST="-DRF24_PA=RF24_PA_LOW" make flash-both ENVS=rf24_tx,rf24_rx
//   RF24_TEST="-DRF24_CH=78"           (nrf24::CHANNEL_ISM_MIN..MAX only)
//   RF24_TEST="-DRF24_RATE=RF24_250KBPS"
// BOTH boards must get the same values: flash them in the same command.
#ifndef RF24_PA
#define RF24_PA RF24_PA_MAX   // RF24_PA_MIN, RF24_PA_LOW, RF24_PA_HIGH, RF24_PA_MAX
#endif
#ifdef RF24_CH
constexpr uint8_t BOOT_CHANNEL = RF24_CH;  // 2400 + n MHz
#else
constexpr uint8_t BOOT_CHANNEL = nrf24::DEFAULT_CHANNEL;  // same as our firmware
#endif
static_assert(BOOT_CHANNEL >= nrf24::CHANNEL_ISM_MIN && BOOT_CHANNEL <= nrf24::CHANNEL_ISM_MAX,
              "RF24_CH must stay inside the 2.4 GHz ISM band");
#ifndef RF24_RATE
#define RF24_RATE RF24_1MBPS  // RF24_250KBPS, RF24_1MBPS, RF24_2MBPS
#endif
const uint8_t ADDRESS[5] = {'Z', 'N', 'T', 'R', 'F'};
#define RF24_STR2(x) #x
#define RF24_STR(x) RF24_STR2(x)
constexpr uint8_t ARD_STEPS = 5;   // (5 + 1) * 250 us = 1500 us
constexpr uint8_t ARC_COUNT = 15;

constexpr uint32_t SEND_PERIOD_MS = 50;      // 20 Hz, like CMD_START
constexpr uint32_t REPORT_PERIOD_MS = 1000;
constexpr uint32_t SCAN_DWELL_US = 20000;    // per channel: long enough to catch Wi-Fi bursts
constexpr uint32_t SCAN_SETTLE_US = 200;     // RX settling (130 us) + RPD window (40 us)
constexpr uint8_t SCAN_LAST_CHANNEL = 83;    // 2483 MHz: the scan listens to the whole band

// Runtime settings, changed by commands on the USB serial port (one per line), so one flash
// covers a whole test matrix (tools/link_matrix.py drives them):
//   tx | rx | off        role (off = powered down: no RF at all, for a noise baseline)
//   pa min|low|high|max  PA level
//   ch N                 channel, nrf24::CHANNEL_ISM_MIN..MAX
//   scan                 carrier (RPD) sweep of channels 0..83, then back to the settings
//                        (receive only, so the band edges are fine)
//   ?                    print the settings
// Every change resets the counters and prints "CFG ...".
// Choice: runtime commands. Why: a power or channel sweep with compile-time knobs needs a
// rebuild and a reflash of both boards per point (~1 min each). Rejected: compile-time only
// (kept as the boot defaults, RF24_TEST still works).
enum class Role : uint8_t { Tx, Rx, Off };
#if defined(RF24_ROLE_TX)
constexpr Role BOOT_ROLE = Role::Tx;
#else
constexpr Role BOOT_ROLE = Role::Rx;
#endif
struct Settings {
    Role role;
    uint8_t channel;
    rf24_pa_dbm_e pa;
};
Settings settings = {BOOT_ROLE, BOOT_CHANNEL, RF24_PA};
char settings_str[48];  // "ch=80 RF24_PA_MAX RF24_1MBPS": in every report line

RF24 radio(PIN_CE, PIN_CSN);
uint32_t last_report_ms = 0;
uint32_t sent = 0, acked = 0, ack_payloads = 0, last_send_ms = 0, last_reply = 0;  // TX
uint32_t received = 0, rpd_hits = 0, rpd_samples = 0, last_value = 0;              // RX
char cmd[24];
uint8_t cmd_len = 0;

const char* roleName(Role r) { return r == Role::Tx ? "TX" : r == Role::Rx ? "RX" : "OFF"; }

const char* paName(rf24_pa_dbm_e pa) {
    switch (pa) {
        case RF24_PA_MIN: return "RF24_PA_MIN";
        case RF24_PA_LOW: return "RF24_PA_LOW";
        case RF24_PA_HIGH: return "RF24_PA_HIGH";
        default: return "RF24_PA_MAX";
    }
}

void printDetails() {
    static char details[1024];  // sprintfPrettyDetails needs up to ~870 bytes
    radio.sprintfPrettyDetails(details);
    Serial.println(details);
}

// Applies `settings` to the radio and restarts the counters.
void apply() {
    radio.stopListening();  // CE low, standby: safe to change channel and power
    radio.setChannel(settings.channel);
    radio.setPALevel(settings.pa);
    if (settings.role == Role::Off) {
        radio.powerDown();
    } else if (settings.role == Role::Tx) {
        radio.powerUp();
        radio.openWritingPipe(ADDRESS);
        radio.stopListening();
    } else {
        radio.powerUp();
        radio.openReadingPipe(1, ADDRESS);
        radio.startListening();
        uint32_t reply = 0;
        radio.writeAckPayload(1, &reply, sizeof(reply));  // first ack carries something
    }
    sent = acked = ack_payloads = last_reply = 0;
    received = rpd_hits = rpd_samples = last_value = 0;
    last_report_ms = millis();
    snprintf(settings_str, sizeof(settings_str), "ch=%u %s %s", settings.channel,
             paName(settings.pa), RF24_STR(RF24_RATE));
    printf("CFG %s %s\n", roleName(settings.role), settings_str);
}

// Percentage of time each channel carries >= -64 dBm, as seen by this board, with its own
// radio silent. Shows the Wi-Fi / Bluetooth around it and which channels are clean.
void scan() {
    static uint8_t pct[SCAN_LAST_CHANNEL + 1];
    radio.powerUp();
    for (uint8_t ch = 0; ch <= SCAN_LAST_CHANNEL; ch++) {
        radio.stopListening();
        radio.setChannel(ch);
        radio.startListening();
        delayMicroseconds(SCAN_SETTLE_US);  // test tool: blocking is fine
        uint32_t hits = 0, samples = 0;
        const uint32_t start_us = micros();
        while (micros() - start_us < SCAN_DWELL_US) {
            samples++;
            if (radio.testRPD()) hits++;
        }
        pct[ch] = static_cast<uint8_t>((hits * 100 + samples - 1) / samples);  // round up
    }
    printf("SCAN %lu ms/ch, %% of time with carrier, ch 0..%u:", SCAN_DWELL_US / 1000,
           SCAN_LAST_CHANNEL);
    for (uint8_t ch = 0; ch <= SCAN_LAST_CHANNEL; ch++) printf(" %u", pct[ch]);
    printf("\n");
    apply();
}

void handleCommand(const char* c) {
    unsigned ch = 0;
    if (!strcmp(c, "tx")) settings.role = Role::Tx;
    else if (!strcmp(c, "rx")) settings.role = Role::Rx;
    else if (!strcmp(c, "off")) settings.role = Role::Off;
    else if (!strcmp(c, "pa min")) settings.pa = RF24_PA_MIN;
    else if (!strcmp(c, "pa low")) settings.pa = RF24_PA_LOW;
    else if (!strcmp(c, "pa high")) settings.pa = RF24_PA_HIGH;
    else if (!strcmp(c, "pa max")) settings.pa = RF24_PA_MAX;
    else if (sscanf(c, "ch %u", &ch) == 1) {
        if (ch < nrf24::CHANNEL_ISM_MIN || ch > nrf24::CHANNEL_ISM_MAX) {
            printf("ERR channel %u outside the ISM band (%u..%u)\n", ch, nrf24::CHANNEL_ISM_MIN,
                   nrf24::CHANNEL_ISM_MAX);
            return;
        }
        settings.channel = ch;
    }
    else if (!strcmp(c, "scan")) return scan();
    else if (strcmp(c, "?")) {
        printf("ERR unknown command '%s'\n", c);
        return;
    }
    apply();
}

void readCommands() {
    while (Serial.available() > 0) {
        const char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            cmd[cmd_len] = '\0';
            if (cmd_len > 0) handleCommand(cmd);
            cmd_len = 0;
        } else if (cmd_len < sizeof(cmd) - 1) {
            cmd[cmd_len++] = c;
        }
    }
}
}  // namespace

void setup() {
    Serial.begin(115200);
    // Test tool only: wait (at most 3 s) for a monitor, so the boot report is not missed.
    while (!Serial && millis() < 3000) {
    }
    printf("hi from rf24_check %s (built %s %s) ch=%u %s %s\n", roleName(BOOT_ROLE), __DATE__,
           __TIME__, settings.channel, paName(settings.pa), RF24_STR(RF24_RATE));
    if (CrashReport) Serial.print(CrashReport);  // a crash before the last reboot, if any

    SPI1.setMISO(PIN_SPI1_MISO);  // before begin(), which routes the pins
    // RF24::begin(&SPI1) expects the bus to be started already (RF24.h). Without this, the
    // first SPI1 access hits an unclocked peripheral and the board freezes before printing.
    SPI1.begin();
    printf("SPI1 started, starting RF24...\n");
    if (!radio.begin(&SPI1)) {
        Serial.println("RF24: radio hardware not responding (SPI / wiring / power)");
    }
    radio.setDataRate(RF24_RATE);
    radio.setCRCLength(RF24_CRC_16);
    radio.setAddressWidth(sizeof(ADDRESS));
    radio.setRetries(ARD_STEPS, ARC_COUNT);
    radio.setAutoAck(true);
    radio.enableDynamicPayloads();
    radio.enableAckPayload();
    apply();
    printDetails();
}

void loop() {
    readCommands();
    const uint32_t now_ms = millis();
    const bool report = now_ms - last_report_ms >= REPORT_PERIOD_MS;
    if (report) last_report_ms = now_ms;

    if (settings.role == Role::Tx) {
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
        if (report) {
            printf("[%lu ms] TX %s: %lu sent, %lu acked, %lu ack payloads (last reply %lu), "
                   "retries of last=%u\n",
                   now_ms, settings_str, sent, acked, ack_payloads, last_reply,
                   static_cast<unsigned>(radio.getARC()));
        }
    } else if (settings.role == Role::Rx) {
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
        if (report) {
            printf("[%lu ms] RX %s: %lu received (last value %lu), carrier seen %lu / %lu "
                   "samples\n",
                   now_ms, settings_str, received, last_value, rpd_hits, rpd_samples);
            rpd_hits = 0;
            rpd_samples = 0;
        }
    }
}

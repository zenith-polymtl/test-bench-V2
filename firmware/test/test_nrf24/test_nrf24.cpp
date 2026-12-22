// nRF24L01 driver against a fake chip (fake_nrf24.hpp): no hardware.
#include <unity.h>

#include "fake_nrf24.hpp"
#include "hal/mock/mock_clock.hpp"
#include "hal/mock/mock_gpio.hpp"
#include "protocol/messages.hpp"

using namespace hal;
using namespace nrf24;

namespace {
constexpr uint8_t PIN_CE = 3;

// One board: mocks + fake chip. Fresh for every test.
struct Bench {
    MockSpi spi;
    MockGpio gpio;
    MockClock clock;
    fake::Chip chip;
    Bench() { chip.attach(spi); }
};

bool startUp(Bench& b, Device& radio) {
    if (!radio.begin()) return false;
    b.clock.advanceUs(POWER_UP_DELAY_US);
    radio.poll();
    return radio.isReady();
}

protocol::CmdHeader command(protocol::MsgType type, uint32_t seq) {
    return {static_cast<uint8_t>(type), 0, seq};
}
}  // namespace

void setUp() {}
void tearDown() {}

// --- Initialisation ---------------------------------------------------------

void test_begin_configures_the_link() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);

    TEST_ASSERT_TRUE(radio.begin());

    TEST_ASSERT_EQUAL_HEX8(0x0F, b.chip.regs[reg::CONFIG]);      // CRC 2 bytes, up, PRX
    TEST_ASSERT_EQUAL_HEX8(0x5F, b.chip.regs[reg::SETUP_RETR]);  // ARD 1500 us, ARC 15
    TEST_ASSERT_EQUAL_UINT8(DEFAULT_CONFIG.channel, b.chip.regs[reg::RF_CH]);
    TEST_ASSERT_EQUAL_HEX8(0x06, b.chip.regs[reg::FEATURE]);
    TEST_ASSERT_EQUAL_HEX8(0x01, b.chip.regs[reg::DYNPD]);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(DEFAULT_CONFIG.address, b.chip.rx_addr_p0, ADDRESS_BYTES);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(DEFAULT_CONFIG.address, b.chip.tx_addr, ADDRESS_BYTES);
}

void test_transmitter_is_not_in_receive_mode() {
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);

    TEST_ASSERT_TRUE(radio.begin());

    TEST_ASSERT_EQUAL_HEX8(0x0E, b.chip.regs[reg::CONFIG]);
}

void test_ce_stays_low_until_power_up_delay_has_elapsed() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    radio.begin();

    b.clock.advanceUs(POWER_UP_DELAY_US - 1);
    radio.poll();
    TEST_ASSERT_FALSE(radio.isReady());
    TEST_ASSERT_EQUAL(GpioLevel::Low, b.gpio.outputLevel(PIN_CE));

    b.clock.advanceUs(1);
    radio.poll();
    TEST_ASSERT_TRUE(radio.isReady());
    TEST_ASSERT_EQUAL(GpioLevel::High, b.gpio.outputLevel(PIN_CE));
}

void test_power_up_delay_survives_the_clock_wrap() {
    Bench b;
    b.clock.advanceUs(UINT32_MAX - 1000);  // 1 ms before micros() wraps
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    radio.begin();

    radio.poll();
    TEST_ASSERT_FALSE(radio.isReady());
    b.clock.advanceUs(POWER_UP_DELAY_US);
    radio.poll();
    TEST_ASSERT_TRUE(radio.isReady());
}

void test_begin_fails_without_a_chip() {
    const uint8_t miso_levels[] = {0x00, 0xFF};  // MISO stuck low / high
    for (uint8_t miso : miso_levels) {
        Bench b;
        b.chip.present = false;
        b.chip.absent_byte = miso;
        Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);

        TEST_ASSERT_FALSE(radio.begin());
        b.clock.advanceUs(POWER_UP_DELAY_US);
        radio.poll();
        TEST_ASSERT_FALSE(radio.isReady());
        TEST_ASSERT_EQUAL(GpioLevel::Low, b.gpio.outputLevel(PIN_CE));
    }
}

void test_begin_unlocks_features_on_a_non_plus_chip() {
    Bench b;
    b.chip.plus = false;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);

    TEST_ASSERT_TRUE(radio.begin());
    TEST_ASSERT_TRUE(radio.begin());  // a second begin() must not lock them again
    TEST_ASSERT_EQUAL_HEX8(0x06, b.chip.regs[reg::FEATURE]);
    TEST_ASSERT_EQUAL_HEX8(0x01, b.chip.regs[reg::DYNPD]);
}

void test_config_breaking_tx04_is_refused() {
    Config slow = DEFAULT_CONFIG;
    slow.retry_delay_steps = 15;  // 15 x 4000 us = 60 ms > 50 ms (TX-04 example)
    TEST_ASSERT_FALSE(isValidConfig(slow));
    Config bad_channel = DEFAULT_CONFIG;
    bad_channel.channel = CHANNEL_MAX + 1;
    TEST_ASSERT_FALSE(isValidConfig(bad_channel));
    bad_channel.channel = CHANNEL_ISM_MAX + 1;  // accepted by the chip, may leave the band
    TEST_ASSERT_FALSE(isValidConfig(bad_channel));
    bad_channel.channel = CHANNEL_ISM_MAX;
    TEST_ASSERT_TRUE(isValidConfig(bad_channel));
    bad_channel.channel = CHANNEL_ISM_MIN - 1;  // starts below 2400 MHz at 2 Mbps
    TEST_ASSERT_FALSE(isValidConfig(bad_channel));
    bad_channel.channel = CHANNEL_ISM_MIN;
    TEST_ASSERT_TRUE(isValidConfig(bad_channel));

    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE, slow);
    TEST_ASSERT_FALSE(radio.begin());
    TEST_ASSERT_EQUAL_UINT(0, b.spi.transactionCount());
}

void test_verify_chip_detects_a_reset() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    TEST_ASSERT_TRUE(radio.verifyChip());

    b.chip.reset();

    TEST_ASSERT_FALSE(radio.verifyChip());
}

// --- Receiver ---------------------------------------------------------------

void test_receive_returns_nothing_before_ready_or_when_empty() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    Frame frames[FIFO_DEPTH];

    TEST_ASSERT_EQUAL_UINT(0, radio.receive(frames));
    startUp(b, radio);
    TEST_ASSERT_EQUAL_UINT(0, radio.receive(frames));
}

void test_receive_drains_the_fifo_so_a_queued_kill_is_seen() {
    // messages.md 3.4: CMD_KILL is handled before any other frame waiting in the FIFO.
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const protocol::CmdPower power1{command(protocol::MsgType::CMD_POWER, 1), 100};
    const protocol::CmdPower power2{command(protocol::MsgType::CMD_POWER, 2), 200};
    const protocol::CmdKill kill{command(protocol::MsgType::CMD_KILL, 3)};
    Frame reply;
    b.chip.onAirReceive(&power1, sizeof(power1), reply);
    b.chip.onAirReceive(&power2, sizeof(power2), reply);
    b.chip.onAirReceive(&kill, sizeof(kill), reply);

    Frame frames[FIFO_DEPTH];
    TEST_ASSERT_EQUAL_UINT(3, radio.receive(frames));

    TEST_ASSERT_EQUAL_UINT8(sizeof(power1), frames[0].len);
    TEST_ASSERT_EQUAL_MEMORY(&power1, frames[0].data, sizeof(power1));
    TEST_ASSERT_EQUAL_UINT8(sizeof(kill), frames[2].len);
    TEST_ASSERT_EQUAL_MEMORY(&kill, frames[2].data, sizeof(kill));
    TEST_ASSERT_EQUAL_HEX8(0, b.chip.irq & bits::ST_RX_DR);
}

void test_impossible_payload_width_flushes_and_counts_as_not_received() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const uint8_t junk[8] = {};
    Frame reply;
    b.chip.onAirReceive(junk, sizeof(junk), reply);
    b.chip.forced_width = PAYLOAD_MAX_BYTES + 1;
    const unsigned flushes = b.chip.flush_rx_count;

    Frame frames[FIFO_DEPTH];
    TEST_ASSERT_EQUAL_UINT(0, radio.receive(frames));

    TEST_ASSERT_EQUAL_UINT(flushes + 1, b.chip.flush_rx_count);
}

void test_every_command_after_the_first_carries_the_previous_status() {
    // telemetrie.md 4: the reply is preloaded and reflects the state one period earlier.
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    protocol::TlmStatus status{};
    status.type = static_cast<uint8_t>(protocol::MsgType::TLM_STATUS);
    TEST_ASSERT_TRUE(radio.queueAckPayload(&status, sizeof(status)));  // first one

    for (uint32_t seq = 1; seq <= 10; seq++) {
        const protocol::CmdPower cmd_power{command(protocol::MsgType::CMD_POWER, seq), 0};
        Frame reply;
        TEST_ASSERT_TRUE(b.chip.onAirReceive(&cmd_power, sizeof(cmd_power), reply));
        protocol::TlmStatus got;
        memcpy(&got, reply.data, sizeof(got));
        TEST_ASSERT_EQUAL_UINT32(seq - 1, got.last_applied_seq);

        Frame frames[FIFO_DEPTH];
        TEST_ASSERT_EQUAL_UINT(1, radio.receive(frames));
        status.last_applied_seq = seq;
        TEST_ASSERT_TRUE(radio.queueAckPayload(&status, sizeof(status)));
    }
    TEST_ASSERT_EQUAL_HEX8(cmd::W_ACK_PAYLOAD | PIPE, b.chip.last_payload_command);
}

void test_only_one_reply_per_received_batch() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const uint8_t reply_bytes[4] = {1, 2, 3, 4};

    TEST_ASSERT_TRUE(radio.queueAckPayload(reply_bytes, sizeof(reply_bytes)));
    TEST_ASSERT_FALSE(radio.queueAckPayload(reply_bytes, sizeof(reply_bytes)));
    Frame frames[FIFO_DEPTH];
    radio.receive(frames);  // nothing received: still refused
    TEST_ASSERT_FALSE(radio.queueAckPayload(reply_bytes, sizeof(reply_bytes)));

    TEST_ASSERT_EQUAL_UINT(1, b.chip.payload_writes);
}

void test_invalid_replies_are_refused() {
    Bench b;
    Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    const uint8_t bytes[PAYLOAD_MAX_BYTES + 1] = {};

    TEST_ASSERT_FALSE(radio.queueAckPayload(bytes, 4));  // not ready
    startUp(b, radio);
    TEST_ASSERT_FALSE(radio.queueAckPayload(bytes, 0));
    TEST_ASSERT_FALSE(radio.queueAckPayload(bytes, PAYLOAD_MAX_BYTES + 1));
    TEST_ASSERT_FALSE(radio.queueAckPayload(nullptr, 4));
    TEST_ASSERT_TRUE(radio.queueAckPayload(bytes, PAYLOAD_MAX_BYTES));  // a full one fits
}

// --- Transmitter ------------------------------------------------------------

void test_send_is_delivered_with_the_reply() {
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const protocol::CmdKill kill{command(protocol::MsgType::CMD_KILL, 7)};
    Frame ack;
    bool has_ack = true;
    TEST_ASSERT_EQUAL(TxResult::Idle, radio.update(ack, has_ack));
    TEST_ASSERT_FALSE(has_ack);

    TEST_ASSERT_TRUE(radio.send(&kill, sizeof(kill)));
    TEST_ASSERT_EQUAL_HEX8(cmd::W_TX_PAYLOAD, b.chip.last_payload_command);
    TEST_ASSERT_EQUAL(TxResult::Pending, radio.update(ack, has_ack));

    const uint8_t reply[3] = {0x82, 8, 0};
    b.chip.onAirDelivered(reply, sizeof(reply));

    TEST_ASSERT_EQUAL(TxResult::Delivered, radio.update(ack, has_ack));
    TEST_ASSERT_TRUE(has_ack);
    TEST_ASSERT_EQUAL_UINT8(sizeof(reply), ack.len);
    TEST_ASSERT_EQUAL_UINT8_ARRAY(reply, ack.data, sizeof(reply));
    TEST_ASSERT_EQUAL_HEX8(0, b.chip.irq);
}

void test_delivery_without_reply() {
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const uint8_t bytes[6] = {};
    radio.send(bytes, sizeof(bytes));
    b.chip.onAirDelivered(nullptr, 0);

    Frame ack;
    bool has_ack = true;
    TEST_ASSERT_EQUAL(TxResult::Delivered, radio.update(ack, has_ack));
    TEST_ASSERT_FALSE(has_ack);
}

void test_max_retries_flushes_before_clearing_and_never_resends() {
    // TX-05, TX-06
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const uint8_t bytes[8] = {};
    radio.send(bytes, sizeof(bytes));
    b.chip.onAirMaxRetries();

    Frame ack;
    bool has_ack = false;
    TEST_ASSERT_EQUAL(TxResult::Failed, radio.update(ack, has_ack));

    TEST_ASSERT_FALSE(b.chip.resend_triggered);
    TEST_ASSERT_EQUAL_UINT(0, b.chip.tx.count);
    TEST_ASSERT_EQUAL_HEX8(0, b.chip.irq);
    TEST_ASSERT_EQUAL_UINT(1, b.chip.payload_writes);
    TEST_ASSERT_TRUE(radio.send(bytes, sizeof(bytes)));  // the next command goes through
}

void test_send_is_refused_while_a_packet_is_in_flight() {
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    const uint8_t bytes[8] = {};
    TEST_ASSERT_FALSE(radio.send(bytes, sizeof(bytes)));  // not ready
    startUp(b, radio);

    TEST_ASSERT_TRUE(radio.send(bytes, sizeof(bytes)));
    TEST_ASSERT_FALSE(radio.send(bytes, sizeof(bytes)));
    TEST_ASSERT_EQUAL_UINT(1, b.chip.payload_writes);
}

void test_silent_chip_times_out() {
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    const uint8_t bytes[8] = {};
    radio.send(bytes, sizeof(bytes));
    b.chip.present = false;
    b.chip.absent_byte = 0xFF;  // looks like every flag set: must not be believed

    Frame ack;
    bool has_ack = false;
    b.clock.advanceUs(TX_TIMEOUT_US - 1);
    TEST_ASSERT_EQUAL(TxResult::Pending, radio.update(ack, has_ack));
    b.clock.advanceUs(1);
    TEST_ASSERT_EQUAL(TxResult::Failed, radio.update(ack, has_ack));
    TEST_ASSERT_EQUAL(TxResult::Idle, radio.update(ack, has_ack));
}

void test_debug_snapshot_reads_the_link_registers() {
    Bench b;
    Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    startUp(b, radio);
    b.chip.regs[reg::OBSERVE_TX] = 0x3F;  // 3 lost, 15 retries
    b.chip.regs[reg::RPD] = 1;

    DebugSnapshot d{};
    TEST_ASSERT_TRUE(radio.readDebugSnapshot(d));
    TEST_ASSERT_EQUAL_HEX8(0x3F, d.observe_tx);
    TEST_ASSERT_EQUAL_HEX8(1, d.rpd);
    TEST_ASSERT_EQUAL_UINT8(DEFAULT_CONFIG.channel, d.rf_ch);
    TEST_ASSERT_EQUAL_HEX8(0x01, d.en_aa);
    TEST_ASSERT_BITS_HIGH(bits::PWR_UP, d.config);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_begin_configures_the_link);
    RUN_TEST(test_transmitter_is_not_in_receive_mode);
    RUN_TEST(test_ce_stays_low_until_power_up_delay_has_elapsed);
    RUN_TEST(test_power_up_delay_survives_the_clock_wrap);
    RUN_TEST(test_begin_fails_without_a_chip);
    RUN_TEST(test_begin_unlocks_features_on_a_non_plus_chip);
    RUN_TEST(test_config_breaking_tx04_is_refused);
    RUN_TEST(test_verify_chip_detects_a_reset);
    RUN_TEST(test_receive_returns_nothing_before_ready_or_when_empty);
    RUN_TEST(test_receive_drains_the_fifo_so_a_queued_kill_is_seen);
    RUN_TEST(test_impossible_payload_width_flushes_and_counts_as_not_received);
    RUN_TEST(test_every_command_after_the_first_carries_the_previous_status);
    RUN_TEST(test_only_one_reply_per_received_batch);
    RUN_TEST(test_invalid_replies_are_refused);
    RUN_TEST(test_send_is_delivered_with_the_reply);
    RUN_TEST(test_delivery_without_reply);
    RUN_TEST(test_max_retries_flushes_before_clearing_and_never_resends);
    RUN_TEST(test_send_is_refused_while_a_packet_is_in_flight);
    RUN_TEST(test_silent_chip_times_out);
    RUN_TEST(test_debug_snapshot_reads_the_link_registers);
    return UNITY_END();
}

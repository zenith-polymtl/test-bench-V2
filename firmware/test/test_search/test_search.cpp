// The two boards looking for each other (test purposes only): radio init retried until the
// chip answers (shared::RadioStarter), the controller searching with no time limit and
// summing the search up once per second (t_control::Handshake), and the bench saying it
// is waiting until the first CMD_START (t_bench::Tbench). Fake nRF24 chip, mock clock.
#include <string.h>
#include <unity.h>

#include "../test_nrf24/fake_nrf24.hpp"
#include "hal/mock/mock_clock.hpp"
#include "hal/mock/mock_gpio.hpp"
#include "logging/log.hpp"
#include "modules/shared/radio_starter.hpp"
#include "modules/t_bench/t_bench.hpp"
#include "modules/t_control/handshake.hpp"
#include "protocol/messages.hpp"

using namespace hal;

namespace {
constexpr uint8_t PIN_CE = 3;

// Counts the log lines that contain a given text; keeps nothing else (a 60 s run would not
// fit in MockUart's capture buffer).
class CountingSink : public logging::ILogSink {
public:
    bool tryWrite(const char* line, size_t) override {
        lines_++;
        for (size_t i = 0; i < KEYS; i++) {
            if (keys_[i] != nullptr && strstr(line, keys_[i]) != nullptr) hits_[i]++;
        }
        return true;
    }
    void watch(size_t slot, const char* key) { keys_[slot] = key; }
    unsigned hits(size_t slot) const { return hits_[slot]; }
    unsigned lines() const { return lines_; }

private:
    static constexpr size_t KEYS = 3;
    const char* keys_[KEYS] = {};
    unsigned hits_[KEYS] = {};
    unsigned lines_ = 0;
};

struct Board {
    MockSpi spi;
    MockGpio gpio;
    MockClock clock;
    fake::Chip chip;
    CountingSink sink;
    logging::Logger logger{clock, sink};
    Board() { chip.attach(spi); }

    // One loop() pass per millisecond of firmware time.
    template <typename Step>
    void runMs(uint32_t ms, Step step) {
        for (uint32_t i = 0; i < ms; i++) {
            step();
            for (int k = 0; k < 4; k++) logger.flush();
            clock.advanceMs(1);
        }
    }
};
}  // namespace

void setUp() {}
void tearDown() {}

// --- RadioStarter -------------------------------------------------------------------------

void test_radio_retried_every_period_with_one_log_per_try() {
    Board b;
    b.chip.present = false;
    nrf24::Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    shared::RadioStarter starter(radio, b.clock, b.logger);
    b.sink.watch(0, "not detected");

    b.runMs(10 * shared::RADIO_RETRY_PERIOD_MS, [&] { starter.update(); });

    TEST_ASSERT_FALSE(starter.started());
    TEST_ASSERT_EQUAL_UINT32(10, starter.tries());   // at t = 0, 1 s, ... 9 s
    TEST_ASSERT_EQUAL_UINT(10, b.sink.hits(0));
}

void test_radio_found_once_the_chip_appears_then_left_alone() {
    Board b;
    b.chip.present = false;
    nrf24::Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    shared::RadioStarter starter(radio, b.clock, b.logger);
    b.sink.watch(0, "nRF24 ready");

    b.runMs(2500, [&] { starter.update(); });   // tries at 0, 1 s, 2 s
    b.chip.present = true;                       // wire fixed at 2.5 s
    b.runMs(5000, [&] { starter.update(); });   // found at 3 s, no try after that

    TEST_ASSERT_TRUE(starter.started());
    TEST_ASSERT_EQUAL_UINT32(4, starter.tries());
    TEST_ASSERT_EQUAL_UINT(1, b.sink.hits(0));
}

// --- Controller search ---------------------------------------------------------------------

void test_search_never_gives_up_and_logs_one_summary_per_second() {
    Board b;
    nrf24::Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    TEST_ASSERT_TRUE(radio.begin());
    t_control::Handshake handshake(radio, b.clock, b.logger);
    b.sink.watch(0, "handshake: searching,");

    handshake.start();
    // Nobody answers: every CMD_START times out. One minute of firmware time.
    b.runMs(60000, [&] {
        radio.poll();
        handshake.update(false);
    });

    TEST_ASSERT_EQUAL(HandshakeState::Sending, handshake.state());
    TEST_ASSERT_EQUAL_UINT32(0, handshake.acked());
    // ~20 Hz (TX-01); the exact count depends on where the timeout and the period line up.
    TEST_ASSERT_UINT32_WITHIN(60, 1150, handshake.sent());
    TEST_ASSERT_EQUAL_UINT(59, b.sink.hits(0));   // at 1 s, 2 s ... 59 s
    // Steady logs: the summary and the radio snapshot once per second; no line per try
    // (would be ~1200).
    TEST_ASSERT_LESS_THAN_UINT(130, b.sink.lines());
}

void test_search_ends_on_a_ready_reply() {
    Board b;
    nrf24::Transmitter radio(b.spi, b.gpio, b.clock, PIN_CE);
    TEST_ASSERT_TRUE(radio.begin());
    t_control::Handshake handshake(radio, b.clock, b.logger);
    handshake.start();
    b.runMs(5000, [&] {
        radio.poll();
        handshake.update(false);
    });
    TEST_ASSERT_EQUAL(HandshakeState::Sending, handshake.state());

    // The bench shows up: its ready HSK_RESP rides on the next ack.
    protocol::HskResp resp{};
    resp.type = static_cast<uint8_t>(protocol::MsgType::HSK_RESP);
    resp.state = static_cast<uint8_t>(protocol::SystemState::LINK);
    resp.fw_version = protocol::PROTOCOL_VERSION;
    bool replied = false;
    b.runMs(200, [&] {
        radio.poll();
        if (!replied && b.chip.tx.count > 0) {
            b.chip.onAirDelivered(&resp, sizeof(resp));
            replied = true;
        }
        handshake.update(false);
    });

    TEST_ASSERT_EQUAL(HandshakeState::Done, handshake.state());
}

// --- Bench waiting -------------------------------------------------------------------------

void test_bench_says_it_waits_until_the_first_cmd_start() {
    Board b;
    nrf24::Receiver radio(b.spi, b.gpio, b.clock, PIN_CE);
    t_bench::StubSelfTest self_test;
    t_bench::Tbench bench(radio, b.clock, b.logger, self_test);
    b.sink.watch(0, "waiting for CMD_START");
    b.sink.watch(1, "CMD_START received");

    bench.setup();
    b.runMs(10000, [&] { bench.poll(); });
    // The radio comes up at t = 0; the first line one period later: 1 s ... 9 s.
    TEST_ASSERT_EQUAL_UINT(9, b.sink.hits(0));

    protocol::CmdStart start{};
    start.hdr.type = static_cast<uint8_t>(protocol::MsgType::CMD_START);
    nrf24::Frame reply;
    b.chip.onAirReceive(&start, sizeof(start), reply);
    b.runMs(10000, [&] { bench.poll(); });

    TEST_ASSERT_EQUAL_UINT(1, b.sink.hits(1));
    TEST_ASSERT_EQUAL_UINT(9, b.sink.hits(0));   // silent once found
}

int main(int, char**) {
    UNITY_BEGIN();
    RUN_TEST(test_radio_retried_every_period_with_one_log_per_try);
    RUN_TEST(test_radio_found_once_the_chip_appears_then_left_alone);
    RUN_TEST(test_search_never_gives_up_and_logs_one_summary_per_second);
    RUN_TEST(test_search_ends_on_a_ready_reply);
    RUN_TEST(test_bench_says_it_waits_until_the_first_cmd_start);
    return UNITY_END();
}

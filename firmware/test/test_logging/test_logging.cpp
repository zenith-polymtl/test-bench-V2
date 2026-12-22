// Tests the debug log (logging/log.hpp) through SerialSink and MockUart, with a mock clock:
// formatting, levels, ordering, a full UART, and a full queue.
#include <string.h>
#include <unity.h>

#include "hal/mock/mock_clock.hpp"
#include "hal/mock/mock_uart.hpp"
#include "logging/log.hpp"
#include "logging/serial_sink.hpp"

using namespace logging;

namespace {

// Everything a test needs: a Logger that writes to a mock UART.
struct Rig {
    hal::MockClock clock;
    hal::MockUart uart;
    SerialSink sink{uart};
    Logger logger{clock, sink};

    // Text sent so far, as a '\0'-terminated string (the mock stores raw bytes).
    const char* text() {
        const size_t n = uart.capturedSize();
        memcpy(buf_, uart.captured(), n);
        buf_[n] = '\0';
        return buf_;
    }

    unsigned lines() {
        unsigned count = 0;
        for (const char* p = text(); *p != '\0'; p++) count += (*p == '\n');
        return count;
    }

    // Flushes until the queue is empty (one flush only sends a few lines).
    void flushAll() {
        for (int i = 0; i < 20 && logger.pending() > 0; i++) logger.flush();
    }

private:
    char buf_[hal::MockUart::CAPTURE_MAX_BYTES + 1];
};

}  // namespace

void setUp() {}
void tearDown() {}

void test_line_has_time_level_text_and_newline() {
    Rig r;

    r.clock.advanceMs(1234);
    LOG_INFO(r.logger, "frames=%u", 3u);
    r.logger.flush();

    TEST_ASSERT_EQUAL_STRING("[1234 ms] INFO  frames=3\n", r.text());
}

void test_nothing_reaches_the_uart_before_flush() {
    Rig r;

    LOG_INFO(r.logger, "hello");

    TEST_ASSERT_EQUAL_UINT(0, r.uart.capturedSize());
    TEST_ASSERT_EQUAL_UINT(1, r.logger.pending());
}

void test_runtime_level_filters_lower_levels() {
    Rig r;
    r.logger.setLevel(LogLevel::Warn);

    LOG_DEBUG(r.logger, "d");
    LOG_INFO(r.logger, "i");
    LOG_WARN(r.logger, "w");
    LOG_ERROR(r.logger, "e");
    r.logger.flush();

    TEST_ASSERT_EQUAL_UINT(2, r.lines());
    TEST_ASSERT_NULL(strstr(r.text(), "DEBUG"));
    TEST_ASSERT_NULL(strstr(r.text(), "INFO"));
    TEST_ASSERT_NOT_NULL(strstr(r.text(), "WARN"));
    TEST_ASSERT_NOT_NULL(strstr(r.text(), "ERROR"));
    // A filtered message is not a lost message.
    TEST_ASSERT_EQUAL_UINT32(0, r.logger.dropped());
}

void test_lines_come_out_in_order() {
    Rig r;

    LOG_INFO(r.logger, "first");
    LOG_INFO(r.logger, "second");
    r.logger.flush();

    const char* first = strstr(r.text(), "first");
    const char* second = strstr(r.text(), "second");
    TEST_ASSERT_NOT_NULL(first);
    TEST_ASSERT_NOT_NULL(second);
    TEST_ASSERT_TRUE(first < second);
}

void test_flush_sends_at_most_a_few_lines_per_call() {
    Rig r;

    for (size_t i = 0; i < LOG_FLUSH_MAX_LINES + 2; i++) LOG_INFO(r.logger, "x");
    r.logger.flush();

    TEST_ASSERT_EQUAL_UINT(LOG_FLUSH_MAX_LINES, r.lines());
    TEST_ASSERT_EQUAL_UINT(2, r.logger.pending());
    r.logger.flush();
    TEST_ASSERT_EQUAL_UINT(LOG_FLUSH_MAX_LINES + 2, r.lines());
    TEST_ASSERT_EQUAL_UINT(0, r.logger.pending());
}

void test_full_uart_keeps_the_lines_and_retries_in_order() {
    Rig r;
    const size_t free_before = r.uart.freeBytes();

    LOG_INFO(r.logger, "first");
    LOG_INFO(r.logger, "second");
    r.uart.setFreeBytes(0);  // TX buffer full
    r.logger.flush();
    TEST_ASSERT_EQUAL_UINT(0, r.uart.capturedSize());
    TEST_ASSERT_EQUAL_UINT(2, r.logger.pending());  // nothing lost

    r.uart.setFreeBytes(free_before);
    r.logger.flush();
    TEST_ASSERT_EQUAL_UINT(0, r.logger.pending());
    TEST_ASSERT_EQUAL_UINT(2, r.lines());
    TEST_ASSERT_TRUE(strstr(r.text(), "first") < strstr(r.text(), "second"));
}

void test_full_queue_drops_new_messages_and_counts_them() {
    Rig r;
    const size_t free_before = r.uart.freeBytes();
    r.uart.setFreeBytes(0);  // nothing leaves, so the queue fills up

    for (size_t i = 0; i < LOG_QUEUE_SLOTS + 3; i++)
        LOG_INFO(r.logger, "n=%u", static_cast<unsigned>(i));

    TEST_ASSERT_EQUAL_UINT(LOG_QUEUE_SLOTS, r.logger.pending());
    TEST_ASSERT_EQUAL_UINT32(3, r.logger.dropped());

    // The OLDEST messages survive (the start of a failure is the useful part).
    r.uart.setFreeBytes(free_before);
    r.flushAll();
    TEST_ASSERT_NOT_NULL(strstr(r.text(), "n=0\n"));
    TEST_ASSERT_NOT_NULL(strstr(r.text(), "n=15\n"));
    TEST_ASSERT_NULL(strstr(r.text(), "n=16\n"));
}

void test_queue_frees_up_after_flush() {
    Rig r;

    for (int round = 0; round < 10; round++) {  // wraps the ring several times
        for (size_t i = 0; i < LOG_FLUSH_MAX_LINES; i++) LOG_INFO(r.logger, "r%d", round);
        r.logger.flush();
        r.uart.clearCapture();
        r.uart.setFreeBytes(hal::MockUart::CAPTURE_MAX_BYTES);
    }

    TEST_ASSERT_EQUAL_UINT32(0, r.logger.dropped());
    TEST_ASSERT_EQUAL_UINT(0, r.logger.pending());
}

void test_long_message_is_truncated_and_still_ends_with_newline() {
    Rig r;
    char big[300];
    memset(big, 'a', sizeof(big) - 1);
    big[sizeof(big) - 1] = '\0';

    LOG_ERROR(r.logger, "%s", big);
    r.logger.flush();

    const size_t len = strlen(r.text());
    TEST_ASSERT_EQUAL_UINT(1, r.lines());
    TEST_ASSERT_TRUE(len < LOG_LINE_MAX_BYTES);
    TEST_ASSERT_EQUAL_CHAR('\n', r.text()[len - 1]);
}

void test_time_is_taken_when_logging_not_when_flushing() {
    Rig r;

    r.clock.advanceMs(10);
    LOG_INFO(r.logger, "early");
    r.clock.advanceMs(500);
    r.logger.flush();

    TEST_ASSERT_NOT_NULL(strstr(r.text(), "[10 ms]"));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_line_has_time_level_text_and_newline);
    RUN_TEST(test_nothing_reaches_the_uart_before_flush);
    RUN_TEST(test_runtime_level_filters_lower_levels);
    RUN_TEST(test_lines_come_out_in_order);
    RUN_TEST(test_flush_sends_at_most_a_few_lines_per_call);
    RUN_TEST(test_full_uart_keeps_the_lines_and_retries_in_order);
    RUN_TEST(test_full_queue_drops_new_messages_and_counts_them);
    RUN_TEST(test_queue_frees_up_after_flush);
    RUN_TEST(test_long_message_is_truncated_and_still_ends_with_newline);
    RUN_TEST(test_time_is_taken_when_logging_not_when_flushing);
    return UNITY_END();
}

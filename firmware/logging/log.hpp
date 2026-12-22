#pragma once
// Debug log: levels, a fixed-size queue, and sinks (where the text goes).
//
// This is NOT the SD data log of telemetrie.md section 3 (LOG-01..06). That one writes
// sensor data in a documented CSV format; this one carries free-form diagnostic lines
// ("CMD_START received") for the people debugging the firmware. They may share a sink
// later, never a format.
//
// How it works:
//   log()    formats the message into a fixed slot of a queue and returns. It never
//            blocks and never allocates. If the queue is full the message is dropped and
//            counted (dropped()).
//   flush()  called once at the END of loop() (loop order: monitoring -> commands ->
//            telemetry -> logging). Hands at most LOG_FLUSH_MAX_LINES lines to the sink.
//            A sink that refuses a line (ILogSink::tryWrite() == false) keeps it queued:
//            it is retried at the next flush, in order.
//
// Choices (AGENTS.md "document implementation choices"):
//   - Fixed queue, text formatted when log() is called. Chosen because the text is then
//     safe whatever happens to the arguments afterwards (a pointer to a string that changes
//     is not read later), and there is no allocation. Rejected: storing the arguments and
//     formatting at flush time (less work in the hot path, but every argument type needs
//     handling and a dangling pointer prints garbage).
//   - A full queue drops the NEW message. Chosen because the first lines of a failure are
//     usually the cause, the later ones the consequence. Rejected: dropping the oldest
//     like the SD log does (LOG-06): more complex ring handling for little gain here.
//   - Header-only, no global logger: each module owns its Logger and passes it down, like
//     the HAL objects. Chosen so tests can build their own with a mock sink and no
//     platformio.ini change. Rejected: a global singleton (hidden state, harder to test).
//   - Not safe to call from an ISR or from two contexts at once (single-core, loop only).
//     An ISR sets a flag and the loop logs it (AGENTS.md: keep ISRs short).
//   - Format with %d %u %lu %s %x only. Float formatting costs a lot of time and code, and
//     whether the Teensy's snprintf allocates memory was not checked: not measured.

#include <stdarg.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "hal/clock.hpp"

#ifndef LOG_COMPILE_MIN_LEVEL
// Messages below this level are not even compiled in (0 = Debug, 1 = Info, 2 = Warn,
// 3 = Error). Override with -D LOG_COMPILE_MIN_LEVEL=1 in platformio.ini for a quieter build.
#define LOG_COMPILE_MIN_LEVEL 0
#endif

namespace logging {

enum class LogLevel : uint8_t { Debug = 0, Info = 1, Warn = 2, Error = 3, Off = 4 };

// With the default minimum (0) the comparison is "always true", which is the point: every
// level is compiled in. The warning is silenced here so it does not hide real ones.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wtype-limits"
constexpr bool isCompiledIn(LogLevel level) {
    return static_cast<int>(level) >= LOG_COMPILE_MIN_LEVEL;
}
#pragma GCC diagnostic pop

// Provisional sizes, not tuned on hardware. 16 x ~84 bytes of RAM per Logger.
constexpr size_t LOG_QUEUE_SLOTS = 16;
constexpr size_t LOG_TEXT_MAX_BYTES = 80;   // message text, with the trailing '\0'
constexpr size_t LOG_LINE_MAX_BYTES = 128;  // "[t ms] LEVEL text\n", always fits (see formatLine)
// A sink is non-blocking, so this only bounds the work done in one pass of loop().
constexpr size_t LOG_FLUSH_MAX_LINES = 4;

// Where finished lines go (Serial, later the SD card, a test mock...).
class ILogSink {
public:
    virtual ~ILogSink() = default;

    // Takes the WHOLE line and returns true, or takes nothing and returns false (the
    // Logger then keeps the line and retries later). Never blocks.
    virtual bool tryWrite(const char* line, size_t len) = 0;
};

namespace detail {
inline const char* levelName(LogLevel level) {
    switch (level) {
        case LogLevel::Debug: return "DEBUG";
        case LogLevel::Info: return "INFO";
        case LogLevel::Warn: return "WARN";
        case LogLevel::Error: return "ERROR";
        default: return "?";
    }
}
}  // namespace detail

class Logger {
public:
    Logger(hal::IClock& clock, ILogSink& sink) : clock_(clock), sink_(sink) {}

    // Runtime filter on top of the compile-time one (LOG_COMPILE_MIN_LEVEL).
    void setLevel(LogLevel level) { min_level_ = level; }
    LogLevel level() const { return min_level_; }

    // printf-style. The attribute makes the compiler check the format against the arguments
    // (in a member function `this` is argument 1, so the format is argument 3).
    __attribute__((format(printf, 3, 4))) void log(LogLevel level, const char* fmt, ...) {
        if (fmt == nullptr || level == LogLevel::Off || level < min_level_) return;
        if (count_ == LOG_QUEUE_SLOTS) {
            dropped_++;
            return;
        }
        Entry& e = slots_[(head_ + count_) % LOG_QUEUE_SLOTS];
        va_list args;
        va_start(args, fmt);
        vsnprintf(e.text, sizeof(e.text), fmt, args);  // truncates, always '\0'-terminated
        va_end(args);
        e.t_ms = clock_.nowMs();
        e.level = level;
        count_++;
    }

    // Call once per loop(), after everything that matters.
    void flush() {
        for (size_t sent = 0; count_ > 0 && sent < LOG_FLUSH_MAX_LINES; sent++) {
            char line[LOG_LINE_MAX_BYTES];
            const size_t len = formatLine(slots_[head_], line, sizeof(line));
            if (!sink_.tryWrite(line, len)) return;  // keep it, retry at the next flush
            head_ = (head_ + 1) % LOG_QUEUE_SLOTS;
            count_--;
        }
    }

    size_t pending() const { return count_; }
    // Messages lost because the queue was full (same idea as `log_dropped`, LOG-06).
    uint32_t dropped() const { return dropped_; }

private:
    struct Entry {
        uint32_t t_ms = 0;
        LogLevel level = LogLevel::Debug;
        char text[LOG_TEXT_MAX_BYTES] = {};
    };

    // "[12345 ms] INFO  text\n". The longest prefix is about 22 bytes and the text at most
    // 79, so the newline always fits in LOG_LINE_MAX_BYTES.
    static size_t formatLine(const Entry& e, char* out, size_t cap) {
        const int n = snprintf(out, cap, "[%lu ms] %-5s %s\n", static_cast<unsigned long>(e.t_ms),
                               detail::levelName(e.level), e.text);
        if (n < 0) return 0;
        return static_cast<size_t>(n) < cap ? static_cast<size_t>(n) : cap - 1;
    }

    hal::IClock& clock_;
    ILogSink& sink_;
    LogLevel min_level_ = LogLevel::Debug;
    Entry slots_[LOG_QUEUE_SLOTS];
    size_t head_ = 0;   // oldest entry
    size_t count_ = 0;  // entries waiting
    uint32_t dropped_ = 0;
};

}  // namespace logging

// The macros check the compile-time level first, so a stripped message costs nothing (the
// compiler removes the dead branch but still type-checks the arguments).
//   LOG_INFO(logger, "handshake: %u frames", n);
#define LOG_AT(logger, lvl, ...)                          \
    do {                                                  \
        if (logging::isCompiledIn(lvl)) (logger).log((lvl), __VA_ARGS__); \
    } while (0)
#define LOG_DEBUG(logger, ...) LOG_AT(logger, logging::LogLevel::Debug, __VA_ARGS__)
#define LOG_INFO(logger, ...) LOG_AT(logger, logging::LogLevel::Info, __VA_ARGS__)
#define LOG_WARN(logger, ...) LOG_AT(logger, logging::LogLevel::Warn, __VA_ARGS__)
#define LOG_ERROR(logger, ...) LOG_AT(logger, logging::LogLevel::Error, __VA_ARGS__)

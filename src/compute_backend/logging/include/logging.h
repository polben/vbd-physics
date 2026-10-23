#pragma once

#include <chrono>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <mutex>

namespace logging
{

enum class Level
{
    INFO,
    DEBUG,
    WARN,
    ERROR
};

inline const char* level_to_color(Level level)
{
    switch (level)
    {
        case Level::INFO:  return "\033[36m"; // Cyan
        case Level::DEBUG: return "\033[32m"; // Green
        case Level::WARN:  return "\033[33m"; // Yellow
        case Level::ERROR: return "\033[31m"; // Red
    }

    return "\033[0m"; // Reset
}

inline constexpr const char* COLOR_RESET = "\033[0m";


inline const char* level_to_string(Level level)
{
    switch (level)
    {
        case Level::INFO:  return "INFO";
        case Level::DEBUG: return "DEBUG";
        case Level::WARN:  return "WARN";
        case Level::ERROR: return "ERROR";
    }

    return "UNKNOWN";
}

inline std::mutex& output_mutex()
{
    static std::mutex mutex;
    return mutex;
}

static inline Level kLogLevel = Level::DEBUG;

// RAII logger: automatically prints the message when destroyed.
class LogLine
{
public:
    explicit LogLine(Level level, bool enabled = true)
        : level_(level), enabled_(enabled)
    {
        if (enabled_)
        {
            stream_ << std::fixed << std::setprecision(32);

            stream_ << level_to_color(level_)
                << '[' << level_to_string(level_) << ']'
                << COLOR_RESET << ' ';

        }
    }

    ~LogLine()
    {
        if (enabled_)
        {
            std::lock_guard<std::mutex> lock(output_mutex());

            std::ostream& output =
                (level_ == Level::ERROR) ? std::cerr : std::cout;

            switch (kLogLevel) {
                case logging::Level::INFO:
                    if(level_ != Level::DEBUG){
                        output << stream_.str() << '\n';
                    }
                    break;
                
                default:
                    output << stream_.str() << '\n';
                    break;
            }

        }
    }

    // Support arbitrary streamable types.
    template <typename T>
    LogLine& operator<<(const T& value)
    {
        if (enabled_)
        {
            stream_ << value;
        }

        return *this;
    }

    // Support manipulators such as std::endl and std::hex.
    LogLine& operator<<(std::ostream& (*manip)(std::ostream&))
    {
        if (enabled_)
        {
            manip(stream_);
        }

        return *this;
    }

    LogLine(const LogLine&) = delete;
    LogLine& operator=(const LogLine&) = delete;

private:
    Level level_;
    bool enabled_;
    std::ostringstream stream_;
};


// Throttle state, independently maintained per logging call site.
class Throttle
{
public:
    bool ready(std::chrono::milliseconds interval)
    {
        using Clock = std::chrono::steady_clock;

        const auto now = Clock::now();

        std::lock_guard<std::mutex> lock(mutex_);

        if (!initialized_ || now - last_ >= interval)
        {
            last_ = now;
            initialized_ = true;
            return true;
        }

        return false;
    }

private:
    std::mutex mutex_;
    std::chrono::steady_clock::time_point last_{};
    bool initialized_{false};
};

} // namespace logging


// Regular logging

#define LOG_INFO()  logging::LogLine(logging::Level::INFO)
#define LOG_DEBUG() logging::LogLine(logging::Level::DEBUG)
#define LOG_WARN()  logging::LogLine(logging::Level::WARN)
#define LOG_ERROR() logging::LogLine(logging::Level::ERROR)


// Throttled logging

#define LOG_INFO_THROTTLE(interval_ms)                              \
    logging::LogLine(logging::Level::INFO,                          \
        [] {                                                        \
            static logging::Throttle throttle;                     \
            return throttle.ready(                                  \
                std::chrono::milliseconds(interval_ms));            \
        }())

#define LOG_DEBUG_THROTTLE(interval_ms)                             \
    logging::LogLine(logging::Level::DEBUG,                         \
        [] {                                                        \
            static logging::Throttle throttle;                     \
            return throttle.ready(                                  \
                std::chrono::milliseconds(interval_ms));            \
        }())

#define LOG_WARN_THROTTLE(interval_ms)                              \
    logging::LogLine(logging::Level::WARN,                          \
        [] {                                                        \
            static logging::Throttle throttle;                     \
            return throttle.ready(                                  \
                std::chrono::milliseconds(interval_ms));            \
        }())

#define LOG_ERROR_THROTTLE(interval_ms)                             \
    logging::LogLine(logging::Level::ERROR,                         \
        [] {                                                        \
            static logging::Throttle throttle;                     \
            return throttle.ready(                                  \
                std::chrono::milliseconds(interval_ms));            \
        }())

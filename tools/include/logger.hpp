#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <queue>
#include <sstream>
#include <thread>

#ifdef _WIN32
#define NOMINMAX
#include <Windows.h> // 包含 Windows API 头文件
#undef NOMINMAX
#endif

namespace TiGER {

class Logger {
public:
    enum class Level {
        Debug,
        Info,
        Warning,
        Error,
        Off // 关闭日志
    };

    struct LogMessage {
        Level level;
        std::string message;
        std::chrono::system_clock::time_point timestamp;
    };
    class StreamLogger {
    public:
        explicit StreamLogger(Level level)
            : level_(level)
        {}
        ~StreamLogger()
        {
            if (!buffer_.str().empty()) {
                Logger::instance().enqueueMessage(level_, buffer_.str());
            }
        }
        StreamLogger(const StreamLogger &) = delete;
        StreamLogger &operator=(const StreamLogger &) = delete;
        StreamLogger(StreamLogger &&) = default;
        StreamLogger &operator=(StreamLogger &&) = default;

        template <typename T>
        StreamLogger &operator<<(const T &msg)
        {
            buffer_ << msg;
            return *this;
        }
        StreamLogger &operator<<(std::ostream &(*manip)(std::ostream &))
        {
            if (manip == static_cast<std::ostream &(*)(std::ostream &)>(std::endl)) {
                Logger::instance().enqueueMessage(level_, buffer_.str());
                buffer_.str("");
            } else {
                buffer_ << manip;
            }
            return *this;
        }

    private:
        Level level_;
        std::ostringstream buffer_;
    };

    // 获取单例实例
    static Logger &instance()
    {
        static Logger logger;
        return logger;
    }

    // 设置日志级别
    void setLevel(Level level) { logLevel_.store(level, std::memory_order_relaxed); }

    // 设置日志文件路径
    void setLogFile(const std::string &filePath, bool append = true)
    {
        std::lock_guard<std::mutex> lock(fileMutex_);
        if (logFile_.is_open()) {
            logFile_.close();
        }
        auto mode = append ? std::ios_base::app : std::ios_base::out;
        logFile_.open(filePath, mode);
        if (!logFile_.is_open()) {
            error("Failed to open log file: %s", filePath.c_str());
        }
    }

    void closeLogFile()
    {
        std::lock_guard<std::mutex> lock(fileMutex_);
        if (logFile_.is_open()) {
            logFile_.close();
        }
    }

    // 启动和停止异步日志
    void startAsyncLogging()
    {
        if (running_.load(std::memory_order_relaxed)) {
            return;
        }
        running_.store(true, std::memory_order_relaxed);
        logThread_ = std::thread(&Logger::logThreadFunc, this);
    }

    void stopAsyncLogging()
    {
        if (!running_.load(std::memory_order_relaxed)) {
            return;
        }
        running_.store(false, std::memory_order_relaxed);
        queueCond_.notify_one();
        if (logThread_.joinable()) {
            logThread_.join();
        }
    }

    // ... (流式和格式化日志接口保持不变) ...
    static StreamLogger debug() { return StreamLogger(Level::Debug); }
    static StreamLogger info() { return StreamLogger(Level::Info); }
    static StreamLogger warning() { return StreamLogger(Level::Warning); }
    static StreamLogger error() { return StreamLogger(Level::Error); }
    template <typename... Args>
    static void debug(const char *format, Args... args)
    {
        instance().logFormatted(Level::Debug, format, args...);
    }
    template <typename... Args>
    static void info(const char *format, Args... args)
    {
        instance().logFormatted(Level::Info, format, args...);
    }
    template <typename... Args>
    static void warning(const char *format, Args... args)
    {
        instance().logFormatted(Level::Warning, format, args...);
    }
    template <typename... Args>
    static void error(const char *format, Args... args)
    {
        instance().logFormatted(Level::Error, format, args...);
    }

private:
    Logger()
        : running_(false)
        , logLevel_(Level::Info)
    {
#ifdef _WIN32
        hConsole_ = GetStdHandle(STD_OUTPUT_HANDLE);
        if (hConsole_ == INVALID_HANDLE_VALUE) {
            hConsole_ = GetStdHandle(STD_ERROR_HANDLE);
        }
#endif
    }
    ~Logger()
    {
        stopAsyncLogging();
        closeLogFile();
    }

    // ... (禁止拷贝和移动、以及内部实现函数基本保持不变) ...
    Logger(const Logger &) = delete;
    Logger &operator=(const Logger &) = delete;

    void enqueueMessage(Level level, const std::string &message)
    {
        if (level < logLevel_.load(std::memory_order_relaxed)) {
            return;
        }
        LogMessage logMsg{level, message, std::chrono::system_clock::now()};
        if (running_.load(std::memory_order_relaxed)) {
            std::lock_guard<std::mutex> lock(queueMutex_);
            logQueue_.push(std::move(logMsg));
            queueCond_.notify_one();
        } else {
            outputLog(logMsg);
        }
    }

    void logThreadFunc()
    {
        while (running_.load(std::memory_order_relaxed) || !logQueue_.empty()) {
            std::unique_lock<std::mutex> lock(queueMutex_);
            queueCond_.wait(lock, [this] {
                return !logQueue_.empty() || !running_.load(std::memory_order_relaxed);
            });
            if (!logQueue_.empty()) {
                auto msg = std::move(logQueue_.front());
                logQueue_.pop();
                lock.unlock();
                outputLog(msg);
            }
        }
    }

    void outputLog(const LogMessage &msg)
    {
        std::lock_guard<std::mutex> outputLock(outputMutex_);
        // --- 输出到控制台 (逻辑不变) ---
#ifdef _WIN32
        if (hConsole_ != INVALID_HANDLE_VALUE) {
            CONSOLE_SCREEN_BUFFER_INFO csbi;
            GetConsoleScreenBufferInfo(hConsole_, &csbi);
            WORD originalColor = csbi.wAttributes;
            std::cout << "[" << formatTime(msg.timestamp) << "] [";
            SetConsoleTextAttribute(hConsole_, getLevelColorWin(msg.level));
            std::cout << levelToString(msg.level);
            SetConsoleTextAttribute(hConsole_, originalColor);
            std::cout << "] " << msg.message << std::endl;
        } else {
            std::cout << "[" << formatTime(msg.timestamp) << "] [" << levelToString(msg.level)
                      << "] " << msg.message << std::endl;
        }
#else
        std::cout << "[" << formatTime(msg.timestamp) << "] [" << getLevelColor(msg.level)
                  << levelToString(msg.level) << RESET_COLOR << "] " << msg.message << std::endl;
#endif

        // --- 输出到文件 (逻辑不变, if 会自动处理) ---
        {
            std::lock_guard<std::mutex> lock(fileMutex_);
            if (logFile_.is_open()) {
                logFile_ << "[" << formatTime(msg.timestamp) << "] [" << levelToString(msg.level)
                         << "] " << msg.message << std::endl;
            }
        }
    }

    template <typename... Args>
    void logFormatted(Level level, const char *format, Args... args)
    {
        if (level < logLevel_.load(std::memory_order_relaxed)) {
            return;
        }
        int size = snprintf(nullptr, 0, format, args...) + 1;
        if (size <= 0) {
            return;
        }
        std::unique_ptr<char[]> buf(new char[size]);
        snprintf(buf.get(), size, format, args...);
        enqueueMessage(level, buf.get());
    }

    // ... (formatTime, levelToString, getLevelColor 等辅助函数保持不变) ...
    static std::string formatTime(std::chrono::system_clock::time_point tp)
    {
        auto nowTime = std::chrono::system_clock::to_time_t(tp);
        auto nowMS =
            std::chrono::duration_cast<std::chrono::milliseconds>(tp.time_since_epoch()) % 1000;
        std::ostringstream oss;
        oss << std::put_time(std::localtime(&nowTime), "%Y-%m-%d %H:%M:%S") << "."
            << std::setfill('0') << std::setw(3) << nowMS.count();
        return oss.str();
    }
    static const char *levelToString(Level level)
    {
        switch (level) {
            case Level::Debug:
                return "debug";
            case Level::Info:
                return "info";
            case Level::Warning:
                return "warning";
            case Level::Error:
                return "error";
            default:
                return "UNKNOWN";
        }
    }
#ifdef _WIN32
    WORD getLevelColorWin(Level level)
    {
        switch (level) {
            case Level::Debug:
                return FOREGROUND_BLUE | FOREGROUND_GREEN;
            case Level::Info:
                return FOREGROUND_GREEN;
            case Level::Warning:
                return FOREGROUND_RED | FOREGROUND_GREEN | FOREGROUND_INTENSITY;
            case Level::Error:
                return FOREGROUND_RED | FOREGROUND_INTENSITY;
            default:
                return FOREGROUND_BLUE | FOREGROUND_GREEN | FOREGROUND_RED;
        }
    }
#else
    static const char *getLevelColor(Level level)
    {
        switch (level) {
            case Level::Debug:
                return "\033[36m";
            case Level::Info:
                return "\032m";
            case Level::Warning:
                return "\033[33m";
            case Level::Error:
                return "\033[31m";
            default:
                return "";
        }
    }
#endif

private:
#ifndef _WIN32
    static constexpr const char *RESET_COLOR = "\033[0m";
#endif
#ifdef _WIN32
    HANDLE hConsole_ = INVALID_HANDLE_VALUE;
#endif
    std::mutex outputMutex_;
    std::atomic<bool> running_;
    std::atomic<Level> logLevel_;
    std::thread logThread_;
    std::queue<LogMessage> logQueue_;
    std::mutex queueMutex_;
    std::condition_variable queueCond_;
    std::ofstream logFile_;
    std::mutex fileMutex_;
};

} // namespace TiGER

// 日志打印宏
#define TiGER_DEBUG(format, ...)   TiGER::Logger::debug(format, ##__VA_ARGS__)
#define TiGER_INFO(format, ...)    TiGER::Logger::info(format, ##__VA_ARGS__)
#define TiGER_WARNING(format, ...) TiGER::Logger::warning(format, ##__VA_ARGS__)
#define TiGER_ERROR(format, ...)   TiGER::Logger::error(format, ##__VA_ARGS__)

// 设置和关闭日志文件宏
#define TiGER_SET_LOG_FILE(filepath, ...) \
    TiGER::Logger::instance().setLogFile(filepath, ##__VA_ARGS__)
#define TiGER_CLOSE_LOG_FILE() TiGER::Logger::instance().closeLogFile()

// ... (计时宏保持不变) ...
#define TiGER_TIMER_START(name) auto name##TimerStart = std::chrono::high_resolution_clock::now();
#define TiGER_TIMER_END_SEC(name)                                                               \
    std::chrono::duration<double>(std::chrono::high_resolution_clock::now() - name##TimerStart) \
        .count()
#define TIGER_TIMER_END_MS(name)                                                          \
    std::chrono::duration<double, std::milli>(std::chrono::high_resolution_clock::now() - \
                                              name##TimerStart)                           \
        .count()
#define TIGER_TIMER_END_US(name)                                                          \
    std::chrono::duration<double, std::micro>(std::chrono::high_resolution_clock::now() - \
                                              name##TimerStart)                           \
        .count()

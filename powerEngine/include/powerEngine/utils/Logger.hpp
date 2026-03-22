#pragma once

#include <string>
#include <iostream>
#include <fstream>
#include <mutex>
#include <cstdarg>   // va_list

namespace PowerEngine {
    namespace Util {
        enum class LogLevel {
            Debug,      // 💡 Debug 레벨 추가 (보통 가장 낮은 레벨로 최상단에 위치)
            Info,
            Warning,
            Error,
            Critical
        };

        class Logger {
        public:
            static Logger& getInstance();

            // 💡 위치 정보(file, func, line)를 받도록 매개변수 확장
            void log(LogLevel level, bool showUI, const char* file, const char* func, int line, const char* format, ...);
            
            void debug(const char* file, const char* func, int line, const char* format, ...); // 💡 멤버 함수 추가
            void info(const char* file, const char* func, int line, const char* format, ...);
            void warn(const char* file, const char* func, int line, const char* format, ...);
            void error(const char* file, const char* func, int line, const char* format, ...);

            void setLogFile(const std::string& filePath);
            void setConsoleOutput(bool enable) { m_consoleEnable = enable; }

        private:
            Logger();
            ~Logger();
            Logger(const Logger&) = delete;
            Logger& operator=(const Logger&) = delete;

            void vlog(LogLevel level, bool showUI, const char* file, const char* func, int line, const char* format, va_list args);
            std::string getLevelString(LogLevel level);
            void write(LogLevel level, const char* file, const char* func, int line, const std::string& message);

            std::mutex m_mutex;
            std::ofstream m_fileStream;
            bool m_consoleEnable = true;
            bool m_fileEnable = false;
        };

        // =========================================================================
        // 💡 컴파일러 매크로(__FILE__, __func__, __LINE__)를 이용해 위치를 자동 캡처
        // =========================================================================
        #define LOG_DEBUG(fmt, ...)  PowerEngine::Util::Logger::getInstance().log(PowerEngine::Util::LogLevel::Debug,   false, __FILE__, __func__, __LINE__, fmt, ##__VA_ARGS__) // 💡 매크로 추가
        #define LOG_INFO(fmt, ...)   PowerEngine::Util::Logger::getInstance().log(PowerEngine::Util::LogLevel::Info,    false, __FILE__, __func__, __LINE__, fmt, ##__VA_ARGS__)
        #define LOG_WARN(fmt, ...)   PowerEngine::Util::Logger::getInstance().log(PowerEngine::Util::LogLevel::Warning, false, __FILE__, __func__, __LINE__, fmt, ##__VA_ARGS__)
        #define LOG_ERROR(fmt, ...)  PowerEngine::Util::Logger::getInstance().log(PowerEngine::Util::LogLevel::Error,   false, __FILE__, __func__, __LINE__, fmt, ##__VA_ARGS__)

        #define LOG_UI_WARN(fmt, ...)  PowerEngine::Util::Logger::getInstance().log(PowerEngine::Util::LogLevel::Warning, true, __FILE__, __func__, __LINE__, fmt, ##__VA_ARGS__)
        #define LOG_UI_ERROR(fmt, ...) PowerEngine::Util::Logger::getInstance().log(PowerEngine::Util::LogLevel::Error,   true, __FILE__, __func__, __LINE__, fmt, ##__VA_ARGS__)
    }
}
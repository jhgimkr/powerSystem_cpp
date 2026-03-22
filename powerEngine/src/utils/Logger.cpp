#include "powerEngine/utils/Logger.hpp" // 💡 실제 프로젝트 경로에 맞게 수정해주세요
#include <ctime>
#include <cstdio>
#include <cstring>

// Windows 환경 대응 (MessageBox, OutputDebugString 용)
#ifdef _WIN32
    #ifndef WIN32_LEAN_AND_MEAN
        #define WIN32_LEAN_AND_MEAN
    #endif
    #include <windows.h>
#endif

namespace PowerEngine {
    namespace Util {

        Logger& Logger::getInstance() {
            static Logger instance;
            return instance;
        }

        Logger::Logger() : m_consoleEnable(true), m_fileEnable(false) {}

        Logger::~Logger() {
            if (m_fileStream.is_open()) m_fileStream.close();
        }

        void Logger::setLogFile(const std::string& filePath) {
            std::lock_guard<std::mutex> lock(m_mutex);
            if (m_fileStream.is_open()) m_fileStream.close();
            
            m_fileStream.open(filePath, std::ios::app);
            m_fileEnable = m_fileStream.is_open();
        }

        void Logger::vlog(LogLevel level, bool showUI, const char* file, const char* func, int line, const char* format, va_list args) {
            char buffer[2048];
            
            // C++ 표준 가변 인자 포맷팅
            vsnprintf(buffer, sizeof(buffer), format, args);
            
            std::string message(buffer);
            write(level, file, func, line, message);

#ifdef _WIN32
            if (showUI) {
                UINT type = MB_OK;
                switch (level) {
                    case LogLevel::Error: 
                    case LogLevel::Critical: type |= MB_ICONERROR; break;
                    case LogLevel::Warning:  type |= MB_ICONWARNING; break;
                    default:                 type |= MB_ICONINFORMATION; break;
                }
                ::MessageBoxA(NULL, buffer, "PowerEngine Notification", type);
            }
            
            OutputDebugStringA(buffer);
            OutputDebugStringA("\n");
#endif
        }

        void Logger::log(LogLevel level, bool showUI, const char* file, const char* func, int line, const char* format, ...) {
            va_list args;
            va_start(args, format);
            vlog(level, showUI, file, func, line, format, args);
            va_end(args);
        }

        void Logger::info(const char* file, const char* func, int line, const char* format, ...) {
            va_list args; va_start(args, format); vlog(LogLevel::Info, false, file, func, line, format, args); va_end(args);
        }
        
        void Logger::warn(const char* file, const char* func, int line, const char* format, ...) {
            va_list args; va_start(args, format); vlog(LogLevel::Warning, false, file, func, line, format, args); va_end(args);
        }
        
        void Logger::error(const char* file, const char* func, int line, const char* format, ...) {
            va_list args; 
            va_start(args, format); 
            vlog(LogLevel::Error, false, file, func, line, format, args); 
            va_end(args);
        }

        void Logger::debug(const char* file, const char* func, int line, const char* format, ...) {
            va_list args;
            va_start(args, format);
            vlog(LogLevel::Debug, false, file, func, line, format, args);
            va_end(args);
        }

        std::string Logger::getLevelString(LogLevel level) {
            switch (level) {
                case LogLevel::Debug:    return "DEBUG";   // 💡 이 줄을 맨 위에 꼭 추가해 주세요!
                case LogLevel::Info:     return "INFO ";   // (기존 코드들...)
                case LogLevel::Warning:  return "WARN ";
                case LogLevel::Error:    return "ERROR";
                case LogLevel::Critical: return "CRITI";
                default:                 return "UNKNW";
            }
        }

        void Logger::write(LogLevel level, const char* file, const char* func, int line, const std::string& message) {
            std::lock_guard<std::mutex> lock(m_mutex);

            time_t now = time(0);
            tm ltm;
#ifdef _WIN32
            localtime_s(&ltm, &now);
#else
            localtime_r(&now, &ltm);
#endif

            char timeBuf[64];
            snprintf(timeBuf, sizeof(timeBuf), "[%04d-%02d-%02d %02d:%02d:%02d]", 
                    ltm.tm_year + 1900, ltm.tm_mon + 1, ltm.tm_mday, 
                    ltm.tm_hour, ltm.tm_min, ltm.tm_sec);

            // 💡 긴 파일 경로(예: C:/workspace/.../main.cpp)에서 파일명(main.cpp)만 추출
            const char* shortFile = file;
            for (const char* p = file; *p; ++p) {
                if (*p == '/' || *p == '\\') {
                    shortFile = p + 1;
                }
            }

            // 💡 최종 출력 포맷 조립
            char fullLogBuf[4096];
            snprintf(fullLogBuf, sizeof(fullLogBuf), "%s [%s] [%s:%d | %s] %s\n", 
                     timeBuf, getLevelString(level).c_str(), shortFile, line, func, message.c_str());
            
            std::string fullLog(fullLogBuf);

            // 콘솔 출력
            if (m_consoleEnable) {
                std::cout << fullLog; 
            }

            // 파일 출력
            if (m_fileEnable && m_fileStream.is_open()) {
                m_fileStream << fullLog;
                m_fileStream.flush();
            }
        }
    } // namespace Util
} // namespace PowerEngine
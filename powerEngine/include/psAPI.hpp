#pragma once

// Windows 환경일 경우에만 dllexport/dllimport 작동
#ifdef _WIN32
    // CMake에서 SHARED 라이브러리(powerEngine)를 빌드할 때 자동으로 선언해 주는 매크로입니다.
    #ifdef PowerEngine_EXPORTS
        // powerEngine 내부에서 빌드 중일 때는 "내보내기(export)"
        #define POWERENGINE_API __declspec(dllexport)
    #else
        // powerTest 등 외부에서 사용할 때는 "가져오기(import)"
        #define POWERENGINE_API __declspec(dllimport)
    #endif
#else
    // 리눅스/맥 환경에서는 빈 매크로로 처리 (이식성 확보)
    #define POWERENGINE_API
#endif
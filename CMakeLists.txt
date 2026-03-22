cmake_minimum_required(VERSION 3.24)
project(PowerSystemPlatform LANGUAGES CXX)

# ---- 1. 전역 빌드 옵션 설정 ----
# 모든 서브 프로젝트에 적용될 공통 설정을 여기서 관리합니다.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(MSVC)
    add_compile_options(/utf-8)
endif()
# ---- 2. 출력 경로 통일 (중요) ----
# 실행 파일(exe)과 라이브러리(dll)가 한 폴더에 생성되게 합니다.
# 이렇게 해야 PowerGUI.exe가 PowerEngine.dll을 자동으로 인식합니다.
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

# ---- 3. 서브 디렉토리 추가 ----
# PowerEngine을 먼저 추가해야 PowerGUI가 이를 참조할 수 있습니다.
add_subdirectory(powerEngine)
add_subdirectory(powerGUI)
add_subdirectory(powerTest)

# ---- 4. 진단용 메시지 (루트에서 한 번만 출력) ----
message(STATUS "================================================")
message(STATUS "빌드 타입: ${CMAKE_BUILD_TYPE}")
message(STATUS "아키텍처: ${CMAKE_SIZEOF_VOID_P} (8이어야 x64)")
message(STATUS "출력 경로: ${CMAKE_RUNTIME_OUTPUT_DIRECTORY}")
message(STATUS "================================================")
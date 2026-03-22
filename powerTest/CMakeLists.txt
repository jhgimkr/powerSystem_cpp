project(powerTest LANGUAGES CXX)

add_executable(powerTest
    src/main.cpp
)

target_link_libraries(powerTest
    PRIVATE powerEngine
)

target_include_directories(powerTest
    PRIVATE
        ${PROJECT_SOURCE_DIR}/PowerEngine/include
)

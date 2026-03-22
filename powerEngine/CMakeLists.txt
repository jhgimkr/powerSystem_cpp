cmake_minimum_required(VERSION 3.24)

project(powerEngine
    VERSION 1.0
    DESCRIPTION "Power System Engine"
    LANGUAGES C CXX
)

# ==============================================================================
# 1. 전역 언어 표준 설정
# ==============================================================================
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# ==============================================================================
# 2. 라이브러리 생성
# ==============================================================================
add_library(powerEngine SHARED)

# ==============================================================================
# 3. 소스 파일 등록 (psOptimalPowerFlow.cpp 추가됨)
# ==============================================================================
target_sources(powerEngine
    PRIVATE
        # Core
        src/psPowerEngine.cpp

        # DB
        src/db/sqlite3.c

        # Entities
        src/entities/psAreas.cpp
        src/entities/psBuses.cpp
        src/entities/psFACTs.cpp
        src/entities/psGens.cpp
        src/entities/psLines.cpp
        src/entities/psLoads.cpp
                
        src/entities/psMultiSections.cpp
        src/entities/psMultiTermDCs.cpp
        src/entities/psOwners.cpp
        src/entities/psSwShunts.cpp

        src/entities/psTRs.cpp
        src/entities/psTwoTermDCs.cpp        
        src/entities/psZones.cpp

        # Maths
        src/maths/BpaSparseSolver.cpp
        src/maths/psKutta.cpp

        # Network
        src/network/psNetwork.cpp
        src/network/psSystem.cpp

        # Solvers
        src/solvers/PowerFlow/psPowerFlow.cpp
        src/solvers/PowerFlow/NewtonRaphson.cpp
        src/solvers/PowerFlow/FastDecoupled.cpp
        src/solvers/PowerFlow/DCPowerFlow.cpp

        src/solvers/Reliability/psContingencyAnalyzer.cpp
        src/solvers/Reliability/psSeverityCalculator.cpp        
        src/solvers/Reliability/psMonteCarloSimulator.cpp  

        src/solvers/ShortCircuit/psShortCircuit.cpp

        
        src/solvers/OPF/psOPF.cpp  # <--- 필수 추가

        # Utils
        src/utils/Tokenizer.cpp
        src/utils/Logger.cpp
)

# ==============================================================================
# 4. Include 경로 (SYSTEM 키워드로 경고 방지)
# ==============================================================================
target_include_directories(powerEngine
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
    
    # SYSTEM으로 등록하면 Eigen 내부의 수많은 경고를 무시할 수 있습니다.
    SYSTEM PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/thirdparty/eigen

    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
)

# ==============================================================================
# 5. 컴파일 정의 및 6. 옵션 (기존 유지)
# ==============================================================================
target_compile_definitions(powerEngine
    PRIVATE
        PowerEngine_EXPORTS
        SQLITE_ENABLE_COLUMN_METADATA
        EIGEN_NO_DEBUG
        EIGEN_MPL2_ONLY
)


# ==============================================================================
# 7 & 8. 속성 설정
# ==============================================================================
set_target_properties(powerEngine PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin
    ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib
    POSITION_INDEPENDENT_CODE ON
)
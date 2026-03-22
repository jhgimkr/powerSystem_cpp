#pragma once

#include <vector>
#include <iostream>
#include <unordered_map> // 💡 1. 해시맵을 위한 헤더 추가
#include "../../network/psSystem.hpp" 
#include "../../maths/BpaSparseSolver.hpp"
#include "../../maths/math_utils.hpp"
#include "../../utils/Logger.hpp"
#include "../../entities/psBuses.hpp"

namespace powerEngine {
namespace Solve {
    constexpr double PI = 3.14159265358979323846;

    struct YBusElement {
        double G = 0.0; // 컨덕턴스 (실수부)
        double B = 0.0; // 서셉턴스 (허수부)
    };

    struct Solution {
        std::vector<double> V;          // V(I): 전압 크기   [pu]
        std::vector<double> theta;      // A(I): 전압 위상각 [rad]
        
        std::vector<double> P_calc;     // 💡 2. 계산된 유효전력 (자코비안 조립 시 재사용) [pu]
        std::vector<double> Q_calc;     // 💡 2. 계산된 무효전력 (자코비안 조립 시 재사용) [pu]
        
        std::vector<double> mismatchP;  // XP(I): P 오차 및 증분 [pu]
        std::vector<double> mismatchQ;  // XQ(I): Q 오차 및 증분 [pu]

    }; 

    class NewtonRaphson {
    public:
        // SystemData와 BpaSparseSolver를 외부(SystemManager)에서 주입받아 사용합니다.
        NewtonRaphson(const Network::SystemData& system);
        ~NewtonRaphson() = default;

        // 1. 초기화: 평탄 시작(Flat Start, V=1.0, Theta=0.0) 또는 초기 전압 세팅
        bool initialize();

        void setBPASparseSolver();
        
        // 💡 새로 추가된 Y-Bus 조립 함수
        void buildYBus(); 

        // 2. 메인 루프: 뉴턴-랩슨 조류 계산을 실행하고 수렴 여부(true/false) 반환
        bool solve();

        // 계산 결과(Solution)를 외부에서 가져갈 수 있도록 제공
        const Solution& getSolution() const { return m_solution; }

    private:
        // 3. 전력 오차 계산: P, Q의 계산값과 스케줄값의 차이(Mismatch)를 구함
        // 반환값: 현재 Iteration의 최대 오차값 (max_error)
        double calculateMismatch();

        // 4. 자코비안 조립: 편미분(dP/dTheta, dP/dV 등)을 계산하여 희소 행렬에 입력
        void buildJacobian();

        // 5. 상태 업데이트: 솔버가 구해준 Delta 값을 이용해 V와 Theta를 갱신
        void updateState();

        // --- 내부 변수 ---
        const Network::SystemData& m_sysData;   // 읽기 전용 계통 데이터
        Math::BpaSparseSolver m_solver;         // 행렬 계산기

        Solution m_solution;                    // 계산 결과 (V, Theta, Mismatch 보관)

        // Y-Bus 희소 행렬 데이터 저장소
        std::vector<YBusElement> m_Ydiag; // 대각 원소 (크기: numBuses)
        std::vector<std::unordered_map<int, YBusElement>> m_Yoff; // 비대각 원소 (상호 어드미턴스)
        
        // 스케줄 전력 (미리 계산해두면 속도가 빠름)
        std::vector<double> m_P_sch; 
        std::vector<double> m_Q_sch; 
        
        // 모선 타입 (1: PQ, 2: PV, 3: Slack)
        std::vector<Entity::BusType> m_busType;
    };
} // namespace Solve
} // namespace powerEngine
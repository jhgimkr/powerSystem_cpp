#pragma once

#include <vector>
#include <random>
#include "powerEngine/network/psSystem.hpp"
#include "powerEngine/solvers/PowerFlow/psPowerFlow.hpp"
#include "powerEngine/solvers/reliability/psSeverityCalculator.hpp" // 심각도 평가 재사용

namespace powerEngine {
namespace Reliability {

    // 몬테카를로 시뮬레이션 결과 지수를 담는 구조체
    struct MCSResult {
        int totalIterations;       // 총 시뮬레이션 횟수 (예: 10,000번)
        int failedStates;          // 조류계산 발산 또는 고립(Islanding) 발생 횟수
        int overloadStates;        // 계산은 성공했으나 심각한 과부하/전압 위반이 발생한 횟수
        
        double LOLP;               // Loss of Load Probability (정전 확률)
        // 향후 EENS(기대 정전 에너지) 등을 여기에 추가할 수 있습니다.
    };

    class psMonteCarloSimulator {
    public:
        psMonteCarloSimulator(std::shared_ptr<Network::psSystem> system, std::shared_ptr<Solve::psPowerFlow> solver);
        ~psMonteCarloSimulator() = default;

        // 시뮬레이션 실행 (기본 10,000회)
        MCSResult runSimulation(int numIterations = 100);
        
        void printReport() const;

    private:
        std::shared_ptr<Network::psSystem> m_pSystem;
        std::shared_ptr<Solve::psPowerFlow> m_pSolver;
        
        MCSResult m_result;

        // 난수 생성기 (Mersenne Twister)
        std::mt19937 m_rng;
        std::uniform_real_distribution<double> m_dist;

        // Base Case 백업용 변수
        std::vector<int> m_baseLineStatus;
        std::vector<int> m_baseTransStatus;
        std::vector<int> m_baseGenStatus;

        void backupBaseCase();
        void restoreBaseCase();
        
        // 각 부품의 고장 확률에 따라 상태를 랜덤하게 결정하는 함수
        void sampleSystemState();
        
        // 고립 계통(Islanding) 검사 함수 (ContingencyAnalyzer의 것을 가져옵니다)
        bool checkSystemConnectivity(); 
    };

} // namespace Reliability
} // namespace powerEngine
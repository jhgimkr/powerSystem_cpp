#pragma once

#include <vector>
#include <string>
#include <iostream>
#include "powerEngine/network/psSystem.hpp"
// 💡 회원님의 실제 조류계산 Solution 구조체가 정의된 경로에 맞게 아래 줄을 수정해 주세요.
#include "powerEngine/solvers/PowerFlow/NewtonRaphson.hpp" 

namespace powerEngine {
namespace Reliability {

    // 개별 상정사고의 해석 결과를 담는 구조체
    struct SeverityResult {
        int caseID;               // 사고 시나리오 번호 (0 = Base Case)
        bool isConverged;         // 조류계산 수렴 여부
        
        // 💡 3가지 지수로 세분화
        double severityIndex;     // 통합 심각도 지수 (TOTAL)
        double voltSeverityIndex; // 전압 심각도 지수 (VOLTAGE)
        double flowSeverityIndex; // 조류 심각도 지수 (FLOW)
        
        int alarmViolations;      // 경고(ALM) 위반 개수
        int secureViolations;     // 심각(SEC) 위반 개수
        std::string errorMessage; // 실패 시 에러 메시지
    };

    // 신뢰도 지수 계산 및 랭킹 관리 클래스
    class psSeverityCalculator {
    public:
        psSeverityCalculator(const Network::SystemData& sysData);
        ~psSeverityCalculator() = default;

        // 💡 함수 이름 변경됨: 전압과 조류를 모두 계산합니다.
        SeverityResult calculateSeverity(int caseID, const Solve::Solution& sol);

        void addResult(const SeverityResult& result);
        void printSeverityRanking() const;
        void clearResults();

    private:
        const Network::SystemData& m_sysData;
        std::vector<SeverityResult> m_results;

        // 전압 한계치의 여유도 (ALM, 보통 5% = 0.05)
        double m_almMargin = 0.05; 

        // 조류 과부하 경보 여유도 (선로 용량의 90% 이상이면 알람)
        double m_flowAlmThreshold = 0.90;
    };

} // namespace Reliability
} // namespace powerEngine
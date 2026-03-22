#pragma once

#include <vector>
#include <string>
#include <map>
#include <memory>
#include "powerEngine/network/psSystem.hpp"
#include "powerEngine/solvers/PowerFlow/psPowerFlow.hpp" 

namespace powerEngine {
namespace Reliability {

    // 상정사고 시나리오 (SVRIND.CTL 대체)
    struct ContingencyEvent {
        int caseID;
        std::string type; // "L"(Line), "G"(Gen), "B"(Bus) 등
        int targetID;     // 장치 고유 번호
        int fromBus;      // 선로 고장 시 사용
        int toBus;        // 선로 고장 시 사용
    };

    // (참고: ContingencyResult 구조체는 SeverityResult와 거의 같으므로 
    // 나중에 통합하셔도 되지만, 현재 cpp 구조에 맞춰 그대로 둡니다.)
    struct ContingencyResult {
        int caseID;
        bool isConverged;
        double severityIndex;
        double voltSeverityIndex; // 💡 새로 추가!
        double flowSeverityIndex; // 💡 새로 추가!
        int alarmViolations;
        int secureViolations;
        std::string errorMessage;
    };

    // 상정사고 해석기 메인 클래스
    class psContingencyAnalyzer {
    public:
        psContingencyAnalyzer(Network::psSystem* pSystem, Solve::psPowerFlow* pSolver);
        ~psContingencyAnalyzer() = default;

        bool loadContingencyList(const std::string& filePath);
        void runAnalysis();
        void printSeverityRanking() const;

    private:
        void backupBaseCase();    
        void restoreBaseCase();   

        bool applyContingency(const ContingencyEvent& event); 
        bool checkSystemConnectivity(); 
        
        ContingencyResult calculateSeverity(int caseID);
        std::string getEventDescription(int caseID) const;

        // 멤버 변수
        Network::psSystem* m_pSystem;
        Solve::psPowerFlow* m_pSolver;

        std::vector<ContingencyEvent> m_events;
        std::vector<ContingencyResult> m_results;
    };

} // namespace Reliability
} // namespace powerEngine
#include <iostream>
#include <iomanip>
#include <algorithm>
#include <queue>
#include "powerEngine/solvers/reliability/psContingencyAnalyzer.hpp" 
#include "powerEngine/solvers/reliability/psSeverityCalculator.hpp" // 💡 계산기 헤더 추가
// #include "../../utils/Logger.hpp"

namespace powerEngine {
namespace Reliability {

    psContingencyAnalyzer::psContingencyAnalyzer(Network::psSystem* pSystem, Solve::psPowerFlow* pSolver)
        : m_pSystem(pSystem), m_pSolver(pSolver) 
    {
    }

    bool psContingencyAnalyzer::loadContingencyList(const std::string& filePath) 
    {
        // 파일 읽기 로직이 들어갈 자리입니다. 임시 데이터 삽입.
        m_events.push_back({1, "L", 0, 4, 5}); 
        m_events.push_back({2, "L", 0, 4, 6});   
        m_events.push_back({3, "L", 0, 5, 7}); 
        m_events.push_back({4, "L", 0, 7, 8}); 
        m_events.push_back({5, "L", 0, 8, 9}); 
        m_events.push_back({6, "L", 0, 9, 6}); 
        return true;
    }

    void psContingencyAnalyzer::runAnalysis() 
    {
        if (!m_pSystem || !m_pSolver) return;

        m_results.clear();

        // 1. Base Case 백업
        backupBaseCase();
        m_pSolver->refreshSolvers();

        // 2. Base Case 조류계산 및 심각도 평가
        Solve::PfOptions options;
        if (m_pSolver->solve(Solve::PfMethod::FAST_DECOUPLED, options, true)) {
            m_results.push_back(calculateSeverity(0)); 
            // 💡 [추가] Base Case 리포트를 출력한다면 이렇게 간판을 답니다!
            /*
            std::cout << "\n=================================================================================\n";
            std::cout << "                   [ BASE CASE (NORMAL) REPORT ]                             \n";
            std::cout << "===================================================================================\n";
            m_pSolver->printReport(Solve::PfMethod::FAST_DECOUPLED);
            */           
        }

        // 3. 상정사고 루프
        for (const auto& event : m_events) 
        {
            restoreBaseCase(); // 항상 롤백부터!

            if (!applyContingency(event)) {
                // 💡 구조체가 확장되었으므로, volt/flow 지수 자리에 0.0을 2개 더 추가합니다.
                m_results.push_back({event.caseID, false, 0.0, 0.0, 0.0, 0, 0, "Invalid Event"});
                continue;
            }

            // 💡 9-bus 같은 작은 계통에서 강제 계산을 위해 Islanding 검사를 임시로 건너뜁니다.
            
            if (!checkSystemConnectivity()) {
                m_results.push_back({event.caseID, false, 0.0, 0.0, 0.0, 0, 0, "Islanding Detected"});
                continue;
            }


            m_pSolver->refreshSolvers();

            // FDLF 재계산
            if (m_pSolver->solve(Solve::PfMethod::FAST_DECOUPLED, options, true)) {
                m_results.push_back(calculateSeverity(event.caseID));
                // 💡 [검증용 기능 추가] 점수가 가장 높았던 CASE 1번의 조류계산 리포트를 출력해 봅니다!
                // 나중에 'PowerFlow_Report.txt'를 열어보시면 선로 과부하 상태를 눈으로 확인할 수 있습니다.
                // 💡 [수정] 조류계산 리포트 위에 어떤 케이스인지 아주 눈에 띄게 간판을 출력합니다.
                std::string desc = getEventDescription(event.caseID);
                std::cout << "\n====================================================================================\n";
                std::cout << "[ CASE " << std::setw(4) << event.caseID << " : " << std::setw(15) << desc << " OUTAGE REPORT ]  \n";
                std::cout << "=====================================================================================\n";
                
        //        m_pSolver->printReport(Solve::PfMethod::FAST_DECOUPLED);
            } else {
                // 💡 발산(Diverged) 시에도 늘어난 변수에 맞춰 9999.0 페널티를 추가 배분합니다.
                m_results.push_back({event.caseID, false, 9999.0, 9999.0, 9999.0, 0, 0, "Diverged"});
            }
        }

        // 모든 시뮬레이션 종료 후 원상 복구
        restoreBaseCase();
        
        // 최종 랭킹 출력
        printSeverityRanking();
    }

    void psContingencyAnalyzer::backupBaseCase() {
        // 깊은 복사 또는 플래그 저장 로직
    }

    void psContingencyAnalyzer::restoreBaseCase() {
        // 💡 주의: psSystem 클래스에 SystemData& getSystemData(); (const 없음) 가 구현되어 있어야 합니다!
        auto& sysData = m_pSystem->getSystemData(); 

        if (sysData.m_pLines) {
            for (auto& line : *(sysData.m_pLines)) {
                line.status = 1;
            }
        }
        
        if (sysData.m_pGenerators) {
            for (auto& gen : *(sysData.m_pGenerators)) {
                gen.status = 1;
            }
        }
        
        if (sysData.m_pTransformers) {
            for (auto& trans : *(sysData.m_pTransformers)) {
                trans.status = 1;
            }
        }
    }

bool psContingencyAnalyzer::applyContingency(const ContingencyEvent& event) {
        auto& sysData = m_pSystem->getSystemData();
        bool isApplied = false; // 하나라도 성공적으로 고장 냈는지 확인하는 플래그
        
        // =======================================================
        // 1. 송전선로 (L) 탈락
        // =======================================================
        if (event.type == "L" && sysData.m_pLines) {
            for (auto& line : *(sysData.m_pLines)) {
                if ((line.from_bus_id == event.fromBus && line.to_bus_id == event.toBus) ||
                    (line.from_bus_id == event.toBus && line.to_bus_id == event.fromBus)) {
                    line.status = 0; 
                    return true;
                }
            }
        }
        
        // =======================================================
        // 2. 변압기 (T) 탈락
        // =======================================================
        else if (event.type == "T" && sysData.m_pTransformers) {
            for (auto& trans : *(sysData.m_pTransformers)) {
                if ((trans.from_bus_id == event.fromBus && trans.to_bus_id == event.toBus) ||
                    (trans.from_bus_id == event.toBus && trans.to_bus_id == event.fromBus)) {
                    trans.status = 0; 
                    return true;
                }
            }
        }
        
        // =======================================================
        // 3. 발전기 (G) 탈락
        // =======================================================
        // targetID를 발전기가 연결된 실제 모선 번호(bus_id)라고 가정합니다.
        else if (event.type == "G" && sysData.m_pGenerators) {
            for (auto& gen : *(sysData.m_pGenerators)) {
                // (주의: 구조체 변수명이 gen.bus_id 가 맞는지 확인해 주세요!)
                if (gen.bus_id == event.targetID) {
                    gen.status = 0;
                    return true; 
                    // 동일 모선에 발전기가 여러 대라면 return true 대신 isApplied = true; break; 처리 필요
                }
            }
        }
        
        // =======================================================
        // 4. 모선 (B) 탈락 (치명적 고장)
        // =======================================================
        // targetID에 해당하는 모선 번호가 죽으면 연결된 모든 걸 끕니다.
        else if (event.type == "B") {
            int faultBus = event.targetID;
            
            // 4-1. 해당 모선에 연결된 선로 끊기
            if (sysData.m_pLines) {
                for (auto& line : *(sysData.m_pLines)) {
                    if (line.from_bus_id == faultBus || line.to_bus_id == faultBus) {
                        line.status = 0;
                        isApplied = true;
                    }
                }
            }
            
            // 4-2. 해당 모선에 연결된 변압기 끊기
            if (sysData.m_pTransformers) {
                for (auto& trans : *(sysData.m_pTransformers)) {
                    if (trans.from_bus_id == faultBus || trans.to_bus_id == faultBus) {
                        trans.status = 0;
                        isApplied = true;
                    }
                }
            }
            
            // 4-3. 해당 모선에 붙어있는 발전기 끄기
            if (sysData.m_pGenerators) {
                for (auto& gen : *(sysData.m_pGenerators)) {
                    if (gen.bus_id == faultBus) {
                        gen.status = 0;
                        isApplied = true;
                    }
                }
            }
            
            // (필요하다면 Shunt나 Load를 끄는 로직을 여기에 추가할 수도 있습니다)

            // 하나라도 설비를 끊었다면 사고 발생 성공으로 간주
            if (isApplied) return true;
        }

        // 일치하는 장치를 아예 찾지 못했을 경우
        return false; 
    }
    
    bool psContingencyAnalyzer::checkSystemConnectivity() {
        auto& sysData = m_pSystem->getSystemData();
        int numBuses = sysData.numBuses;
        std::vector<bool> visited(numBuses, false);
        std::vector<std::vector<int>> adj(numBuses);

        if (sysData.m_pLines) {
            for (const auto& line : *(sysData.m_pLines)) {
                if (line.status == 1) { 
                    adj[line.from_bus_idx].push_back(line.to_bus_idx);
                    adj[line.to_bus_idx].push_back(line.from_bus_idx);
                }
            }
        }

        if (sysData.m_pTransformers) {
            for (const auto& trans : *(sysData.m_pTransformers)) {
                if (trans.status == 1) { 
                    // 변압기 양단 모선 연결 (2권선 기준)
                    adj[trans.from_bus_idx].push_back(trans.to_bus_idx);
                    adj[trans.to_bus_idx].push_back(trans.from_bus_idx);
                    
                    // (만약 3권선 변압기(Three-Winding)를 지원하고, 
                    // 3번째 모선인 k_bus_idx 변수가 구조체에 있다면 아래처럼 추가할 수도 있습니다)
                    // if (trans.isThreeWinding()) {
                    //     adj[trans.from_bus_idx].push_back(trans.k_bus_idx);
                    //     adj[trans.k_bus_idx].push_back(trans.from_bus_idx);
                    // }
                }
            }
        }

        std::queue<int> q;
        q.push(0); 
        visited[0] = true;
        int connectedCount = 1;

        while (!q.empty()) {
            int curr = q.front();
            q.pop();
            for (int neighbor : adj[curr]) {
                if (!visited[neighbor]) {
                    visited[neighbor] = true;
                    q.push(neighbor);
                    connectedCount++;
                }
            }
        }
        return (connectedCount == numBuses);
    }

    // 💡 별도로 만드신 psSeverityCalculator 클래스를 여기서 활용합니다!
    ContingencyResult psContingencyAnalyzer::calculateSeverity(int caseID) {
        psSeverityCalculator calc(m_pSystem->getSystemData());
        const auto& currentSolution = m_pSolver->getSolution(Solve::PfMethod::FAST_DECOUPLED);
        SeverityResult calcRes = calc.calculateSeverity(caseID, currentSolution); // 💡 함수명 수정 반영
     
        ContingencyResult res;
        res.caseID = calcRes.caseID;
        res.isConverged = calcRes.isConverged;
        res.severityIndex = calcRes.severityIndex;
        res.voltSeverityIndex = calcRes.voltSeverityIndex; // 💡 데이터 옮겨담기 추가!
        res.flowSeverityIndex = calcRes.flowSeverityIndex; // 💡 데이터 옮겨담기 추가!
        res.alarmViolations = calcRes.alarmViolations;
        res.secureViolations = calcRes.secureViolations;
        res.errorMessage = calcRes.errorMessage;
        
        return res;
    }

    // =======================================================
    // 💡 고장 정보(Event Info) 문자열 변환 헬퍼 함수
    // =======================================================
    std::string psContingencyAnalyzer::getEventDescription(int caseID) const {
        if (caseID == 0) return "NORMAL"; // 0번은 평상시(BASE)
        
        for (const auto& ev : m_events) {
            if (ev.caseID == caseID) {
                if (ev.type == "L") return "L " + std::to_string(ev.fromBus) + "-" + std::to_string(ev.toBus);
                if (ev.type == "T") return "T " + std::to_string(ev.fromBus) + "-" + std::to_string(ev.toBus);
                if (ev.type == "G") return "G " + std::to_string(ev.targetID);
                if (ev.type == "B") return "B " + std::to_string(ev.targetID);
            }
        }
        return "UNKNOWN";
    }

    void psContingencyAnalyzer::printSeverityRanking() const {
        auto sortedResults = m_results;
        
        std::sort(sortedResults.begin(), sortedResults.end(), 
            [](const ContingencyResult& a, const ContingencyResult& b) {
                return a.severityIndex > b.severityIndex; 
            });

        // 💡 [추가됨] caseID를 입력받아 m_events 목록에서 사고 내용을 찾아 문자열로 만들어주는 헬퍼 함수
        auto getEventDesc = [&](int id) -> std::string {
            if (id == 0) return "NORMAL"; // 0번은 평상시(BASE)
            
            for (const auto& ev : m_events) {
                if (ev.caseID == id) {
                    if (ev.type == "L") return "L " + std::to_string(ev.fromBus) + "-" + std::to_string(ev.toBus);
                    if (ev.type == "T") return "T " + std::to_string(ev.fromBus) + "-" + std::to_string(ev.toBus);
                    if (ev.type == "G") return "G " + std::to_string(ev.targetID);
                    if (ev.type == "B") return "B " + std::to_string(ev.targetID);
                }
            }
            return "-"; // 매칭되는 정보를 못 찾았을 경우
        };

        // 💡 표의 너비를 늘리고 "EVENT INFO" 열을 추가했습니다!
        std::cout << "\n==================================================================================================\n";
        std::cout << "                               psContingencyAnalyzer : SEVERITY RANKING REPORT                    \n";
        std::cout << "==================================================================================================\n";
        std::cout << " RANK | CASE ID | EVENT INFO | TOTAL IDX | VOLT IDX | FLOW IDX | ALM VIO | SEC VIO | STATUS       \n";
        std::cout << "--------------------------------------------------------------------------------------------------\n";

        int rank = 1;
        for (const auto& res : sortedResults) {
            std::string caseStr = (res.caseID == 0) ? "BASE" : std::to_string(res.caseID);
            
            // 💡 헬퍼 함수를 호출해서 고장 정보를 가져옵니다.
            std::string eventDesc = getEventDesc(res.caseID); 

            std::cout << " " << std::setw(4) << rank++ << " | "
                      << std::setw(7) << caseStr << " | "
                      << std::setw(10) << eventDesc << " | "  // 💡 고장 정보 출력 (10칸 고정)
                      << std::fixed << std::setprecision(5) << std::setw(9) << res.severityIndex << " | "
                      << std::fixed << std::setprecision(5) << std::setw(8) << res.voltSeverityIndex << " | "
                      << std::fixed << std::setprecision(5) << std::setw(8) << res.flowSeverityIndex << " | "
                      << std::setw(7) << res.alarmViolations << " | "
                      << std::setw(7) << res.secureViolations << " | "
                      << " " << res.errorMessage << "\n";
        }
        std::cout << "==================================================================================================\n";
    }
} // namespace Reliability
} // namespace powerEngine
#include "powerEngine/solvers/reliability/psMonteCarloSimulator.hpp"
#include "powerEngine/utils/Logger.hpp"
#include <iostream>
#include <iomanip>

namespace powerEngine {
namespace Reliability {

    psMonteCarloSimulator::psMonteCarloSimulator(std::shared_ptr<Network::psSystem> system, std::shared_ptr<Solve::psPowerFlow> solver)
        : m_pSystem(system), m_pSolver(solver), m_rng(std::random_device{}()), m_dist(0.0, 1.0) 
    {
    }

    // =======================================================
    // 💡 1. Base Case 백업 (현재 계통 상태 기억)
    // =======================================================
    void psMonteCarloSimulator::backupBaseCase() {
        auto& sysData = m_pSystem->getSystemData();
        
        m_baseLineStatus.clear();
        if (sysData.m_pLines) {
            for (const auto& line : *(sysData.m_pLines)) {
                m_baseLineStatus.push_back(line.status);
            }
            LOG_DEBUG("Backup completed: %d lines stored.", m_baseLineStatus.size()); // 💡 로그 추가
        }
        
        m_baseTransStatus.clear();
        if (sysData.m_pTransformers) {
            for (const auto& trans : *(sysData.m_pTransformers)) {
                m_baseTransStatus.push_back(trans.status);
            }
            LOG_DEBUG("Backup completed: %d tramsformers stored.", m_baseTransStatus.size()); // 💡 로그 추가            

        }
        
        m_baseGenStatus.clear();
        if (sysData.m_pGenerators) {
            for (const auto& gen : *(sysData.m_pGenerators)) {
                m_baseGenStatus.push_back(gen.status);
            }
            LOG_DEBUG("Backup completed: %d generators stored.", m_baseGenStatus.size()); // 💡 로그 추
                                
        }
    }

    // =======================================================
    // 💡 2. Base Case 복구 (기억한 상태로 되돌리기)
    // =======================================================
    void psMonteCarloSimulator::restoreBaseCase() {
        auto& sysData = m_pSystem->getSystemData(); 
        
        if (sysData.m_pLines && m_baseLineStatus.size() == sysData.m_pLines->size()) {
            for (size_t i = 0; i < sysData.m_pLines->size(); ++i) {
                // (*sysData.m_pLines)[i].status = m_baseLineStatus[i];
                auto& line = (*sysData.m_pLines)[i];
                int backupStatus = m_baseLineStatus[i];

                // 💡 현재 상태가 백업과 다르면 복구를 시도하고 로그를 남깁니다.
                if (line.status != backupStatus) {
                     LOG_DEBUG("Line %d-%d: Status changed %d -> %d (Restored)", 
                               line.from_bus_id, line.to_bus_id, line.status, backupStatus);
                    line.status = backupStatus;
                }
            }
        }
        
        if (sysData.m_pTransformers && m_baseTransStatus.size() == sysData.m_pTransformers->size()) {
            for (size_t i = 0; i < sysData.m_pTransformers->size(); ++i) {
                //(*sysData.m_pTransformers)[i].status = m_baseTransStatus[i];
                auto& trans = (*sysData.m_pTransformers)[i];
                int backupStatus = m_baseTransStatus[i];

                if (trans.status != backupStatus) {
                    LOG_DEBUG("TR %d-%d: Status changed %d -> %d (Restored)", 
                                trans.from_bus_id, trans.to_bus_id, trans.status, backupStatus);
                    trans.status = backupStatus;
                }
            }
        }
        
        if (sysData.m_pGenerators && m_baseGenStatus.size() == sysData.m_pGenerators->size()) {
            for (size_t i = 0; i < sysData.m_pGenerators->size(); ++i) {
                //(*sysData.m_pGenerators)[i].status = m_baseGenStatus[i];
                auto& gen = (*sysData.m_pGenerators)[i];
                int backupStatus = m_baseGenStatus[i];

                if (gen.status != backupStatus) {
                     LOG_DEBUG("Generator at Bus %d: Status changed %d -> %d (Restored)", 
                               gen.bus_id, gen.status, backupStatus);
                    gen.status = backupStatus;
                }
            }
        }
    }

    // =======================================================
    // 💡 3. 계통 연결성 검사 (BFS 기반 슬랙 모선 연결 확인)
    // =======================================================
    bool psMonteCarloSimulator::checkSystemConnectivity() {
        auto& sysData = m_pSystem->getSystemData();
        int numBuses = sysData.numBuses;
        int slackIdx = sysData.slackBusIdx;
        
        LOG_DEBUG("Checking Connectivity... Slack Index: %d", slackIdx);

        if (slackIdx < 0 || slackIdx >= numBuses) return false;

        std::vector<bool> visited(numBuses, false);
        std::vector<int> queue;
        
        queue.push_back(slackIdx);
        visited[slackIdx] = true;

        int head = 0;
        while (head < queue.size()) {
            int curr = queue[head++];
            
            // 선로를 통한 연결 확인
            if (sysData.m_pLines) {
                for (const auto& line : *(sysData.m_pLines)) {
                    if (line.status == 0) continue;
                    int next = -1;
                    if (line.from_bus_idx == curr) next = line.to_bus_idx;
                    else if (line.to_bus_idx == curr) next = line.from_bus_idx;
                    
                    if (next != -1 && !visited[next]) {
                        visited[next] = true;
                        queue.push_back(next);
                    }
                }
            }

            // 변압기를 통한 연결 확인
            if (sysData.m_pTransformers) {
                for (const auto& trans : *(sysData.m_pTransformers)) {
                    if (trans.status == 0) continue;
                    int next = -1;
                    if (trans.from_bus_idx == curr) next = trans.to_bus_idx;
                    else if (trans.to_bus_idx == curr) next = trans.from_bus_idx;
                    
                    if (next != -1 && !visited[next]) {
                        visited[next] = true;
                        queue.push_back(next);
                    }
                }
            }
        }

        // 💡 모든 살아있는 모선(Type != 4)이 슬랙과 연결되어 있는지 확인
        if (sysData.m_pBuses) {
            for (int i = 0; i < numBuses; ++i) {
                if ((*sysData.m_pBuses)[i].type != Entity::BusType::ISOLATED && !visited[i]) {
                    return false; // 하나라도 끊어졌다면 고립(Islanding) 발생
                }
            }
        }

        return true;
    }
    // =======================================================
    // 💡 1. 몬테카를로 메인 루프
    // =======================================================
    MCSResult psMonteCarloSimulator::runSimulation(int numIterations) 
    {
        LOG_INFO("Starting Monte Carlo Simulation with %d iterations...", numIterations);

        m_result = {numIterations, 0, 0, 0.0};
        
        if (!m_pSystem || !m_pSolver) return m_result;

        backupBaseCase();
        Solve::PfOptions options;
        psSeverityCalculator severityCalc(m_pSystem->getSystemData());

        for (int i = 0; i < numIterations; ++i) 
        {
            restoreBaseCase(); // 항상 멀쩡한 상태에서 시작

            // 1. 주사위를 굴려 부품들의 고장 상태를 결정!
            sampleSystemState();

            // 2. 고립 계통 체크 (섬이 생겼다면 시스템 붕괴로 간주)
            if (!checkSystemConnectivity()) {
                m_result.failedStates++;
                continue;
            }

            // 3. 솔버 새로고침 (변경된 Y-bus 적용)
            m_pSolver->refreshSolvers();

            // 4. 조류계산 수행
            if (m_pSolver->solve(Solve::PfMethod::FAST_DECOUPLED, options, false)) {
                // 성공했지만 과부하나 전압 붕괴가 있는지 평가
                const auto& sol = m_pSolver->getSolution(Solve::PfMethod::FAST_DECOUPLED);
                SeverityResult sevRes = severityCalc.calculateSeverity(-1, sol);
                
                // 심각도(SEC VIO) 위반이 하나라도 있다면 위험 상태로 간주
                if (sevRes.secureViolations > 0) {
                    m_result.overloadStates++;
                }
            } else {
                // 수렴 실패(전압 붕괴)
                m_result.failedStates++;
            }

            // (선택) 진행률 10% 단위로 출력
            if ((i + 1) % (numIterations / 10) == 0) {
                LOG_INFO("MCS Progress: %d / %d completed...", i + 1, numIterations);
            }
        }

        // 최종 원상 복구
        restoreBaseCase();
        m_pSolver->refreshSolvers();

        // LOLP 계산 (실패 횟수 + 심각한 과부하 횟수) / 총 횟수
        m_result.LOLP = static_cast<double>(m_result.failedStates + m_result.overloadStates) / numIterations;
        
        LOG_INFO("Monte Carlo Simulation Completed.");
        return m_result;
    }

    // =======================================================
    // 💡 2. 상태 샘플링 (주사위 굴리기)
    // =======================================================
    void psMonteCarloSimulator::sampleSystemState() 
    {
        auto& sysData = m_pSystem->getSystemData();

        // 임시 테스트용 고장 확률 (FOR: Forced Outage Rate)
        // 향후 Line, Gen 구조체 안에 double FOR; 변수를 만드시는 것을 추천합니다!
        const double LINE_FOR = 0.01; // 선로 고장 확률 1%
        const double GEN_FOR = 0.02;  // 발전기 고장 확률 2%

        if (sysData.m_pLines) {
            for (auto& line : *(sysData.m_pLines)) {
                double randVal = m_dist(m_rng); // 0.0 ~ 1.0 난수 뽑기
                if (randVal < LINE_FOR) {
                    line.status = 0; // 운 나쁘게 당첨되면 선로 탈락!
                }
            }
        }

        if (sysData.m_pGenerators) {
            for (auto& gen : *(sysData.m_pGenerators)) {
                double randVal = m_dist(m_rng);
                if (randVal < GEN_FOR) {
                    gen.status = 0; // 발전기 정지
                }
            }
        }
    }

    // =======================================================
    // 💡 3. 리포트 출력
    // =======================================================
    void psMonteCarloSimulator::printReport() const 
    {
        std::cout << "\n=================================================================\n";
        std::cout << "           MONTE CARLO RELIABILITY SIMULATION REPORT             \n";
        std::cout << "=================================================================\n";
        std::cout << " Total Iterations (Samples) : " << m_result.totalIterations << "\n";
        std::cout << " System Diverged/Islanded   : " << m_result.failedStates << " times\n";
        std::cout << " Severe Overload/Volt Viola : " << m_result.overloadStates << " times\n";
        std::cout << "-----------------------------------------------------------------\n";
        std::cout << " LOLP (Loss of Load Prob)   : " << std::fixed << std::setprecision(5) << m_result.LOLP << " (" << m_result.LOLP * 100.0 << "%)\n";
        std::cout << "=================================================================\n";
    }

    // (backupBaseCase, restoreBaseCase, checkSystemConnectivity 함수는 
    // ContingencyAnalyzer에 작성하셨던 코드와 100% 동일하게 복사해 오시면 됩니다!)

} // namespace Reliability
} // namespace powerEngine
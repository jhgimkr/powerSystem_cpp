#include <cmath>
#include <iostream>
#include "powerEngine/solvers/PowerFlow/DCPowerFlow.hpp"

namespace powerEngine {
namespace Solve {

    DCPowerFlow::DCPowerFlow(const Network::SystemData& system)
        : m_sysData(system)
    {
        int n = m_sysData.numBuses;
        m_solution.V.resize(n, 1.0);     // DC는 모든 전압을 1.0으로 고정!
        m_solution.theta.resize(n, 0.0);
        m_solution.P_calc.resize(n, 0.0);
        m_solution.Q_calc.resize(n, 0.0);
        m_solution.mismatchP.resize(n, 0.0);
        m_solution.mismatchQ.resize(n, 0.0);

        m_P_sch.resize(n, 0.0);
        m_busType.resize(n, Entity::BusType::PQ);
        m_Bdiag.resize(n, 0.0);
        m_Boff.resize(n);
    }

    void DCPowerFlow::setBPASparseSolver() {
        std::vector<std::pair<int, int>> connections;
        if (m_sysData.m_pLines) {
            for (const auto& line : *(m_sysData.m_pLines)) {
                connections.push_back({line.from_bus_idx, line.to_bus_idx});
            }
        }
        if (m_sysData.m_pTransformers) {
            for (const auto& trans : *(m_sysData.m_pTransformers)) {
                connections.push_back({trans.from_bus_idx, trans.to_bus_idx});
                // 3권선은 생략 (간략화)
            }
        }
        m_solver.analyzePattern(m_sysData.numBuses, connections);
    }

    bool DCPowerFlow::initialize() {
        int n = m_sysData.numBuses;
        std::fill(m_P_sch.begin(), m_P_sch.end(), 0.0);

        if (m_sysData.m_pBuses) {
            for (int i = 0; i < n; ++i) {
                m_busType[i] = (*m_sysData.m_pBuses)[i].type; 
                m_solution.V[i] = 1.0;   // 💡 DC 전압은 무조건 1.0
                m_solution.theta[i] = 0.0;
            }
        }
        if (m_sysData.m_pGenerators) {            
            for (const auto& gen : *(m_sysData.m_pGenerators)) {
                if (gen.status == 1 && gen.bus_idx >= 0) 
                    m_P_sch[gen.bus_idx] += gen.p_gen / m_sysData.baseMVA; 
            }
        }
        if (m_sysData.m_pLoads) {
            for (const auto& load : *(m_sysData.m_pLoads)) {
                if (load.status == 1 && load.bus_idx >= 0) 
                    m_P_sch[load.bus_idx] -= load.pl / m_sysData.baseMVA;
            }
        }
        return true;
    }

    void DCPowerFlow::buildBDCMatrix() {
        int n = m_sysData.numBuses;
        std::fill(m_Bdiag.begin(), m_Bdiag.end(), 0.0);
        for(auto& map : m_Boff) map.clear();

        // 1. 송전선로 리액턴스(X) 반영
        if (m_sysData.m_pLines) {
            for (const auto& line : *(m_sysData.m_pLines)) {
                if (line.status == 0) continue; 
                double x = line.x;
                if (std::abs(x) < 1e-6) x = 1e-6; // 0 나누기 방지
                
                double b_ij = 1.0 / x; // 저항(R) 무시
                
                int i = line.from_bus_idx;
                int j = line.to_bus_idx;
                
                m_Boff[i][j] -= b_ij;
                m_Boff[j][i] -= b_ij;
                m_Bdiag[i] += b_ij;
                m_Bdiag[j] += b_ij;
            }
        }

        // 2. 변압기 리액턴스(X) 반영 (탭 비 무시)
        if (m_sysData.m_pTransformers) {
            for (const auto& trans : *(m_sysData.m_pTransformers)) {
                if (trans.status == 0 || trans.isThreeWinding()) continue; 
                double x = trans.x12;
                if (std::abs(x) < 1e-6) x = 1e-6;
                
                double b_ij = 1.0 / x;
                int i = trans.from_bus_idx;
                int j = trans.to_bus_idx;
                
                m_Boff[i][j] -= b_ij;
                m_Boff[j][i] -= b_ij;
                m_Bdiag[i] += b_ij;
                m_Bdiag[j] += b_ij;
            }
        }

        // 3. 2x2 솔버 구조에 맞게 어댑팅 (Adapting)
        m_solver.resetMatrix();
        for (int i = 0; i < n; ++i) {
            Math::Matrix22 B_ii;
            B_ii.setZero();
            B_ii(0, 0) = m_Bdiag[i]; 
            B_ii(1, 1) = 1.0; // 💡 Q-V 연산용 더미(Dummy) 데이터 삽입

            // Slack/Isolated 모선은 방정식에서 제외
            if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) {
                B_ii(0,0) = 1.0; 
            }
            m_solver.setDiagonalElement(i, B_ii);

            for (const auto& neighbor : m_Boff[i]) {
                Math::Matrix22 B_ij;
                B_ij.setZero();
                B_ij(0, 0) = neighbor.second;

                if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) B_ij.setZero();
                m_solver.setMatrixElement(i, neighbor.first, B_ij);
            }
        }
        LOG_INFO("[DC PowerFlow] B_dc Matrix Built Successfully.");
    }

    bool DCPowerFlow::solve() {
        LOG_INFO("--- Starting DC Power Flow ---");

        initialize();
        setBPASparseSolver();
        buildBDCMatrix();

        if (!m_solver.factorize()) {
            LOG_ERROR("Factorization of B_dc Matrix failed!");
            return false;
        }

        // 💡 DC는 1차 선형 방정식이므로 Iteration(반복) 루프가 아예 없습니다!
        for (int i = 0; i < m_sysData.numBuses; ++i) {
            if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) {
                m_solution.mismatchP[i] = 0.0;
            } else {
                m_solution.mismatchP[i] = m_P_sch[i]; // 주입 전력을 오차 배열에 세팅
            }
            m_solution.mismatchQ[i] = 0.0; // Q는 계산 안 함
        }

        // 단 한 번의 전진/후진 대입으로 위상각(Theta)을 바로 구합니다!
        m_solver.solve(m_solution.mismatchP, m_solution.mismatchQ);

        // 결과 매핑
        for (int i = 0; i < m_sysData.numBuses; ++i) {
            m_solution.theta[i] = m_solution.mismatchP[i];
            
            // 리포트용 P_calc 역산 (P_calc = B_dc * theta)
            double p_calc = m_solution.theta[i] * m_Bdiag[i];
            for (const auto& neighbor : m_Boff[i]) {
                p_calc += neighbor.second * m_solution.theta[neighbor.first];
            }
            m_solution.P_calc[i] = p_calc;
        }

        std::cout << "Converged successfully in 1 iteration (Direct Solution)!\n";
        return true;
    }

} // namespace Solve
} // namespace powerEngine
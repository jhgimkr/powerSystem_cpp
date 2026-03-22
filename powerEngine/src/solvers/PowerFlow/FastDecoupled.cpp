#include <cmath>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <iomanip> 
#include "powerEngine/solvers/PowerFlow/FastDecoupled.hpp"

namespace powerEngine {
namespace Solve {

    FastDecoupled::FastDecoupled(const Network::SystemData& system)
        : m_sysData(system)
    {
        int n = m_sysData.numBuses;
        m_solution.V.resize(n, 1.0);
        m_solution.theta.resize(n, 0.0);
        m_solution.P_calc.resize(n, 0.0);
        m_solution.Q_calc.resize(n, 0.0);
        m_solution.mismatchP.resize(n, 0.0);
        m_solution.mismatchQ.resize(n, 0.0);

        m_P_sch.resize(n, 0.0);
        m_Q_sch.resize(n, 0.0);
        m_busType.resize(n, Entity::BusType::PQ);
    }

    void FastDecoupled::setBPASparseSolver() {
        std::vector<std::pair<int, int>> connections;
        if (m_sysData.m_pLines && m_sysData.m_pTransformers) {
            connections.reserve(m_sysData.numLines + (m_sysData.numTrs * 3));
        }
        if (m_sysData.m_pLines) {
            for (const auto& line : *(m_sysData.m_pLines)) {
                connections.push_back({line.from_bus_idx, line.to_bus_idx});
            }
        }
        if (m_sysData.m_pTransformers) {
            for (const auto& trans : *(m_sysData.m_pTransformers)) {
                connections.push_back({trans.from_bus_idx, trans.to_bus_idx});
                if (trans.ter_bus_idx >= 0) { 
                    connections.push_back({trans.to_bus_idx, trans.ter_bus_idx});
                    connections.push_back({trans.ter_bus_idx, trans.from_bus_idx});
                }
            }
        }
        m_solver.analyzePattern(m_sysData.numBuses, connections);
    }

    // 💡 NR과 100% 동일한 초기화 및 Y-Bus 생성 (코드 길이상 핵심만 남기고 축약했습니다. NR의 코드를 그대로 복붙하셔도 됩니다!)
    bool FastDecoupled::initialize() {
        std::string filePath = "powersystem.out";
        std::ofstream file(filePath);

        // 파일 생성/열기 실패 시 에러 처리
        if (!file.is_open()) {
            LOG_ERROR(" Cannot create or open file for writing: %s", filePath);
            return false;
        }
        // 1. Bus 데이터에서 직접 모선 타입과 초기 전압 상태를 가져옵니다.
        if (m_sysData.m_pBuses) {
            file << "===================== Bus Data =====================" << "\n";
            for (int i = 0; i < m_sysData.numBuses; ++i) {
                const auto& bus = (*m_sysData.m_pBuses)[i]; 
                
                m_solution.V[i] = bus.v_mag;     
                m_solution.theta[i] = bus.v_ang * (PI / 180.0); 
                
                m_P_sch[i] = 0.0;
                m_Q_sch[i] = 0.0;
                
                // PSS/E 기준: 1=PQ(부하), 2=PV(발전), 3=Slack(기준), 4=Isolated(분리)
                m_busType[i] = bus.type; 

                bus.print(file);
            }
        }

        // 2. 발전기 데이터 반영 (P_sch 합산)
        if (m_sysData.m_pGenerators) {            
            file << "===================== Generator Data =====================" << "\n";
            for (const auto& gen : *(m_sysData.m_pGenerators)) {
                if (gen.status == 0) continue; 
                
                int bus = gen.bus_idx;
                if (bus < 0) continue;
                
                m_P_sch[bus] += gen.p_gen / m_sysData.baseMVA; 
                m_solution.V[bus] = gen.v_set; 

                gen.print(file);
            }
        }

        // 3. 부하 데이터 반영 (정전력(Constant Power) 성분만 P_sch, Q_sch 차감)
        if (m_sysData.m_pLoads) {
            file << "===================== Load Data =====================" << "\n";
            for (const auto& load : *(m_sysData.m_pLoads)) {
                if (load.status == 0) continue; 
                
                int bus = load.bus_idx;
                if (bus < 0) continue;
                
                m_P_sch[bus] -= load.pl / m_sysData.baseMVA;
                m_Q_sch[bus] -= load.ql / m_sysData.baseMVA;

                load.print(file);
            }
        }

        if(m_sysData.m_pLines) 
        {
            file << "===================== Transmission Line Data =====================" << "\n";
            for (const auto& line : *(m_sysData.m_pLines)) {
                line.print(file);
            }
        }

        if(m_sysData.m_pTransformers) 
        {
            file << "===================== Transformer Data =====================" << "\n";
                        
            for (const auto& tr : *(m_sysData.m_pTransformers)) {
                tr.print(file);
            }
        }    

        if(m_sysData.m_pSwitchShunts) 
        {
            file << "===================== Switch Shunt Data =====================" << "\n";
                        
            for (const auto& ssh : *(m_sysData.m_pSwitchShunts)) {
                ssh.print(file);
            }
        }

        LOG_INFO("[Solver] Initialized Bus Types and Voltages from System Data");

        return true;
    }

    void FastDecoupled::buildYBus() 
    {
        if(!m_sysData.m_pBuses)
        {
            LOG_ERROR("조류 계산 실패: 버스(Buses) 데이터가 로드되지 않았습니다!");
            return;
        }
        int n = m_sysData.numBuses;
        m_Ydiag.clear(); m_Ydiag.resize(n);
        m_Yoff.clear();  m_Yoff.resize(n);

        // 1. 송전선로 처리
        if (m_sysData.m_pLines) {
            for (const auto& line : *(m_sysData.m_pLines)) {
                if (line.status == 0) continue; 
                int i = line.from_bus_idx;
                int j = line.to_bus_idx;
                double r2x2 = line.r * line.r + line.x * line.x;
                double g = line.r / r2x2;
                double b = -line.x / r2x2;
                double b_shunt_i = line.bi; 
                double b_shunt_j = line.bj;
                
                m_Yoff[i][j].G -= g;  m_Yoff[i][j].B -= b;
                m_Yoff[j][i].G -= g;  m_Yoff[j][i].B -= b;
                m_Ydiag[i].G += g;  m_Ydiag[i].B += (b + b_shunt_i);
                m_Ydiag[j].G += g;  m_Ydiag[j].B += (b + b_shunt_j);
            }
        }

        // 2. 변압기 처리 (복소 탭 비 고려)
        if (m_sysData.m_pTransformers) {
            const double PI = 3.14159265358979323846;
            for (const auto& trans : *(m_sysData.m_pTransformers)) {
                if (trans.status == 0) continue; 
                auto addTransBranch = [&](int i, int j, std::complex<double> z, double tap, double ang_deg, double mag_g, double mag_b) 
                {
                    if (std::abs(z) < 1e-8) return; 
                    std::complex<double> y = 1.0 / z;
                    double ang_rad = ang_deg * (PI / 180.0);
                    std::complex<double> a_c = std::polar(tap, ang_rad); 
                    double a_square = tap * tap;
                    m_Ydiag[i].G += (y.real() / a_square) + mag_g;
                    m_Ydiag[i].B += (y.imag() / a_square) + mag_b;
                    m_Ydiag[j].G += y.real();
                    m_Ydiag[j].B += y.imag();
                    std::complex<double> y_ij = -y / std::conj(a_c);
                    m_Yoff[i][j].G += y_ij.real();
                    m_Yoff[i][j].B += y_ij.imag();
                    std::complex<double> y_ji = -y / a_c;
                    m_Yoff[j][i].G += y_ji.real();
                    m_Yoff[j][i].B += y_ji.imag();
                };

                if (!trans.isThreeWinding()) {
                    int from = trans.from_bus_idx;
                    int to = trans.to_bus_idx;
                    double tap = trans.windings[0].windv / trans.windings[1].windv;
                    double ang = trans.windings[0].ang - trans.windings[1].ang;
                    double mag_g_from = (trans.nmetr == 1) ? trans.mag1 : 0.0;
                    double mag_b_from = (trans.nmetr == 1) ? trans.mag2 : 0.0;
                    if (trans.nmetr == 2) {
                        m_Ydiag[to].G += trans.mag1;
                        m_Ydiag[to].B += trans.mag2;
                    }
                    // 💡 핵심 수정: z1_star 대신 r12와 x12로 복소수 임피던스(Z)를 만듭니다!
                    std::complex<double> z12(trans.r12, trans.x12); 
                    addTransBranch(from, to, z12, tap, ang, mag_g_from, mag_b_from);
                } else {
                    int star = trans.star_bus_idx;
                    int bus1 = trans.from_bus_idx;
                    int bus2 = trans.to_bus_idx;
                    int bus3 = trans.ter_bus_idx;
                    m_Ydiag[star].G += trans.mag1;
                    m_Ydiag[star].B += trans.mag2;
                    addTransBranch(bus1, star, trans.z1_star, trans.windings[0].windv, trans.windings[0].ang, 0.0, 0.0);
                    addTransBranch(bus2, star, trans.z2_star, trans.windings[1].windv, trans.windings[1].ang, 0.0, 0.0);
                    addTransBranch(bus3, star, trans.z3_star, trans.windings[2].windv, trans.windings[2].ang, 0.0, 0.0);
                }
            }
        }

        // 3. 션트 처리
        if (m_sysData.m_pSwitchShunts) {
            for (const auto& shunt : *(m_sysData.m_pSwitchShunts)) {
                int i = shunt.bus_idx;
                if (i < 0) continue; 
                double b_pu = shunt.binit / m_sysData.baseMVA;
                m_Ydiag[i].B += b_pu;
            }
        }

        // 4. 부하(Load)의 정어드미턴스(YP, YQ) 성분 반영
        if (m_sysData.m_pLoads) {
            for (const auto& load : *(m_sysData.m_pLoads)) {
                if (load.status == 0) continue; 
                
                int i = load.bus_idx;
                if (i < 0) continue;

                // YP(MW at V=1) -> G, YQ(MVar at V=1) -> -B 
                double g_pu = load.yp / m_sysData.baseMVA;
                double b_pu = -load.yq / m_sysData.baseMVA;

                m_Ydiag[i].G += g_pu;
                m_Ydiag[i].B += b_pu;
            }
        }

        LOG_INFO("Y-Bus Matrix Built Successfully.");

        // ====================================================================
        // 💡 5. Y-Bus 행렬 파일 출력 추가
        // ====================================================================
        std::ofstream yFile("Ybus_Matrix.txt");
        if (yFile.is_open()) {
            yFile << "========================================================\n";
            yFile << "                     Y-Bus Matrix                       \n";
            yFile << "========================================================\n";
            
            for (int i = 0; i < n; ++i) {
                // 대각 원소 출력
                if (std::abs(m_Ydiag[i].G) > 1e-6 || std::abs(m_Ydiag[i].B) > 1e-6) {
                    yFile << "Y[" << std::setw(3) << i << "][" << std::setw(3) << i << "] = "
                          << std::fixed << std::setprecision(6) << std::setw(12) << m_Ydiag[i].G 
                          << " + j( " << std::setw(12) << m_Ydiag[i].B << " )\n";
                }
                
                // 비대각 원소 출력
                for (const auto& neighbor : m_Yoff[i]) {
                    int j = neighbor.first;
                    double g = neighbor.second.G;
                    double b = neighbor.second.B;
                    
                    if (std::abs(g) > 1e-6 || std::abs(b) > 1e-6) {
                        yFile << "Y[" << std::setw(3) << i << "][" << std::setw(3) << j << "] = "
                              << std::fixed << std::setprecision(6) << std::setw(12) << g 
                              << " + j( " << std::setw(12) << b << " )\n";
                    }
                }
            }
            yFile.close();
            LOG_INFO(" Y-Bus matrix exported to 'Ybus_Matrix.txt'");
        }
    }

    // ====================================================================
    // 💡 [핵심] FDLF용 상수 행렬 B' 와 B'' 생성기
    // 2x2 블록의 (0,0) 방에는 B'를, (1,1) 방에는 B''를 밀어넣습니다!
    // ====================================================================
    void FastDecoupled::buildBMatrices() 
    {
        m_solver.resetMatrix();
        int n = m_sysData.numBuses;

        for (int i = 0; i < n; ++i) {
            double B_prime_ii = 0.0;
            
            // B'의 대각원소는 인접 모선 Susceptance의 합 (션트 무시)
            for (const auto& neighbor : m_Yoff[i]) {
                B_prime_ii += neighbor.second.B; 
            }

            Math::Matrix22 B_ii;
            B_ii.setZero();
            
            // J(0,0)에 B', J(1,1)에 B'' 세팅
            B_ii(0, 0) = B_prime_ii;       // B'_ii (션트 제외)
            B_ii(1, 1) = -m_Ydiag[i].B;    // B''_ii (션트 포함 전체 Ybus 대각)

            // Slack/PV 모선 처리 (행렬이 깨지지 않게 1.0으로 고정)
            if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) {
                B_ii(0,0) = 1.0; B_ii(1,1) = 1.0;
            } else if (m_busType[i] == Entity::BusType::PV) { // PV 모선은 Q-V 계산 안 함
                B_ii(1,1) = 1.0; 
            }
            m_solver.setDiagonalElement(i, B_ii);

            // 비대각 원소 세팅
            for (const auto& neighbor : m_Yoff[i]) {
                int j = neighbor.first;
                Math::Matrix22 B_ij;
                B_ij.setZero();

                B_ij(0, 0) = -neighbor.second.B; // B'_ij
                B_ij(1, 1) = -neighbor.second.B; // B''_ij

                if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) {
                    B_ij.setZero();
                } else if (m_busType[i] == Entity::BusType::PV) {
                    B_ij(1,1) = 0.0;
                }
                m_solver.setMatrixElement(i, j, B_ij);
            }
        }
        LOG_INFO("[FDLF] B' and B'' Matrices Built Successfully.");
    }

    // ====================================================================
    // 💡 [핵심] FDLF의 오차 계산 (dP/V 와 dQ/V 를 구합니다)
    // ====================================================================
    double FastDecoupled::calculateMismatch(bool isP_step) 
    {
        double max_error = 0.0;
        int n = m_sysData.numBuses;

        // 배열을 0으로 싹 청소합니다. (P계산 때는 Q배열 0, Q계산 때는 P배열 0)
        std::fill(m_solution.mismatchP.begin(), m_solution.mismatchP.end(), 0.0);
        std::fill(m_solution.mismatchQ.begin(), m_solution.mismatchQ.end(), 0.0);

        for (int i = 0; i < n; ++i) 
        {
            double Vi = m_solution.V[i];
            double thi = m_solution.theta[i];
            double P_calc = Vi * Vi * m_Ydiag[i].G;
            double Q_calc = -Vi * Vi * m_Ydiag[i].B;

            for (const auto& neighbor : m_Yoff[i]) {
                int j = neighbor.first;
                double Vj = m_solution.V[j];
                double th_ij = thi - m_solution.theta[j]; 
                P_calc += Vi * Vj * (neighbor.second.G * std::cos(th_ij) + neighbor.second.B * std::sin(th_ij));
                Q_calc += Vi * Vj * (neighbor.second.G * std::sin(th_ij) - neighbor.second.B * std::cos(th_ij));
            }
            
            m_solution.P_calc[i] = P_calc;
            m_solution.Q_calc[i] = Q_calc;

            if (isP_step) {
                double dP = m_P_sch[i] - P_calc;
                if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) dP = 0.0; // Slack/Isolated
                
                m_solution.mismatchP[i] = dP / Vi; // 💡 FDLF의 핵심: V로 나눈다!
                max_error = std::max(max_error, std::abs(dP)); // 오차 판별은 원래 단위로
            } else {
                double dQ = m_Q_sch[i] - Q_calc;
                if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED || m_busType[i] == Entity::BusType::PV) dQ = 0.0; 
                
                m_solution.mismatchQ[i] = dQ / Vi; // 💡 FDLF의 핵심: V로 나눈다!
                max_error = std::max(max_error, std::abs(dQ));
            }
        }
        return max_error;
    }

    // ====================================================================
    // 💡 [핵심] FDLF 메인 루프 (Factorize는 딱 1번만! 엄청난 속도 향상)
    // ====================================================================
    bool FastDecoupled::solve() 
    {
        LOG_INFO("--- Starting Fast Decoupled Load Flow ---");

        initialize(); 
        setBPASparseSolver();
        buildYBus();      // 전력 계산을 위한 풀 Y-Bus 생성
        buildBMatrices(); // FDLF용 B 행렬 생성

        // 💡 역행렬(LU 분해)은 루프 밖에서 인생에 딱 한 번만 수행합니다!
        if (!m_solver.factorize()) {
            LOG_ERROR("Factorization of B Matrices failed!");
            return false;
        }

        for (int iter = 0; iter < m_sysData.maxIter; ++iter) {
            
            // ---------------------------------------------------
            // [Half-Iteration 1] 유효전력(P) - 위상각(Theta) 업데이트
            // ---------------------------------------------------
            double maxP = calculateMismatch(true); 
            m_solver.solve(m_solution.mismatchP, m_solution.mismatchQ); 
            
            for (int i = 0; i < m_sysData.numBuses; ++i) {
                if (m_busType[i] != Entity::BusType::SLACK && m_busType[i] != Entity::BusType::ISOLATED) {
                    m_solution.theta[i] += m_solution.mismatchP[i]; // Theta 갱신
                }
            }

            // ---------------------------------------------------
            // [Half-Iteration 2] 무효전력(Q) - 전압(V) 업데이트
            // ---------------------------------------------------
            double maxQ = calculateMismatch(false);
            m_solver.solve(m_solution.mismatchP, m_solution.mismatchQ);
            
            for (int i = 0; i < m_sysData.numBuses; ++i) {
                if (m_busType[i] == Entity::BusType::PQ) { // PQ 모선만 전압 갱신
                    m_solution.V[i] += m_solution.mismatchQ[i]; // V 갱신
                }
            }

            std::cout << "Iteration " << iter << " | Max P Err: " << maxP << " | Max Q Err: " << maxQ << "\n";

            // 두 오차가 모두 허용 범위 내에 들어오면 수렴!
            if (maxP < m_sysData.epsilonP && maxQ < m_sysData.epsilonV) {
                std::cout << "Converged successfully in " << iter << " iterations!\n";
                return true;
            }
        }

        LOG_ERROR("Failed to converge within maximum iterations ( %d ).", m_sysData.maxIter);
        return false;
    }

} // namespace Solve
} // namespace powerEngine
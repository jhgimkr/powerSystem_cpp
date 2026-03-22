 
#include <cmath>
#include <algorithm>
#include <iostream>
#include <fstream>
#include <iomanip> 
#include "powerEngine/solvers/PowerFlow/NewtonRaphson.hpp"

namespace powerEngine {
namespace Solve {
    NewtonRaphson::NewtonRaphson(const Network::SystemData& system)
        : m_sysData(system)
    {
        int n = m_sysData.numBuses;
        
        // 모든 Solution 배열 메모리 할당 (P_calc, Q_calc 포함)
        m_solution.V.resize(n, 1.0);
        m_solution.theta.resize(n, 0.0);
        m_solution.P_calc.resize(n, 0.0);
        m_solution.Q_calc.resize(n, 0.0);
        m_solution.mismatchP.resize(n, 0.0);
        m_solution.mismatchQ.resize(n, 0.0);

        m_P_sch.resize(n, 0.0);
        m_Q_sch.resize(n, 0.0);
        m_busType.resize(n, Entity::BusType::PQ); // 기본값을 PQ 모선(1)으로 세팅
    }

    void NewtonRaphson::setBPASparseSolver()
    {
    // --------------------------------------------------------
        // 2. SystemData의 포인터를 활용하여 connections 벡터 생성
        // --------------------------------------------------------
        std::vector<std::pair<int, int>> connections;
        
        // 메모리 재할당 방지 (안전한 포인터 접근)
        if (m_sysData.m_pLines && m_sysData.m_pTransformers) {
            connections.reserve(m_sysData.numLines + (m_sysData.numTrs * 3));
        }

        // --------------------------------------------------------
        // 3. Line 연결 관계 추가
        // --------------------------------------------------------
        // 💡 포인터이므로 *(m_sysData.m_pLines) 로 묶어서 순회합니다.
        if (m_sysData.m_pLines) 
        {
            for (const auto& line : *(m_sysData.m_pLines)) 
            {
                connections.push_back({line.from_bus_idx, line.to_bus_idx});
            }
        }

        // --------------------------------------------------------
        // 4. Transformer 연결 관계 추가
        // --------------------------------------------------------
        if (m_sysData.m_pTransformers) 
        {
            for (const auto& trans : *(m_sysData.m_pTransformers)) 
            {
                connections.push_back({trans.from_bus_idx, trans.to_bus_idx});

                // 3권선 변압기인 경우 K 모선 연결
                if (trans.ter_bus_idx >= 0) 
                { 
                    connections.push_back({trans.to_bus_idx, trans.ter_bus_idx});
                    connections.push_back({trans.ter_bus_idx, trans.from_bus_idx});
                }
            }
        }

        // --------------------------------------------------------
        // 5. 솔버(BpaSparseSolver)에 토폴로지 분석 지시
        // --------------------------------------------------------
        m_solver.analyzePattern(m_sysData.numBuses, connections);
        
        LOG_INFO("Sparse matrix symbolic factorization completed.\n");        
    }
    bool NewtonRaphson::initialize() 
    {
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

    void NewtonRaphson::buildYBus() 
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

    double NewtonRaphson::calculateMismatch() 
    {
        double max_error = 0.0;
        int n = m_sysData.numBuses;

        for (int i = 0; i < n; ++i) {
            double Vi = m_solution.V[i];
            double thi = m_solution.theta[i];

            double P_calc = Vi * Vi * m_Ydiag[i].G;
            double Q_calc = -Vi * Vi * m_Ydiag[i].B;

            for (const auto& neighbor : m_Yoff[i]) {
                int j = neighbor.first;
                double G_ij = neighbor.second.G;
                double B_ij = neighbor.second.B;
                
                double Vj = m_solution.V[j];
                double th_ij = thi - m_solution.theta[j]; 

                double cos_th = std::cos(th_ij);
                double sin_th = std::sin(th_ij);

                P_calc += Vi * Vj * (G_ij * cos_th + B_ij * sin_th);
                Q_calc += Vi * Vj * (G_ij * sin_th - B_ij * cos_th);
            }

            m_solution.P_calc[i] = P_calc;
            m_solution.Q_calc[i] = Q_calc;

            // 정전류(Constant Current) 부하가 있다면 현재 전압에 비례하여 스케줄 전력 추가 차감
            double current_P_sch = m_P_sch[i];
            double current_Q_sch = m_Q_sch[i];

            if (m_sysData.m_pLoads) {
                for (const auto& load : *(m_sysData.m_pLoads)) {
                    if (load.status == 1 && load.bus_idx == i) {
                        current_P_sch -= (load.ip * Vi) / m_sysData.baseMVA;
                        current_Q_sch -= (load.iq * Vi) / m_sysData.baseMVA;
                    }
                }
            }

            double dP = current_P_sch - P_calc;
            double dQ = current_Q_sch - Q_calc;

            Entity::BusType type = m_busType[i]; 
            // 💡 Slack(3)과 Isolated(4)는 오차를 0으로 강제
            if (type == Entity::BusType::SLACK || type == Entity::BusType::ISOLATED) { 
                dP = 0.0; dQ = 0.0;
            } 
            else if (type == Entity::BusType::PV) { // PV 모선
                dQ = 0.0; 
                max_error = std::max(max_error, std::abs(dP));
            } 
            else { // PQ 모선
                max_error = std::max(max_error, std::abs(dP));
                max_error = std::max(max_error, std::abs(dQ));
            }

            m_solution.mismatchP[i] = dP;
            m_solution.mismatchQ[i] = dQ;
        }

        return max_error;
    }

    void NewtonRaphson::buildJacobian() 
    {
        m_solver.resetMatrix();

        int n = m_sysData.numBuses;
        for (int i = 0; i < n; ++i) {
            double Vi = m_solution.V[i];
            double thi = m_solution.theta[i];
            double P_calc = m_solution.P_calc[i]; 
            double Q_calc = m_solution.Q_calc[i]; 
            double G_ii = m_Ydiag[i].G; 
            double B_ii = m_Ydiag[i].B; 

            Math::Matrix22 J_ii;
            J_ii(0, 0) = -Q_calc - B_ii * Vi * Vi;          
            J_ii(0, 1) = (P_calc / Vi) + G_ii * Vi;         
            J_ii(1, 0) = P_calc - G_ii * Vi * Vi;           
            J_ii(1, 1) = (Q_calc / Vi) - B_ii * Vi;         
            
            // 💡 대각 원소 무력화 (Slack, Isolated, PV)
            if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) { 
                J_ii(0,0) = 1.0; J_ii(0,1) = 0.0; J_ii(1,0) = 0.0; J_ii(1,1) = 1.0;
            } else if (m_busType[i] == Entity::BusType::PV) { 
                J_ii(1,0) = 0.0; J_ii(1,1) = 1.0; J_ii(0,1) = 0.0;
            }
            m_solver.setDiagonalElement(i, J_ii);

            for (const auto& neighbor : m_Yoff[i]) {
                int j = neighbor.first;
                double G_ij = neighbor.second.G;
                double B_ij = neighbor.second.B;
                double Vj = m_solution.V[j];
                double th_ij = thi - m_solution.theta[j];
                double sin_th = std::sin(th_ij);
                double cos_th = std::cos(th_ij);
                double term1 = G_ij * sin_th - B_ij * cos_th;
                double term2 = G_ij * cos_th + B_ij * sin_th;

                Math::Matrix22 J_ij;
                J_ij(0, 0) = Vi * Vj * term1;   
                J_ij(0, 1) = Vi * term2;        
                J_ij(1, 0) = -Vi * Vj * term2;  
                J_ij(1, 1) = Vi * term1;        

                // 💡 비대각 원소 무력화 (Slack, Isolated, PV)
                if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) { 
                    J_ij.setZero(); 
                } else if (m_busType[i] == Entity::BusType::PV) {
                    J_ij(1,0) = 0.0; J_ij(1,1) = 0.0;
                }
                m_solver.setMatrixElement(i, j, J_ij);
            }
        }
    }
    
    void NewtonRaphson::updateState() 
    {
        for (int i = 0; i < m_sysData.numBuses; ++i) 
        {
            // Slack과 Isolated 모선은 전압/위상각 업데이트 생략
            if (m_busType[i] == Entity::BusType::SLACK || m_busType[i] == Entity::BusType::ISOLATED) continue; 

            m_solution.theta[i] += m_solution.mismatchP[i]; 
            
            // PV 모선이면 전압 크기 업데이트 생략 (각도만 업데이트)
            if (m_busType[i] != Entity::BusType::PV) {
                m_solution.V[i] += m_solution.mismatchQ[i];
            }
        }
    }

    bool NewtonRaphson::solve() 
    {
        LOG_INFO("--- Starting Newton-Raphson Load Flow ---");

        initialize(); // 데이터 세팅 및 초기화
        
        //LOG_INFO(" Done initialize ");
     
        setBPASparseSolver(); 
    
        //LOG_INFO(" Done setBPASparseSolver ");   
    
        buildYBus();  // 루프 진입 전 Y-Bus 빌드

        //LOG_INFO(" Done build Ybus ");

        for (int iter = 0; iter < m_sysData.maxIter; ++iter) {
            double max_error = calculateMismatch();
            std::cout << "Iteration " << iter << " | Max Error: " << max_error << "\n";

            if (max_error < m_sysData.epsilonP) {
                LOG_INFO("Converged successfully in &d iterations!", iter);
                return true;
            }

            buildJacobian();

            // ====================================================================
            // 💡 여기서 매 Iteration마다 번호를 붙여서 자코비안을 저장합니다!
            // ====================================================================
            std::string filename = "Jacobian_Iter_" + std::to_string(iter) + ".txt";
            m_solver.exportJacobianToFile(filename);


            if (!m_solver.factorize()) {
                std::cerr << "Factorization failed at iteration " << iter << "!\n";
                return false;
            }

            m_solver.solve(m_solution.mismatchP, m_solution.mismatchQ);
            updateState();
        }

        LOG_ERROR("Failed to converge within maximum iterations ( %d ).", m_sysData.maxIter);
        return false;
    }
} // namespace Solve
} // namespace powerEngine
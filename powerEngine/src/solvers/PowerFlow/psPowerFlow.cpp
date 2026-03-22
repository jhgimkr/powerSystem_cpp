#include "powerEngine/solvers/PowerFlow/psPowerFlow.hpp"
#include "powerEngine/utils/Logger.hpp" 
#include <iostream>
#include <fstream>
#include <iomanip>
#include <cmath>
#include <complex>

namespace powerEngine {
namespace Solve {

    psPowerFlow::psPowerFlow() 
    {
        // 💡 m_pSystem이 직접 객체이므로 new 할당이 필요 없습니다.
    }

    psPowerFlow::~psPowerFlow() = default;

    bool psPowerFlow::loadData(const std::string& filePath)
    {
        // 💡 화살표(->) 대신 점(.) 연산자를 사용합니다.
        m_pSystem.setSystemSize();
        if (!m_pSystem.readData(filePath)) 
        {
            return false;
        }

        m_pSystem.linkBuses();
        m_pSystem.finalizeLoading();

        m_nrSolver = std::make_unique<NewtonRaphson>(m_pSystem.getSystemData());
        m_fdSolver = std::make_unique<FastDecoupled>(m_pSystem.getSystemData());
        m_dcSolver = std::make_unique<DCPowerFlow>(m_pSystem.getSystemData()); 
        return true;
    }

    void psPowerFlow::refreshSolvers() 
    {
        // 메모리에 있던 기존 솔버들을 날려버리고, 
        // 바뀐 선로 상태(status)가 반영된 SystemData로 솔버를 아예 새로 만듭니다!
        m_nrSolver = std::make_unique<NewtonRaphson>(m_pSystem.getSystemData());
        m_fdSolver = std::make_unique<FastDecoupled>(m_pSystem.getSystemData());
        m_dcSolver = std::make_unique<DCPowerFlow>(m_pSystem.getSystemData()); 
    }

    const Solution& psPowerFlow::getSolution(PfMethod method) const {
        if (method == PfMethod::NEWTON_RAPHSON && m_nrSolver) return m_nrSolver->getSolution();
        if (method == PfMethod::FAST_DECOUPLED && m_fdSolver) return m_fdSolver->getSolution();
        if (method == PfMethod::DC_POWER_FLOW && m_dcSolver) return m_dcSolver->getSolution();
        
        throw std::runtime_error("Valid Solver is missing or method is unknown!");
    }
    
    bool psPowerFlow::solve(PfMethod method, const PfOptions& options, bool isPrint) 
    {
        // 💡 객체 자체는 nullptr이 될 수 없으므로, 데이터가 정상적으로 로드되었는지 확인하도록 수정합니다.
        if (m_pSystem.getSystemData().numBuses == 0) {
            LOG_ERROR(" System data is missing or empty!");
            return false;
        }

        bool isConverged = false;

        switch (method) {
            case PfMethod::NEWTON_RAPHSON:
                LOG_INFO("[PowerFlow] Running Newton-Raphson...");
                isConverged = m_nrSolver->solve();                
                m_pSolution = &(m_nrSolver->getSolution());
                break;

            case PfMethod::FAST_DECOUPLED:
                LOG_INFO("[PowerFlow] Running Fast Decoupled...");
                isConverged = m_fdSolver->solve();
                m_pSolution = &(m_fdSolver->getSolution());
                break;

            case PfMethod::DC_POWER_FLOW:
                LOG_INFO("[PowerFlow] Running DC Power Flow...");
                isConverged = m_dcSolver->solve();
                m_pSolution = &(m_dcSolver->getSolution());
                break;

            default:
                std::cerr << "[Error] Unknown Power Flow Method!\n";
                return false;
        }

        if (isConverged) 
        {
            LOG_INFO(" Solution Converged.");          
            updateBusVoltages();
            calculateBranchFlows();
            if (isPrint) {
                std::string reportName = "PF_Final_Report.out";
                printReport(reportName);
            }
        } else {
            LOG_ERROR("Solution Diverged!");
        }

        return isConverged;
    }

    void psPowerFlow::updateBusVoltages()
    {
      auto& sysData = m_pSystem.getSystemData();

        for (int i = 0; i < sysData.numBuses; ++i) 
        {
            auto& bus = (*sysData.m_pBuses)[i];
                
            bus.v_mag = m_pSolution->V[i];
            bus.v_ang = m_pSolution->theta[i] * (180 / PI); 
                
            bus.p_cal = m_pSolution->P_calc[i];
            bus.q_cal = m_pSolution->Q_calc[i];
            bus.p_mismatch = m_pSolution->mismatchP[i]; 
        }           
    }

    void psPowerFlow::calculateBranchFlows() {
        auto& sysData = m_pSystem.getSystemData();    

        auto& buses = *sysData.m_pBuses;

        // 1. 선로(Line) 흐름 계산
        if (sysData.m_pLines) {
            for (auto& line : *(sysData.m_pLines)) {
                if (line.status == 0) continue; 

                    int idx_i = line.from_bus_idx;
                    int idx_j = line.to_bus_idx;
                    int id_i = line.from_bus_id;
                    int id_j = line.to_bus_id;

                    double r2x2 = line.r * line.r + line.x * line.x;
                    double g = line.r / r2x2;
                    double b = -line.x / r2x2;
                    double b_sh_i = line.bi; 
                    double b_sh_j = line.bj; 

                    auto& bus_i = (*sysData.m_pBuses)[idx_i];
                    auto& bus_j = (*sysData.m_pBuses)[idx_j];

                    double Vi = bus_i.v_mag;
                    double Vj = bus_j.v_mag;
                    double th_ij = (bus_i.v_ang - bus_j.v_ang) * (PI / 180);
                    
                    double cos_th = std::cos(th_ij);
                    double sin_th = std::sin(th_ij);

                    line.p_from = Vi * Vi * g - Vi * Vj * (g * cos_th + b * sin_th);
                    line.q_from = -Vi * Vi * (b + b_sh_i) - Vi * Vj * (g * sin_th - b * cos_th);

                    line.p_to = Vj * Vj * g - Vi * Vj * (g * cos_th - b * sin_th);
                    line.q_to = -Vj * Vj * (b + b_sh_j) - Vi * Vj * (-g * sin_th - b * cos_th);

            }
        }

        if (sysData.m_pTransformers) 
        {
            for (auto& trans : *(sysData.m_pTransformers)) 
            {
                if (trans.status == 0) continue; 
                    
                if (!trans.isThreeWinding()) 
                {
                        int idx_i = trans.from_bus_idx;
                        int idx_j = trans.to_bus_idx;
                        int id_i = trans.from_bus_id;
                        int id_j = trans.to_bus_id;

                        auto& bus_i = (*sysData.m_pBuses)[idx_i];
                        auto& bus_j = (*sysData.m_pBuses)[idx_j];

                        double theta_i = bus_i.v_ang * ( PI / 180 ); 
                        double theta_j = bus_j.v_ang * ( PI / 180 );

                        std::complex<double> Vi = std::polar(bus_i.v_mag, theta_i);
                        std::complex<double> Vj = std::polar(bus_j.v_mag, theta_j);

                        std::complex<double> z(trans.r12, trans.x12);
                        if (std::abs(z) < 1e-8) continue;
                        std::complex<double> y = 1.0 / z;

                        double tap = trans.windings[0].windv / trans.windings[1].windv;
                        double ang_rad = (trans.windings[0].ang - trans.windings[1].ang) * (PI / 180.0);
                        std::complex<double> a_c = std::polar(tap, ang_rad);

                        double mag_g_from = (trans.nmetr == 1) ? trans.mag1 : 0.0;
                        double mag_b_from = (trans.nmetr == 1) ? trans.mag2 : 0.0;
                        double mag_g_to = (trans.nmetr == 2) ? trans.mag1 : 0.0;
                        double mag_b_to = (trans.nmetr == 2) ? trans.mag2 : 0.0;

                        std::complex<double> Y_ii = y / (tap * tap) + std::complex<double>(mag_g_from, mag_b_from);
                        std::complex<double> Y_jj = y + std::complex<double>(mag_g_to, mag_b_to);
                        std::complex<double> Y_ij = -y / std::conj(a_c);
                        std::complex<double> Y_ji = -y / a_c;

                        std::complex<double> I_ij = Y_ii * Vi + Y_ij * Vj;
                        std::complex<double> I_ji = Y_ji * Vi + Y_jj * Vj;

                        std::complex<double> S_ij = Vi * std::conj(I_ij) ;
                        std::complex<double> S_ji = Vj * std::conj(I_ji) ;

                        trans.p_from = S_ij.real();
                        trans.q_from = S_ij.imag();
                        trans.p_to = S_ji.real();
                        trans.q_to = S_ji.imag();

                }
            }
        }
    }

    double psPowerFlow::calculateTotalLoss() {
        auto& sysData = m_pSystem.getSystemData();
        double totalPLoss = 0.0;

        // 1. 선로(Line) 손실 합산
        // P_loss = P_from + P_to (전압 강하에 의해 P_from과 P_to의 합은 항상 양수 손실이 됨)
        if (sysData.m_pLines != nullptr) {
            for (const auto& line : *(sysData.m_pLines)) {
                if (line.status == 0) continue;
                
                // updateBranchFlows()에서 계산된 p_from, p_to 사용
                double lineLoss = line.p_from + line.p_to;
                totalPLoss += lineLoss;
            }
        }

        // 2. 변압기(Transformer) 손실 합산
        if (sysData.m_pTransformers != nullptr) {
            for (const auto& trans : *(sysData.m_pTransformers)) {
                if (trans.status == 0) continue;

                // 💡 직접 수식을 계산하는 대신, 이미 업데이트된 p_from, p_to 사용
                // 수식 중복을 방지하고 코드의 일관성을 유지합니다.
                double transLoss = trans.p_from + trans.p_to;
                totalPLoss += transLoss;
            }
        }

        // 결과가 음수로 나올 경우(수치 에러 등)를 대비해 abs 처리하되, 
        // 물리적으로는 입향과 출향의 합이 손실이므로 양수가 나와야 정상입니다.
        return std::abs(totalPLoss); 
    }

    void psPowerFlow::printReport(const std::string& outfilename) const 
    {
        // 💡 위와 동일하게 데이터 유효성 검사로 대체
        if (m_pSystem.getSystemData().numBuses == 0) {
            LOG_ERROR("Cannot print report: System data is empty!");
            return;
        }

        const auto& sysData = m_pSystem.getSystemData(); // 💡 점(.) 사용

        if (!sysData.m_pBuses) {
            LOG_ERROR("Cannot print report: Bus data is missing!");
            return;
        }

        std::ofstream outFile(outfilename);

        if (!outFile.is_open()) {
            LOG_ERROR("Failed to open report file: %s", outfilename.c_str());
            return;
        }

        auto printLine = [&](std::ostream& os) {
            os << "-----------------------------------------------------------------------------------\n";
        };

        const double PI = 3.14159265358979323846;

        for (auto* os : {&std::cout, (std::ostream*)&outFile}) {
            *os << "\n===================================================================================\n";
            *os << "                      POWER FLOW CALCULATION REPORT                                \n";
            *os << "===================================================================================\n";
            
            // 💡 점(.) 사용
            if (!m_pSystem.getTitle1().empty()) *os << " [Title 1] " << m_pSystem.getTitle1() << "\n";
            if (!m_pSystem.getTitle2().empty()) *os << " [Title 2] " << m_pSystem.getTitle2() << "\n";
            printLine(*os);
            
            *os << " System Base MVA : " << std::fixed << std::setprecision(2) << std::setw(6) << sysData.baseMVA << " MVA\n";
            *os << " Base Frequency  : " << std::fixed << std::setprecision(2) << std::setw(6) << sysData.baseFrq << " Hz\n";
            printLine(*os);
            *os << " Bus IDX |  V (p.u.) | Angle (deg) |   P_net (MW)   | Q_net (MVar) | Mismatch P \n";
            printLine(*os);

            for (int i = 0; i < sysData.numBuses; ++i) {
                const auto& bus = (*sysData.m_pBuses)[i];
                
                *os << " " << std::setw(7) << bus.id << " | " 
                    << std::fixed << std::setprecision(4) << std::setw(9) << bus.v_mag << " | "
                    << std::fixed << std::setprecision(4) << std::setw(11) << bus.v_ang << " | "
                    << std::fixed << std::setprecision(2) << std::setw(14) << bus.p_cal * sysData.baseMVA << " | "
                    << std::fixed << std::setprecision(2) << std::setw(12) << bus.q_cal * sysData.baseMVA << " | "
                    << std::fixed << std::setprecision(6) << std::setw(10) << bus.p_mismatch << "\n";
            }
            printLine(*os);
            
            // 송전선로 출력부
            *os << "\n===================================================================================\n";
            *os << "                      TRANSMISSION LINE FLOW REPORT                                 \n";
            *os << "===================================================================================\n";
            *os << " From Bus |  To Bus | P_from(MW) | Q_from(MVar)|  P_to(MW)  | Q_to(MVar) | Loss(MW) \n";
            printLine(*os);

            if (sysData.m_pLines) {
                for (const auto& line : *(sysData.m_pLines)) {
                    if (line.status == 0) continue; 
                    
                    int id_i = line.from_bus_id;
                    int id_j = line.to_bus_id;

                    double P_ij_MW = line.p_from * sysData.baseMVA;
                    double Q_ij_MVar = line.q_from * sysData.baseMVA;
                    double P_ji_MW = line.p_to * sysData.baseMVA;
                    double Q_ji_MVar = line.q_to * sysData.baseMVA;

                    double P_loss = P_ij_MW + P_ji_MW;

                    *os << " " << std::setw(8) << id_i << " | " 
                        << std::setw(7) << id_j << " | "
                        << std::fixed << std::setprecision(2) << std::setw(10) << P_ij_MW << " | "
                        << std::fixed << std::setprecision(2) << std::setw(11) << Q_ij_MVar << " | "
                        << std::fixed << std::setprecision(2) << std::setw(10) << P_ji_MW << " | "
                        << std::fixed << std::setprecision(2) << std::setw(10) << Q_ji_MVar << " | "
                        << std::fixed << std::setprecision(3) << std::setw(8)  << std::abs(P_loss) << "\n";
                }
            }
            printLine(*os);

            // 변압기 출력부
            *os << "\n===================================================================================\n";
            *os << "                           TRANSFORMER FLOW REPORT                                  \n";
            *os << "===================================================================================\n";
            *os << " From Bus |  To Bus | P_from(MW) | Q_from(MVar)|  P_to(MW)  | Q_to(MVar) | Loss(MW) \n";
            printLine(*os);

            if (sysData.m_pTransformers) {
                for (const auto& trans : *(sysData.m_pTransformers)) {
                    if (trans.status == 0) continue; 
                    
                    if (!trans.isThreeWinding()) {

                        int id_i = trans.from_bus_id;
                        int id_j = trans.to_bus_id;
                                                
                        *os << " " << std::setw(8) << id_i << " | " 
                            << std::setw(7) << id_j << " | "
                            << std::fixed << std::setprecision(2) << std::setw(10) << trans.p_from * sysData.baseMVA << " | "
                            << std::fixed << std::setprecision(2) << std::setw(11) << trans.q_from * sysData.baseMVA << " | "
                            << std::fixed << std::setprecision(2) << std::setw(10) << trans.p_to * sysData.baseMVA << " | "
                            << std::fixed << std::setprecision(2) << std::setw(10) << trans.q_to * sysData.baseMVA << " | "
                            << std::fixed << std::setprecision(3) << std::setw(8)  << std::abs(trans.p_from + trans.p_to) * sysData.baseMVA << "\n";
                    }
                }
            }
            printLine(*os);

            // Shunt 출력부
            *os << "\n===================================================================================\n";
            *os << "                             SWITCHED SHUNT REPORT                                \n";
            *os << "===================================================================================\n";
            *os << " Bus IDX | V_mag (p.u.) | Nominal B (MVar) | Q_injected (MVar) \n";
            printLine(*os);

            if (sysData.m_pSwitchShunts) {
                for (const auto& shunt : *(sysData.m_pSwitchShunts)) {
                    int idx_i = shunt.bus_idx;
                    int id_i = shunt.bus_id;
                    if (idx_i < 0) continue;
       
                    auto& bus_i = (*sysData.m_pBuses)[idx_i];

                    double Vi = bus_i.v_mag;
                    double Q_inj = Vi * Vi * shunt.binit; 

                    *os << " " << std::setw(7) << id_i << " | "
                        << std::fixed << std::setprecision(4) << std::setw(12) << Vi << " | "
                        << std::fixed << std::setprecision(2) << std::setw(16) << shunt.binit << " | "
                        << std::fixed << std::setprecision(2) << std::setw(17) << Q_inj << "\n";
                }
            }
            printLine(*os);
        }

        outFile.close();
        LOG_INFO("Power Flow Report exported successfully to '%s'", outfilename.c_str());
    }

} // namespace Solve
} // namespace powerEngine
#include <cmath>
#include <complex>
#include <algorithm>
#include <iomanip>
#include "powerEngine/solvers/reliability/psSeverityCalculator.hpp" 
#include "powerEngine/utils/Logger.hpp" 

namespace powerEngine {
namespace Reliability {

    psSeverityCalculator::psSeverityCalculator(const Network::SystemData& sysData)
        : m_sysData(sysData)
    {
    }

    void psSeverityCalculator::clearResults() 
    {
        m_results.clear();
    }

    void psSeverityCalculator::addResult(const SeverityResult& result) 
    {
        m_results.push_back(result);
    }

    // ========================================================================
    // 💡 전압 및 조류 통합 심각도 지수(Severity Index) 산출 로직
    // ========================================================================
    SeverityResult psSeverityCalculator::calculateSeverity(int caseID, const Solve::Solution& sol) 
    {
        SeverityResult res;
        res.caseID = caseID;
        res.isConverged = true;
        res.severityIndex = 0.0;
        res.alarmViolations = 0;
        res.secureViolations = 0;
        res.errorMessage = "OK";

        double sumVolt4 = 0.0; // 전압 페널티 누적
        double sumFlow4 = 0.0; // 조류(과부하) 페널티 누적
        
        double FUL = 1.0 - m_almMargin; 
        double FLL = 1.0 + m_almMargin; 
        const double PI = 3.14159265358979323846;

        // ---------------------------------------------------------
        // 1. 모선 전압(Voltage) 심각도 계산
        // ---------------------------------------------------------
        if (m_sysData.m_pBuses) {
            for (int i = 0; i < m_sysData.numBuses; ++i) {
                const auto& bus = (*m_sysData.m_pBuses)[i];
                if (bus.type == Entity::BusType::ISOLATED) continue; // 정지된 모선 스킵

                double v_mag = sol.V[i];
                double v_upper = 1.05; // 💡 필요 시 bus.v_upper_limit 등 실제 변수명으로 변경
                double v_lower = 0.95; 
                double dv = 0.0;

                if (v_mag > FUL * v_upper) { // 과전압
                    dv = (v_mag - FUL * v_upper) / (m_almMargin * v_upper);
                    res.alarmViolations++;
                    if (dv > 1.0) res.secureViolations++;
                } 
                else if (v_mag < FLL * v_lower) { // 저전압
                    dv = (FLL * v_lower - v_mag) / (m_almMargin * v_lower);
                    res.alarmViolations++;
                    if (dv > 1.0) res.secureViolations++;
                }
                sumVolt4 += std::pow(dv, 4.0);
            }
        }

        // ---------------------------------------------------------
        // 2. 송전선로(Line) 조류(과부하) 심각도 계산
        // ---------------------------------------------------------
        if (m_sysData.m_pLines) {
            for (const auto& line : *(m_sysData.m_pLines)) {
                if (line.status == 0) continue; 

                int i = line.from_bus_idx;
                int j = line.to_bus_idx;

                double r2x2 = line.r * line.r + line.x * line.x;
                double g = line.r / r2x2;
                double b = -line.x / r2x2;

                double Vi = sol.V[i];
                double Vj = sol.V[j];
                double th_ij = sol.theta[i] - sol.theta[j];
                
                double cos_th = std::cos(th_ij);
                double sin_th = std::sin(th_ij);

                double P_ij = Vi * Vi * g - Vi * Vj * (g * cos_th + b * sin_th);
                double Q_ij = -Vi * Vi * (b + line.bi) - Vi * Vj * (g * sin_th - b * cos_th);
                double P_ji = Vj * Vj * g - Vi * Vj * (g * cos_th - b * sin_th);
                double Q_ji = -Vj * Vj * (b + line.bj) - Vi * Vj * (-g * sin_th - b * cos_th);

                // 양단 피상전력(S) MVA 크기 계산
                double S_ij_MVA = std::sqrt(P_ij * P_ij + Q_ij * Q_ij) * m_sysData.baseMVA;
                double S_ji_MVA = std::sqrt(P_ji * P_ji + Q_ji * Q_ji) * m_sysData.baseMVA;
                double S_max = std::max(S_ij_MVA, S_ji_MVA);

                // 선로 한계 용량 (rate1, rateA 등 사용하시는 변수명으로 반드시 변경해 주세요!)
                // 만약 용량이 0으로 세팅되어 있다면 검사를 건너뛰도록 보호 조치
                double limit_MVA = line.normal_rating; 
                if (limit_MVA <= 1e-6) limit_MVA = 99999.0; // 한계치가 없으면 무한대로 간주

                double df = S_max / limit_MVA;

                if (df > m_flowAlmThreshold) { // 90% 초과 시 알람
                    res.alarmViolations++;
                    if (df > 1.0) res.secureViolations++; // 100% 초과 시 심각(과부하)
                    
                    // 과부하 페널티 공식: (S / S_max)^4
                    sumFlow4 += std::pow(df, 4.0); 
                }
            }
        }

        // ---------------------------------------------------------
        // 3. 변압기(Transformer) 조류(과부하) 심각도 계산
        // ---------------------------------------------------------
        if (m_sysData.m_pTransformers) {
            for (const auto& trans : *(m_sysData.m_pTransformers)) {
                if (trans.status == 0) continue; 
                if (trans.isThreeWinding()) continue; // 2권선만 일단 적용
                
                int i = trans.from_bus_idx;
                int j = trans.to_bus_idx;

                std::complex<double> Vi_c = std::polar(sol.V[i], sol.theta[i]);
                std::complex<double> Vj_c = std::polar(sol.V[j], sol.theta[j]);

                std::complex<double> z(trans.r12, trans.x12);
                if (std::abs(z) < 1e-8) continue;
                std::complex<double> y = 1.0 / z;

                double tap = trans.windings[0].windv / trans.windings[1].windv;
                double ang_rad = (trans.windings[0].ang - trans.windings[1].ang) * (PI / 180.0);
                std::complex<double> a_c = std::polar(tap, ang_rad);

                std::complex<double> Y_ii = y / (tap * tap) + std::complex<double>((trans.nmetr == 1 ? trans.mag1 : 0.0), (trans.nmetr == 1 ? trans.mag2 : 0.0));
                std::complex<double> Y_jj = y + std::complex<double>((trans.nmetr == 2 ? trans.mag1 : 0.0), (trans.nmetr == 2 ? trans.mag2 : 0.0));
                std::complex<double> Y_ij = -y / std::conj(a_c);
                std::complex<double> Y_ji = -y / a_c;

                std::complex<double> I_ij = Y_ii * Vi_c + Y_ij * Vj_c;
                std::complex<double> I_ji = Y_ji * Vi_c + Y_jj * Vj_c;

                double S_ij_MVA = std::abs(Vi_c * std::conj(I_ij)) * m_sysData.baseMVA;
                double S_ji_MVA = std::abs(Vj_c * std::conj(I_ji)) * m_sysData.baseMVA;
                double S_max = std::max(S_ij_MVA, S_ji_MVA);

                // 💡 변압기 한계 용량 (rate1, rateA 등 실제 변수명으로 변경)
                double limit_MVA = trans.windings->rata; 
                if (limit_MVA <= 1e-6) limit_MVA = 99999.0; 

                double df = S_max / limit_MVA;

                if (df > m_flowAlmThreshold) {
                    res.alarmViolations++;
                    if (df > 1.0) res.secureViolations++;
                    sumFlow4 += std::pow(df, 4.0); 
                }
            }
        }

        // ---------------------------------------------------------
        // 4. 통합 심각도 지수 산출 (전압 + 조류)
        // ---------------------------------------------------------
        // 전압 위반과 과부하 위반을 각각 L4-Norm(4제곱근)하여 더해줍니다.
        res.voltSeverityIndex = std::pow(sumVolt4, 0.25);
        res.flowSeverityIndex = std::pow(sumFlow4, 0.25);
        res.severityIndex = res.voltSeverityIndex + res.flowSeverityIndex; // 통합 지수     
        
        return res;
    }

    void psSeverityCalculator::printSeverityRanking() const 
    {
        if (m_results.empty()) {
            std::cout << "[WARN] No severity results to print.\n";
            return;
        }

        auto sortedResults = m_results;

        // 💡 정렬 기준은 여전히 '통합 심각도 지수(severityIndex)' 기준 내림차순입니다.
        std::sort(sortedResults.begin(), sortedResults.end(), 
            [](const SeverityResult& a, const SeverityResult& b) {
                return a.severityIndex > b.severityIndex; 
            });

        std::cout << "\n=======================================================================================\n";
        std::cout << "                             CONTINGENCY SEVERITY RANKING                              \n";
        std::cout << "=======================================================================================\n";
        std::cout << " RANK | CASE ID | TOTAL IDX | VOLT IDX | FLOW IDX | ALM VIO | SEC VIO | STATUS       \n";
        std::cout << "---------------------------------------------------------------------------------------\n";

        int rank = 1;
        for (const auto& res : sortedResults) {
            std::string caseStr = (res.caseID == 0) ? " BASE " : std::to_string(res.caseID);

            std::cout << " " << std::setw(4) << rank++ << " | "
                      << std::setw(7) << caseStr << " | "
                      << std::fixed << std::setprecision(5) << std::setw(9) << res.severityIndex << " | "
                      << std::fixed << std::setprecision(5) << std::setw(8) << res.voltSeverityIndex << " | "
                      << std::fixed << std::setprecision(5) << std::setw(8) << res.flowSeverityIndex << " | "
                      << std::setw(7) << res.alarmViolations << " | "
                      << std::setw(7) << res.secureViolations << " | "
                      << res.errorMessage << "\n";
        }
        std::cout << "=======================================================================================\n";
    }

} // namespace Reliability
} // namespace powerEngine
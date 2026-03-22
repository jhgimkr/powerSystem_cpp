#include <fstream>
#include <iomanip>
#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psGens.hpp"

namespace powerEngine {
namespace Entity {
    void Gen::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');

        tk.getAt(0, bus_id);
        tk.getAt(1, id);
        tk.getAt(2, p_gen);
        tk.getAt(3, q_gen);
        tk.getAt(4, q_max);
        tk.getAt(5, q_min);
        tk.getAt(6, v_set);
        tk.getAt(7, ireg);
        tk.getAt(8, mbase);
        tk.getAt(9, zr);
        tk.getAt(10, zx);
        tk.getAt(11, rt);
        tk.getAt(12, xt);
        tk.getAt(13, gtap);
        tk.getAt(14, status);
        tk.getAt(15, rmpct);
        tk.getAt(16, p_max);
        tk.getAt(17, p_min);
            
        // 소유자 정보(O1, F1...)가 필요한 경우 추가 가능
        if (!id.empty() && id.front() == '\'') 
        {
            id.erase(0, 1);
            if (!id.empty() && id.back() == '\'') id.pop_back();
        }
    }
    
    void Gen::print(std::ostream& os) const 
    { 
            os << "Gen [" << std::right << std::setw(3) << id << "] " 
               << "Bus: " << std::left << std::setw(6) << bus_id 
               << " P: " << std::fixed << std::setprecision(2) << std::setw(8) << p_gen 
               << " (" << std::setw(7) << p_min << "~" << std::setw(7) << p_max << ")"
               << " Q: " << std::setw(8) << q_gen 
               << " (" << std::setw(7) << q_min << "~" << std::setw(7) << q_max << ")"
               << " Vset: " << std::setprecision(3) << std::setw(6) << v_set 
               << " Cost: [" << cost_a << ", " << cost_b << ", " << cost_c << "]\n";
    }

    // 수렴 조건 확인 함수 (0.002 pu 마진 체크)
    bool Gen::hasValidVarBank(double systemBaseMVA) const 
    {
        return (q_max - q_min) > (0.002 * systemBaseMVA);
    }


    void psGens::addGenerator(const std::string& line, Util::Tokenizer& tk) 
    {
        Gen gen;
        gen.set_data(line, tk);
        m_generators.push_back(gen);
    }
    void psGens::linkBuses(const psBuses& busMgr) 
    {
        for (auto& gen : m_generators) {
            // 모든 로딩이 끝난 후이므로 안전하게 검색 가능
            gen.bus_idx = busMgr.toInternal(gen.bus_id);
            
            if (gen.bus_idx == -1) {
                std::cerr << "[Error] Generator Bus ID " << gen.bus_id << " not found!\n";
            }
        }
    }
    void psGens::adjustGeneratorVoltage(
        std::vector<Bus>& buses,
        std::vector<Gen>& generators,
        const std::vector<double>& xq_bus,
        double eps_gen,
        int iprint) 
    {
        if (iprint > 0) std::cout << "SUBROUTINE ADJGEN (Type Switching Check)\n";

        for (auto& gen : generators) {
            // 1. 제어 대상이 아닌 경우(Slack 등) 스킵
            if (gen.status == 0) continue;

            int kf = gen.remote_bus_idx; // 원격 제어 모선 (KONREG)
            int nf = gen.bus_idx;        // 발전기 연결 모선 (NG)

            // 2. 이미 Q 한계에 걸린 상태(PQ 타입 전환 상태)인 경우 처리
            if (gen.status < 0) {
                // 스위칭 횟수가 너무 많으면(6회 초과) 안정성을 위해 체크 스킵
                if (gen.switch_count > 6) continue;

                // 전압이 설정치보다 높은데 무효전력이 하한치 이하인 경우 (복귀 불가)
                if (buses[kf].v_mag >= gen.v_set && gen.q_gen <= gen.q_min) continue;
                // 전압이 설정치보다 낮은데 무효전력이 상한치 이상인 경우 (복귀 불가)
                if (buses[kf].v_mag <= gen.v_set && gen.q_gen >= gen.q_max) continue;

                // 한계에서 벗어날 수 있다면 PV 모선으로 복귀 시도
                gen.status = -gen.status + 2; 
                gen.switch_count++;
            }

            // 3. PV 모선 상태인 경우 전압 조정
            if (gen.status > 0) {
                if (nf != kf) {
                    // 원격 제어 모선인 경우, 전압 비율에 따라 발전기 모선 전압 조정
                    if (std::abs(gen.v_set - buses[kf].v_mag) > eps_gen) {
                        buses[nf].v_mag = buses[nf].v_mag * (gen.v_set / buses[kf].v_mag);
                    }
                }
                // 목표 전압으로 설정
                buses[kf].v_mag = gen.v_set;
            }

            // 4. 상세 결과 출력 (IPRINT > 0)
            if (iprint > 0) {
                printf("TYPE:%d SW:%d BUS:%d REM:%d QG:%.3f QL:%.3f QU:%.3f XQ:%.3f VK:%.3f VS:%.3f\n",
                    gen.status, gen.switch_count, buses[nf].id, buses[kf].id,
                    gen.q_gen, gen.q_min, gen.q_max, xq_bus[nf], buses[kf].v_mag, gen.v_set);
            }
        }
    }

    void psGens::scaleGeneration(
        const std::string& inputPath,
        std::vector<Gen>& generators,
        const std::vector<Bus>& buses,
        double bmva,
        int iprint) 
    {
        std::ifstream file(inputPath);
        if (!file.is_open()) return;

        if (iprint > 0) {
            std::cout << "SUBROUTINE GENRAT (Scaling Generation Output)\n";
            std::cout << "--------------------------------------------------------------------------------\n";
            std::cout << " PGEN OLD  PGEN NEW  QGEN OLD  QGEN NEW   AREA  P-RATIO  Q-RATIO  FROM   TO\n";
            std::cout << "--------------------------------------------------------------------------------\n";
        }

        std::string line;
        while (std::getline(file, line)) {
            if (line.length() < 10) continue;

            // 1. 데이터 파싱 (FORMAT: I4, 3X, F7.5, F7.5, I4, I4)
            int area_id = std::stoi(line.substr(0, 4));
            if (area_id == 9999) break; // 종료 플래그

            double p_ratio = std::stod(line.substr(7, 7));
            double q_ratio = std::stod(line.substr(14, 7));
            int from_bus = std::stoi(line.substr(21, 4));
            int to_bus = std::stoi(line.substr(25, 4));

            // 기본값 처리
            if (p_ratio <= 0.0) p_ratio = 1.0;
            if (q_ratio <= 0.0) q_ratio = 1.0;

            ScaleResult res;

            // 2. 발전기 순회 및 조정
            for (auto& gen : generators) {
                const Bus& parent_bus = buses[gen.bus_idx];
                bool is_target = false;

                if (area_id != 0) {
                    // 지역 기반 필터링
                    if (parent_bus.area == area_id) is_target = true;
                } else {
                    // 모선 번호 범위 기반 필터링
                    if (parent_bus.id >= from_bus && parent_bus.id <= to_bus) is_target = true;
                }

                if (is_target) {
                    res.old_p += gen.p_gen;
                    res.old_q += gen.q_gen;

                    // 출력 조정
                    gen.p_gen *= p_ratio;
                    // IG(I) != 0 이면 PV/Swing 모선이므로 Q는 고정(보통 전압 제어 때문)
                    // Fortran 로직: IF(IG(I).EQ.0) GQ(I) = GQ(I) * QRATIO
                    if (gen.status == 0) { 
                        gen.q_gen *= q_ratio;
                    }

                    res.new_p += gen.p_gen;
                    res.new_q += gen.q_gen;
                }
            }

            // 3. 결과 출력
            if (iprint > 0) {
                std::cout << std::fixed << std::setprecision(2)
                          << std::setw(9) << res.old_p * bmva
                          << std::setw(10) << res.new_p * bmva
                          << std::setw(10) << res.old_q * bmva
                          << std::setw(10) << res.new_q * bmva
                          << std::setw(7) << area_id
                          << std::setprecision(5)
                          << std::setw(9) << p_ratio
                          << std::setw(9) << q_ratio
                          << std::setw(7) << from_bus
                          << std::setw(7) << to_bus << "\n";
            }
        }
    }
} // namespace Entity
} // namespace powerEngine
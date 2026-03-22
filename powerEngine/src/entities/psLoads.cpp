
#include <fstream>
#include <iomanip>
#include <string>
#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psLoads.hpp"

namespace powerEngine {
namespace Entity {
    void Load ::set_data(const std::string& line, Util::Tokenizer& tk)
    {
        
        tk.init(line, ',');

        tk.getAt(0, bus_id);
        tk.getAt(1, id);
        tk.getAt(2, status);
        tk.getAt(3, area);
        tk.getAt(4, zone);
        tk.getAt(5, pl);
        tk.getAt(6, ql);
        tk.getAt(7, ip);
        tk.getAt(8, iq);
        tk.getAt(9, yp);
        tk.getAt(10, yq);
        tk.getAt(11, owner);
        if (!id.empty() && id.front() == '\'') 
        {
            id.erase(0, 1);
            if (!id.empty() && id.back() == '\'') id.pop_back();
        }
    }
    
    // Load 구조체 내부에 추가
    
    std::complex<double> Load::getComplexLoad(double vm) const 
    {
        if (status == 0) return {0.0, 0.0};

        // P = Pl + Ip*V + Yp*V^2
        double p_total = pl + (ip * vm) + (yp * vm * vm);
        // Q = Ql + Iq*V + Yq*V^2
        double q_total = ql + (iq * vm) + (yq * vm * vm);

        return {p_total, q_total};
    }

    void psLoads::addLoad(const std::string& line, Util::Tokenizer& tk) 
    {
        Load ld;
        ld.set_data(line, tk);
        m_loads.push_back(ld);
    }

    void psLoads::linkBuses(const psBuses& busMgr) 
    {
        for (auto& ld : m_loads) {
            // 모든 로딩이 끝난 후이므로 안전하게 검색 가능
            ld.bus_idx = busMgr.toInternal(ld.bus_id);
            
            if (ld.bus_idx == -1) {
                std::cerr << "[Error] Load Bus ID " << ld.bus_id << " not found!\n";
            }
        }
    }    
    void psLoads::scaleLoad(
        const std::string& inputPath,
        std::vector<Bus>& buses,
        double bmva,
        int iprint) 
    {
        std::ifstream file(inputPath);
        if (!file.is_open()) return;

        if (iprint > 0) {
            std::cout << "\nSUBROUTINE LDRAT (Scaling Load Demands)\n";
            std::cout << "--------------------------------------------------------------------------------\n";
            std::cout << " PLOAD OLD  PLOAD NEW  QLOAD OLD  QLOAD NEW   AREA  P-RATIO  Q-RATIO  FROM   TO\n";
            std::cout << "--------------------------------------------------------------------------------\n";
        }

        std::string line;
        while (std::getline(file, line)) {
            if (line.length() < 10) continue;

            // 1. 데이터 파싱 (FORMAT: I4, 3X, F7.5, F7.5, I4, I4)
            // Fortran의 고정 폭 읽기를 처리합니다.
            try {
                int area_id = std::stoi(line.substr(0, 4));
                if (area_id == 9999) break;

                double p_ratio = std::stod(line.substr(7, 7));
                double q_ratio = std::stod(line.substr(14, 7));
                int from_bus = (line.length() >= 25) ? std::stoi(line.substr(21, 4)) : 0;
                int to_bus   = (line.length() >= 29) ? std::stoi(line.substr(25, 4)) : 0;

                // 비율 기본값 처리 (0 이하일 경우 1.0으로 유지)
                if (p_ratio <= 0.0) p_ratio = 1.0;
                if (q_ratio <= 0.0) q_ratio = 1.0;

                if (p_ratio == 1.0 && q_ratio == 1.0) {
                    if (iprint > 0) std::cout << "*** MW NOR MVAR LOAD RATIO SPECIFIED ***\n";
                    continue;
                }

                ScaleResult res;

                // 2. 부하 조정 루프 (모든 모선 순회)
                for (auto& bus : buses) {
                    bool is_target = false;

                    if (area_id != 0) {
                        // 지역 ID 기준 필터링
                        if (bus.area == area_id) is_target = true;
                    } else {
                        // 모선 번호 범위 기준 필터링
                        if (bus.id >= from_bus && bus.id <= to_bus) is_target = true;
                    }

                    if (is_target) {
                        res.old_p += bus.p_load;
                        res.old_q += bus.q_load;

                        // 부하 스케일링 적용
                        bus.p_load *= p_ratio;
                        bus.q_load *= q_ratio;

                        res.new_p += bus.p_load;
                        res.new_q += bus.q_load;
                    }
                }

                // 3. 결과 요약 출력 (BMVA 단위 환산)
                if (iprint > 0) {
                    std::cout << std::fixed << std::setprecision(2)
                              << std::setw(10) << res.old_p * bmva
                              << std::setw(11) << res.new_p * bmva
                              << std::setw(11) << res.old_q * bmva
                              << std::setw(11) << res.new_q * bmva
                              << std::setw(7) << area_id
                              << std::setprecision(5)
                              << std::setw(9) << p_ratio
                              << std::setw(9) << q_ratio
                              << std::setw(7) << from_bus
                              << std::setw(7) << to_bus << "\n";
                }

            } catch (...) {
                continue; // 파싱 에러 시 다음 줄로
            }
        }
    }
} // namespace Entity
} // namespace powerEngine
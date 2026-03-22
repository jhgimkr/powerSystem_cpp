
#include <fstream>
#include <iomanip>
#include "powerEngine/entities/psAreas.hpp"
#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psLines.hpp"
#include "powerEngine/entities/psGens.hpp"

namespace powerEngine {
namespace Entity {

    void Area::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');
        
        // 기본값 설정 (명세 기준)
        id = 0;
        slack_bus_id = 0;
        scheduled_exchange = 0.0;
        tolerance = 10.0;
        area_name = "            "; // 12 blanks

        tk.getAt(0, id);
        tk.getAt(1, slack_bus_id);
        tk.getAt(2, scheduled_exchange);
        tk.getAt(3, tolerance);
        
        if (tk.getSize() > 4) {
            tk.getAt(4, area_name);
            // 따옴표 제거 유틸리티 사용 (기존 로직)
            if (!area_name.empty() && area_name.front() == '\'') {
                area_name.erase(0, 1);
                if (!area_name.empty() && area_name.back() == '\'') area_name.pop_back();
            }
        }
    }
 
    void psAreas::addArea(const std::string& line, Util::Tokenizer& tk) 
    {
        Area ar;
        ar.set_data(line, tk);
        m_areas.push_back(ar);
    }
    void psAreas::linkBuses(const psBuses& busMgr) 
    {
        for (auto& ar : m_areas) {
            // 모든 로딩이 끝난 후이므로 안전하게 검색 가능
            ar.slack_bus_idx = busMgr.toInternal(ar.slack_bus_id);
            
            if (ar.slack_bus_idx == -1) {
                std::cerr << "[Error] Area Bus ID " << ar.slack_bus_id << " not found!\n";
            }
        }
    }
 
    bool psAreas::loadAreaData(
        const std::string& filePath,
        std::vector<Area>& areas,
        const std::vector<int>& inb_map,
        std::vector<struct Gen>& generators,
        double bmva,
        int slack_bus_idx,
        int& noar,
        int iprint) 
    {
        std::ifstream file(filePath);
        if (!file.is_open()) return false;

        if (iprint > 0) std::cout << "SUBROUTINE ARADAT (Reading Area Data)" << std::endl;

        std::string line;
        double sum_xchange = 0.0;
        noar = 0;

        while (std::getline(file, line) && line.length() >= 8) {
            // Fortran FORMAT(I4, I4, F6.0, F5.0, 36A1)에 따른 파싱
            int iar_no = std::stoi(line.substr(0, 4));
            if (iar_no == 9999) break; // 종료 조건

            int mach_id = std::stoi(line.substr(4, 4));
            double xchng = std::stod(line.substr(8, 6)) / bmva;
            double tol = std::stod(line.substr(14, 5)) / bmva;
            std::string name = line.substr(19, 36);

            // 범위 체크
            if (iar_no <= 0 || iar_no >= 40) {
                std::cerr << "AREA NUMBER OUT OF RANGE: " << iar_no << std::endl;
                continue;
            }

            if (mach_id < 0 || mach_id > 9998) {
                std::cerr << "ERROR: SLACK BUS NO. OUT OF RANGE" << std::endl;
                continue;
            }

            // Area 객체 초기화 및 할당
            if (iar_no > (int)areas.size()) areas.resize(iar_no);
            
            Area& area = areas[iar_no - 1];
            area.id = iar_no;
            
            // 기계 번호(Bus ID)를 내부 인덱스로 변환 (INB 역할)
            if (mach_id != 0) {
                area.slack_bus_idx = inb_map[mach_id]; 
            }

            if (xchng != 0.0) area.scheduled_exchange = xchng;
            
            // 허용 오차(Tolerance) 기본값 설정
            area.tolerance = (tol != 0.0) ? tol : (0.05 / bmva);

            if (iar_no > noar) noar = iar_no;

            // ---------------------------------------------------------
            // 발전기 목록(MG)에 슬랙 발전기 추가 로직
            // ---------------------------------------------------------
            if (mach_id != 0) {
                bool exists = false;
                for (const auto& gen : generators) {
                    if (gen.bus_idx == area.slack_bus_idx) {
                        exists = true;
                        break;
                    }
                }
                if (!exists) {
                    // 신규 발전기(슬랙용) 추가 (IG=0, P=0, Q=0 로직)
                //    generators.push_back({area.slack_bus_idx, area.slack_bus_idx, 0, 0, 0.0, 0.0, 0.0, 1.0});
                }
            }
        }

        // 3. 교환 전력 합계 검증 (SUM = 0?)
        for (int i = 0; i < noar; ++i) {
            sum_xchange += areas[i].scheduled_exchange;
        }

        if (std::abs(sum_xchange) >= 0.005) {
            // 계통 전체 슬랙 모선이 속한 지역을 찾아 오차 보정
            // NSW(전체 시스템 슬랙)의 지역 번호를 가져와 보정
            // 여기서는 단순화를 위해 areas[0] 혹은 특정 규칙 적용 가능
            int iar_swing = 0; // 예시 인덱스
            areas[iar_swing].scheduled_exchange -= sum_xchange;

            if (iprint > 0) {
                printf("WARNING: AREA INTERCHANGE SUM DOES NOT ADD TO ZERO\n");
                printf("AREA %d HAD %.2f MW ADDED TO ITS INTERCHANGE\n", iar_swing + 1, -sum_xchange * bmva);
            }
        }

        return true;
    }


    void psAreas::adjustAreaInterchange(
        std::vector<Area>& areas,
        const std::vector<Bus>& buses,
        const std::vector<Line>& lines,
        std::vector<Gen>& generators,
        double bmva, int iprint) 
    {
        if (iprint > 0) std::cout << "SUBROUTINE ADJARA (Area Interchange Check)" << std::endl;

        // 1. 실제 교환 전력 초기화 (XCHACT = 0)
        for (auto& area : areas) area.actual_exchange = 0.0;

        // 2. 선로별 조류 계산 및 지역 간 교환 합산
        for (const auto& line : lines) {
            if (line.status < 0) continue; // Out of service

            int nf = line.from_bus_id;
            int nt = line.to_bus_id;

            // 동일 지역 내부 선로면 스킵 (Inter-area tie-line만 계산)
            if (buses[nf].area == buses[nt].area) continue;

            double ang = buses[nf].v_ang - buses[nt].v_ang;
            double vf = buses[nf].v_mag;
            double vt = buses[nt].v_mag;

            /*/ 변압기 탭 및 위상각 보정 (IL(I)/10 로직)
            if (line.isTransformer) {
                ang -= line.phase_shift;
                vf /= line.tap;
            }
            */
            double cs = std::cos(ang);
            double sn = std::sin(ang);
            double a2 = vf * vt;
            double a3 = a2 * sn;
            a2 = a2 * cs;

            // 선로 양단 유효전력 계산 (P = G*V^2 - G*V1*V2*cos + B*V1*V2*sin)
            double p_from = (vf * vf - a2) * line.g + a3 * line.b;
            double p_to   = (vt * vt - a2) * line.g - a3 * line.b;

            // 소유권(MRATG1 < 0)에 따른 방향 결정 및 합산
            int area_f = buses[nf].area - 1; // 0-based index
            int area_t = buses[nt].area - 1;

            if (line.normal_rating >= 0) {
                areas[area_t].actual_exchange -= p_from;
                areas[area_f].actual_exchange += p_from;
            } else {
                areas[area_f].actual_exchange -= p_to;
                areas[area_t].actual_exchange += p_to;
            }
        }

        // 3. 스케줄 오차 확인 및 발전기 출력 조정 (GP = GP + X)
        bool needs_adjustment = false;
        for (const auto& area : areas) {
            if (std::abs(area.scheduled_exchange - area.actual_exchange) > area.tolerance) {
                needs_adjustment = true;
                break;
            }
        }

        if (needs_adjustment) {
            for (auto& area : areas) {
                double diff = area.scheduled_exchange - area.actual_exchange;
                // 해당 지역의 보정용 발전기(MACHNO)를 찾아 출력 변경
                for (auto& gen : generators) {
                    if (buses[gen.bus_idx].id == area.slack_bus_idx) {
                        gen.p_gen += diff;
                        break;
                    }
                }
            }
        }

        // 4. 결과 출력
        std::cout << "\nAREA INTERCHANGE RESULTS (MW)\n";
        std::cout << " NO.   SCHED.    ACTUAL    DIFF.\n";
        std::cout << " ----  --------  --------  --------\n";
        for (size_t i = 0; i < areas.size(); ++i) {
            double sch = areas[i].scheduled_exchange * bmva;
            double act = areas[i].actual_exchange * bmva;
            printf(" %2zu  %8.1f  %8.1f  %8.1f\n", i + 1, sch, act, sch - act);
        }
    }
} // namespace Entity
} // namespace powerEngine
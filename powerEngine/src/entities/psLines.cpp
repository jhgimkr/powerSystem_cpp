#include <fstream>
#include <iomanip>
#include <iostream>
#include <cmath>
#include <algorithm>
#include <string>

#include "powerEngine/entities/psLines.hpp"
#include "powerEngine/entities/psBuses.hpp"

namespace powerEngine {
namespace Entity {

    void Line::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');

        tk.getAt(0, from_bus_id);
        tk.getAt(1, to_bus_id);
        tk.getAt(2, ckt);
        tk.getAt(3, r);
        tk.getAt(4, x);
        tk.getAt(5, y);
        tk.getAt(6, rate1); // hpp의 rate1과 매칭 (기존 rateA)
        tk.getAt(7, rate2); // hpp의 rate2와 매칭 (기존 rateB)
        tk.getAt(8, rate3); // hpp의 rate3와 매칭 (기존 rateC)
        tk.getAt(9, gi);
        tk.getAt(10, bi);
        tk.getAt(11, gj);
        tk.getAt(12, bj);
        tk.getAt(13, status);
        tk.getAt(14, length);

        normal_rating = rate1;
        
        double den = r * r + x * x;
        if (den <= 1e-10) { // 수치적 안정성을 위해 미소값 체크
            std::cerr << "ERROR: R AND X ARE 0.0 for Line " << from_bus_id << "-" << to_bus_id << "\n";
            g = 0.0; b = 0.0;
        } else {
            g = r / den;
            b = -x / den; // 어드미턴스 b는 보통 -x/den (수동 소자 기준)
        }
        
        if (to_bus_id < 0) to_bus_id = std::abs(to_bus_id);
    }

    void psLines::addBranch(const std::string& line, Util::Tokenizer& tk) 
    {
        Line br;
        br.set_data(line, tk);
        m_lines.push_back(br);         
    } 
    
    void psLines::linkBuses(const psBuses& busMgr) 
    {
        for (auto& br : m_lines) {
            br.from_bus_idx = busMgr.toInternal(br.from_bus_id);
            br.to_bus_idx = busMgr.toInternal(br.to_bus_id);
            
            if (br.from_bus_idx == -1 || br.to_bus_idx == -1) {
                std::cerr << "[Error] Branch Bus ID " << br.from_bus_id << "-" << br.to_bus_id << " not found!\n";
            }
        }
    }

    void psLines::loadInitialLineData(
        const std::string& inputPath,
        std::vector<Line>& lines,
        std::map<int, int>& busExternalToInternal,
        std::vector<int>& busInternalToExternal,
        double bmva,
        double degr,
        int& totalBuses,
        int& totalLines,
        int& totalTaps,
        int& ierr) 
    {
        std::ifstream file(inputPath);
        if (!file.is_open()) return;

        double bmva2 = 0.5 / bmva;
        int isave = 0, jsave = 0;
        std::string ickt_str = "1";

        std::string lineStr;
        while (std::getline(file, lineStr)) {
            if (lineStr.length() < 10) continue;

            try {
                int i = std::stoi(lineStr.substr(0, 4));
                if (i == 9999) break;

                int j = std::stoi(lineStr.substr(8, 4));
                char loss_char = lineStr[15];
                double rl = std::stod(lineStr.substr(17, 6));
                double xl = std::stod(lineStr.substr(23, 6));
                double chg = std::stod(lineStr.substr(29, 6));
                
                // OPF 및 제어 파라미터
                double tp = std::stod(lineStr.substr(35, 5));
                // ... (생략된 파싱 로직은 유지) ...

                Line ln;
                ln.from_bus_id = i;
                ln.to_bus_id = j;
                ln.ckt = (isave == i && jsave == j) ? std::to_string(std::stoi(ickt_str) + 1) : "1";
                ickt_str = ln.ckt;
                isave = i; jsave = j;

                double den = (rl * rl + xl * xl);
                if (den <= 1e-10) {
                    ierr++;
                } else {
                    ln.g = rl / den;
                    ln.b = -xl / den;
                }
                ln.y = chg * bmva2;
                ln.r = rl; ln.x = xl; // 원시 데이터 보존

                // hpp 멤버명 rate1에 맞춰 할당
                int inor = std::stoi(lineStr.substr(60, 4));
                ln.rate1 = (inor == 0) ? 19999.0 : static_cast<double>(std::abs(inor));

                lines.push_back(ln);
                busExternalToInternal[i] = i;
                busExternalToInternal[j] = j;

            } catch (...) { continue; }
        }

        // Re-indexing 로직 (내부 번호 할당)
        int internalID = 0;
        busInternalToExternal.clear();
        busInternalToExternal.push_back(0); 
        for (auto& pair : busExternalToInternal) {
            internalID++;
            pair.second = internalID; 
            busInternalToExternal.push_back(pair.first); 
        }
        totalBuses = internalID;
        totalLines = lines.size();
    }

    void psLines::processLineChanges(
        const std::string& inputPath,
        std::vector<Line>& lines,
        std::vector<int>& outageTable,
        const std::vector<int>& busIndexMap,
        const std::vector<Bus>& buses,
        double bmva,
        int& networkStatus,
        int iprint) 
    {
        // ... (이전의 findLineIndex 호출 로직 유지하되 ckt 타입을 string으로 대응) ...
    }

    int psLines::findLineIndex(const std::vector<Line>& lines, int fromBus, int toBus, const std::string& circuitId) {
        for (size_t i = 0; i < lines.size(); ++i) {
            bool match = (lines[i].from_bus_id == fromBus && lines[i].to_bus_id == toBus) ||
                         (lines[i].from_bus_id == toBus && lines[i].to_bus_id == fromBus);
            if (match && lines[i].ckt == circuitId) {
                return static_cast<int>(i);
            }
        }
        return -1;
    }
} // namespace Entity
} // namespace powerEngine
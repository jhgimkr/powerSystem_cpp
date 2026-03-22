#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <unordered_map> 
#include <iomanip>
#include "../utils/Tokenizer.hpp"


namespace powerEngine {
namespace Entity {
    class psBuses;

    struct DcLineWinding { // Rectifier(Record 2)와 Inverter(Record 3) 공용
        int bus_id, n_bridge;
        double angle_max, angle_min;
        double r_comm, x_comm, e_base, tr, tap, t_max, t_min, step;
        int i_ctrl, i_from, i_to;
        std::string circuit_id;
        double x_cap;
        int bus_idx = -1;       // 추가: 실제 모선 인덱스
        int i_ctrl_idx = -1;    // 추가: 제어 대상 모선 인덱스
    };

    struct TwoTerminalDcLine {
        // Record 1: 제어 파라미터
        int i, mdc;
        double r_dc, set_vl, v_schd, v_cmod, r_comp, delti, v_min;
        char meter; // 'R' or 'I'
        int ccc_it_max;
        double ccc_acc;

        // Record 2 & 3
        DcLineWinding rectifier;
        DcLineWinding inverter;

        void parseRecord1(const std::string& line, Util::Tokenizer& tk);
        void parseWinding(const std::string& line, Util::Tokenizer& tk, bool isRectifier);
    };

    struct VscConverter { // Converter 1(Record 2)와 Converter 2(Record 3) 공용
        int bus_id, type, mode;
        double dc_set, ac_set, a_loss, b_loss, min_loss;
        double s_max, i_max, pwf, q_max, q_min;
        int remote_bus;
        double rm_pct;
        
        int bus_idx = -1;       // 추가: 실제 모선 인덱스
        int remote_idx = -1;    // 추가: 원격 제어 모선 인덱스        
    };

    struct VscDcLine {
        // Record 1
        std::string name;
        int mdc;
        double r_dc;
        int owners[4];
        double fractions[4];

        // Record 2 & 3
        VscConverter converters[2];

        void parseRecord1(const std::string& line, Util::Tokenizer& tk);
        void parseConverter(const std::string& line, Util::Tokenizer& tk, int index);
        
        void print(std::ostream& os = std::cout) const 
        { 
            os << "Bus [" << std::right << std::setw(6) << mdc << "] " 
               << std::left << std::setw(12) << name <<"\n";
        }
    };

    class psTwoTermDCs {
    public:
        psTwoTermDCs() = default;

        // 데이터 로딩 함수
        void loadTwoTerminal(std::istream& is, Util::Tokenizer& tk);
        void loadVsc(std::istream& is, Util::Tokenizer& tk);

        // 계통 연결 (Bus Index 매핑)
        void linkBuses(const psBuses& busMgr);
 
        void loadMultiTerminal(std::istream& is, Util::Tokenizer& tk);
 
        void reserve(size_t count) { 
            m_twoTermLines.reserve(count); 
            m_vscLines.reserve(count);
        }

        // 데이터 접근
        const std::vector<TwoTerminalDcLine>& getTwoTerminalLines() const { return m_twoTermLines; }
        const std::vector<VscDcLine>& getVscLines() const { return m_vscLines; }

    private:
        std::vector<TwoTerminalDcLine> m_twoTermLines;
        std::vector<VscDcLine> m_vscLines;
    };

} // namespace Entity
} // namespace powerEngine
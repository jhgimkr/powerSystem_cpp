#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <complex>
#include <iomanip>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    class psBuses;
    
    // 1. 컨버터 레코드 (Record 2)
    struct MtdcConverter {
        int ib, n;
        double ang_max, ang_min, rc, xc, e_base, tr, tap, tp_max, tp_min, t_stp;
        double set_vl, dcpf, marg;
        int cnv_cod; // Positive/Negative pole
        int ib_idx = -1; // AC Bus internal index
    };

    // 2. DC 모선 레코드 (Record 3)
    struct MtdcBus {
        int idc, ib, ia, zone;
        std::string name;
        int idc2;
        double r_grnd;
        int owner;
    };

    // 3. DC 링크 레코드 (Record 4)
    struct MtdcLink {
        int idc, jdc;
        std::string dcckt;
        double r_dc, l_dc;
        bool is_metered_j = false;
    };

    // 4. MTDC 부모 구조체 (Record 1)
    struct MultiTerminalDcLine {
        int i, n_conv, n_dcbs, n_dcln, mdc;
        int v_conv, v_convn;
        
        std::vector<MtdcConverter> converters;
        std::vector<MtdcBus> dc_buses;
        std::vector<MtdcLink> dc_links;

        void parseRecord1(const std::string& line, Util::Tokenizer& tk);
        void addConverter(const std::string& line, Util::Tokenizer& tk);
        void addDcBus(const std::string& line, Util::Tokenizer& tk);
        void addDcLink(const std::string& line, Util::Tokenizer& tk);
        void print(std::ostream& os = std::cout) const 
        { 
            os << "FACTS [" << std::right << std::setw(6) << i << "] " 
           << std::left << std::setw(12) << n_conv << "\n";   
        }
    };

     class psMultiTermDCs {
    public:
        psMultiTermDCs() = default;

        // 계통 연결 (Bus Index 매핑)
        void linkBuses(const psBuses& busMgr);
 
        void loadMultiTerminal(std::istream& is, Util::Tokenizer& tk);
 
        void reserve(size_t count) { m_multiTermDcLines.reserve(count); }

        // 데이터 접근
        const std::vector<MultiTerminalDcLine>& getTwoTerminalLines() const { return m_multiTermDcLines; }


    private:
        std::vector<MultiTerminalDcLine> m_multiTermDcLines;
    };   
} // namespace Entity
} // namespace powerEngine
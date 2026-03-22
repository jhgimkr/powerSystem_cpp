#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psMultiTermDCs.hpp"
#include "powerEngine/entities/psTwoTermDCs.hpp"

namespace powerEngine {
namespace Entity {
    void TwoTerminalDcLine::parseRecord1(const std::string& line, Util::Tokenizer& tk) {
        tk.init(line, ',');
        int n = tk.getSize();
        
        if (n > 0) tk.getAt(0, i);
        if (n > 1) tk.getAt(1, mdc);
        if (n > 2) tk.getAt(2, r_dc);
        if (n > 3) tk.getAt(3, set_vl);
        if (n > 4) tk.getAt(4, v_schd);
        if (n > 5) tk.getAt(5, v_cmod);
        if (n > 6) tk.getAt(6, r_comp);
        if (n > 7) tk.getAt(7, delti);
        
        if (n > 8) {
            std::string mStr;
            tk.getAt(8, mStr);
            // 따옴표 제거 후 첫 글자 추출
            if (!mStr.empty() && mStr.front() == '\'') mStr.erase(0, 1);
            meter = mStr.empty() ? 'I' : mStr[0]; 
        }
        
        if (n > 9) tk.getAt(9, v_min);
        if (n > 10) tk.getAt(10, ccc_it_max);
        if (n > 11) tk.getAt(11, ccc_acc);
    }

    void TwoTerminalDcLine::parseWinding(const std::string& line, Util::Tokenizer& tk, bool isRectifier) {
        tk.init(line, ',');
        int n = tk.getSize();
        DcLineWinding& w = isRectifier ? rectifier : inverter;

        if (n > 0) tk.getAt(0, w.bus_id);
        if (n > 1) tk.getAt(1, w.n_bridge);
        if (n > 2) tk.getAt(2, w.angle_max);
        if (n > 3) tk.getAt(3, w.angle_min);
        if (n > 4) tk.getAt(4, w.r_comm);
        if (n > 5) tk.getAt(5, w.x_comm);
        if (n > 6) tk.getAt(6, w.e_base);
        if (n > 7) tk.getAt(7, w.tr);
        if (n > 8) tk.getAt(8, w.tap);
        if (n > 9) tk.getAt(9, w.t_max);
        if (n > 10) tk.getAt(10, w.t_min);
        if (n > 11) tk.getAt(11, w.step);
        if (n > 12) tk.getAt(12, w.i_ctrl);
        if (n > 13) tk.getAt(13, w.i_from);
        if (n > 14) tk.getAt(14, w.i_to);
        if (n > 15) tk.getAt(15, w.circuit_id);
        if (n > 16) tk.getAt(16, w.x_cap);
    }
    void VscDcLine::parseRecord1(const std::string& line, Util::Tokenizer& tk) {
        tk.init(line, ',');
        int n = tk.getSize();

        if (n > 0) {
            tk.getAt(0, name);
            if (!name.empty() && name.front() == '\'') {
                name.erase(0, 1);
                if (!name.empty() && name.back() == '\'') name.pop_back();
            }
        }
        if (n > 1) tk.getAt(1, mdc);
        if (n > 2) tk.getAt(2, r_dc);

        // 소유권 파싱 (최대 4개 세트)
        for (int j = 0; j < 4; ++j) {
            int oIdx = 3 + (j * 2);
            int fIdx = 4 + (j * 2);
            if (n > oIdx) tk.getAt(oIdx, owners[j]);
            if (n > fIdx) tk.getAt(fIdx, fractions[j]);
        }
    }

    void VscDcLine::parseConverter(const std::string& line, Util::Tokenizer& tk, int index) {
        if (index < 0 || index > 1) return;

        tk.init(line, ',');
        int n = tk.getSize();
        VscConverter& conv = converters[index];

        // 필수 및 주요 필드 (명세 순서대로)
        if (n > 0) tk.getAt(0, conv.bus_id);
        if (n > 1) tk.getAt(1, conv.type);
        if (n > 2) tk.getAt(2, conv.mode);
        if (n > 3) tk.getAt(3, conv.dc_set);
        if (n > 4) tk.getAt(4, conv.ac_set);
        
        // 손실 계수 및 정격
        if (n > 5) tk.getAt(5, conv.a_loss);
        if (n > 6) tk.getAt(6, conv.b_loss);
        if (n > 7) tk.getAt(7, conv.min_loss);
        if (n > 8) tk.getAt(8, conv.s_max);
        if (n > 9) tk.getAt(9, conv.i_max);
        
        // 제어 파라미터
        if (n > 10) tk.getAt(10, conv.pwf);
        if (n > 11) tk.getAt(11, conv.q_max);
        if (n > 12) tk.getAt(12, conv.q_min);
        
        // 원격 제어 모선 및 분담률
        if (n > 13) tk.getAt(13, conv.remote_bus);
        if (n > 14) tk.getAt(14, conv.rm_pct);
    }

    void psTwoTermDCs::linkBuses(const psBuses& busMgr) {
        // 1. Two-terminal DC (LCC) 링크
        for (auto& dc : m_twoTermLines) {
            // Rectifier 측 모선 연결
            dc.rectifier.bus_idx = busMgr.toInternal(dc.rectifier.bus_id);
            if (dc.rectifier.bus_idx == -1) {
                std::cerr << "[Error] Two-term DC " << dc.i 
                        << " Rectifier Bus " << dc.rectifier.bus_id << " not found.\n";
            }

            // Inverter 측 모선 연결
            dc.inverter.bus_idx = busMgr.toInternal(dc.inverter.bus_id);
            if (dc.inverter.bus_idx == -1) {
                std::cerr << "[Error] Two-term DC " << dc.i 
                        << " Inverter Bus " << dc.inverter.bus_id << " not found.\n";
            }
            
            // 제어 모선(ICR, ICI)이 지정된 경우 해당 인덱스도 매핑
            if (dc.rectifier.i_ctrl > 0) {
                dc.rectifier.i_ctrl_idx = busMgr.toInternal(dc.rectifier.i_ctrl);
            }
            if (dc.inverter.i_ctrl > 0) {
                dc.inverter.i_ctrl_idx = busMgr.toInternal(dc.inverter.i_ctrl);
            }
        }

        // 2. VSC DC 링크
        for (auto& vsc : m_vscLines) {
            for (int j = 0; j < 2; ++j) {
                auto& conv = vsc.converters[j];
                conv.bus_idx = busMgr.toInternal(conv.bus_id);
                
                if (conv.bus_idx == -1) {
                    std::cerr << "[Error] VSC DC '" << vsc.name 
                            << "' Converter " << (j + 1) << " Bus " << conv.bus_id << " not found.\n";
                }

                // 원격 제어 모선(REMOT) 매핑
                if (conv.remote_bus > 0) {
                    conv.remote_idx = busMgr.toInternal(conv.remote_bus);
                }
            }
        }
    }
} // namespace Entity
} // namespace powerEngine

#include "powerEngine/entities/psSwShunts.hpp"
#include "powerEngine/entities/psBuses.hpp"


namespace powerEngine {
namespace Entity {
    void SwShunt::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');
        int nTok = tk.getSize();

        // 기본값 설정
        modsw = 1; vswhi = 1.0; vswlo = 1.0; swrem = 0; 
        rmpct = 100.0; rmidnt = ""; binit = 0.0;
        blocks.clear();

        if (nTok > 0) tk.getAt(0, bus_id);
        if (nTok > 1) tk.getAt(1, modsw);
        if (nTok > 2) tk.getAt(2, vswhi);
        if (nTok > 3) tk.getAt(3, vswlo);
        if (nTok > 4) tk.getAt(4, swrem);
        if (nTok > 5) tk.getAt(5, rmpct);
        
        if (nTok > 6) {
            tk.getAt(6, rmidnt);
            // 따옴표 제거 로직
            if (!rmidnt.empty() && rmidnt.front() == '\'') {
                rmidnt.erase(0, 1);
                if (!rmidnt.empty() && rmidnt.back() == '\'') rmidnt.pop_back();
            }
        }
        
        if (nTok > 7) tk.getAt(7, binit);

        // 8번째 토큰(index 8)부터 N1, B1, N2, B2... 시작
        for (int j = 8; j < nTok; j += 2) {
            int steps = 0;
            double b_val = 0.0;
            
            tk.getAt(j, steps);
            if (nTok > j + 1) tk.getAt(j + 1, b_val);

            // Ni 또는 Bi가 0이면 데이터 끝
            if (steps == 0 || b_val == 0.0) break;
            
            blocks.push_back({steps, b_val});
            if (blocks.size() >= 8) break; // 최대 8개 블록 제한
        }
    }
    
    void psSwShunts::addSwitchedShunt(const std::string& line, Util::Tokenizer& tk)
    {
        SwShunt shunt;
        shunt.set_data(line, tk);
         m_shunts.push_back(shunt);
    }  
    void psSwShunts::linkBuses(const psBuses& busMgr)
    {
        for (auto& shunt : m_shunts) {
            // 모든 로딩이 끝난 후이므로 안전하게 검색 가능
            shunt.bus_idx = busMgr.toInternal(shunt.bus_id);
            
            if (shunt.bus_idx == -1) {
                std::cerr << "[Error] Generator Bus ID " << shunt.bus_id << " not found!\n";
            }
        }
    }
} // namespace Entity
} // namespace powerEngine
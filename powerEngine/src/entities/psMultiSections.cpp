
#include <fstream>
#include <iomanip>
#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psMultiSections.hpp"

namespace powerEngine {
namespace Entity {
    void MultisectionLine::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');
        int nTok = tk.getSize();
        dummy_buses.clear();

        if (nTok > 0) tk.getAt(0, i);
        
        if (nTok > 1) {
            int j_val;
            tk.getAt(1, j_val);
            if (j_val < 0) {
                j = -j_val;
                is_metered_j = true;
            } else {
                j = j_val;
                is_metered_j = false;
            }
        }

        if (nTok > 2) {
            tk.getAt(2, id);
            // 따옴표 제거
            if (!id.empty() && id.front() == '\'') {
                id.erase(0, 1);
                if (!id.empty() && id.back() == '\'') id.pop_back();
            }
        }

        // 4번째 토큰(index 3)부터는 모두 더미 모선 번호
        for (int k = 3; k < nTok; ++k) 
        {
            int dummy_id;
            if (tk.getAt(k, dummy_id) && dummy_id != 0) 
            {
                dummy_buses.push_back(dummy_id);
            }
        }
    }
} // namespace Entity
} // namespace powerEngine
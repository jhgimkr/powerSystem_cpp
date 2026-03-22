
#include "powerEngine/entities/psZones.hpp"

namespace powerEngine {
namespace Entity {
    void Zone::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');
        int nTok = tk.getSize();
        
        // 기본값: 12개의 공백
        zo_name = "            ";

        if (nTok > 0) tk.getAt(0, id);
        if (nTok > 1) {
            tk.getAt(1, zo_name);
            // 따옴표 제거 로직
            if (!zo_name.empty() && zo_name.front() == '\'') {
                zo_name.erase(0, 1);
                if (!zo_name.empty() && zo_name.back() == '\'') zo_name.pop_back();
            }
        }
    }
    
    void psZones::addZone(const std::string& line, Util::Tokenizer& tk)
    {
        Zone zn;
        zn.set_data(line, tk);
        m_zones.emplace(zn.id, zn);
    }  
    
    void psZones::linkBuses(const psBuses& busMgr)
    {

    }
} // namespace Entity
} // namespace powerEngine
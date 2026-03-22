
#include "powerEngine/entities/psOwners.hpp"


namespace powerEngine {
namespace Entity {
    void Owner::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');
        int nTok = tk.getSize();
        
        // 기본값: 12개의 공백
        ow_name = "            ";

        if (nTok > 0) tk.getAt(0, id);
        if (nTok > 1) {
            tk.getAt(1, ow_name);
            // 따옴표 제거
            if (!ow_name.empty() && ow_name.front() == '\'') {
                ow_name.erase(0, 1);
                if (!ow_name.empty() && ow_name.back() == '\'') ow_name.pop_back();
            }
        }
    }
    
    void psOwners::addOwner(const std::string& line, Util::Tokenizer& tk)
    {
        Owner ow;
        ow.set_data(line, tk);
        m_owners.emplace(ow.id, ow);
    }
    
    void psOwners::linkBuses(const psBuses& busMgr)
    {

    }

} // namespace Entity
} // namespace powerEngine
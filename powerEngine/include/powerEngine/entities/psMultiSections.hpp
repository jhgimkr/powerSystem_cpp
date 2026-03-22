
#include <fstream>
#include <iomanip>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    class psBuses;

    struct MultisectionLine {
        int i, j;                       // 양 끝단 모선 번호
        bool is_metered_j = false;
        std::string id;                 // '&'로 시작하는 식별자
        std::vector<int> dummy_buses;   // 중간 더미 모선 리스트

        void set_data(const std::string& line, Util::Tokenizer& tk);
        void print(std::ostream& os = std::cout) const 
        { 
            os << "FACTS [" << std::right << std::setw(6) << i << "] " 
                << std::left << std::setw(12) << j << "\n";   
        }
    };

    class psMultiSections {
    public:
        void load(std::istream& is, Util::Tokenizer& tk) {
            std::string line;
            while (std::getline(is, line)) {
                if (line.empty() || line.find('0') == 0) break;
                
                MultisectionLine msl;
                msl.set_data(line, tk);
                m_multisectionlines.push_back(std::move(msl));
            }
        }
        void reserve(size_t count) { m_multisectionlines.reserve(count); }
        const std::vector<MultisectionLine>& getLines() const { return m_multisectionlines; }

    private:
        std::vector<MultisectionLine> m_multisectionlines;
    };
} // namespace Entity
} // namespace powerEngine
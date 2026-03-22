#pragma once
#include <string>
#include <string_view>
#include <vector>

namespace powerEngine {
namespace Util {

    class Tokenizer {
    public:
        Tokenizer() = default;
        Tokenizer(std::string_view input, char delimiter);
        ~Tokenizer() = default;

        void init(std::string_view input, char delimiter);
        int getSize() const;

        // 반환 타입을 모두 bool로 변경
        bool getAt(int nIndex, std::string& str) const; 
        bool getAt(int nIndex, int& var) const;
        bool getAt(int nIndex, double& var) const;
        bool getAt(int nIndex, unsigned short& var) const;
        bool getAt(int nIndex, unsigned long& var) const;

        static std::string_view trimView(std::string_view s);
        static std::string trim(std::string_view s);

    private:
        std::vector<std::string_view> m_tokens;
    };
} // namespace Util
} // namespace powerEngine
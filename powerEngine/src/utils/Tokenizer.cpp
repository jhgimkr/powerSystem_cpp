
#include <algorithm>
#include <charconv> // std::from_chars (C++17 고성능 변환)
#include "powerEngine/utils/Tokenizer.hpp"

namespace powerEngine {
namespace Util {

    Tokenizer::Tokenizer(std::string_view input, char delimiter) {
        init(input, delimiter);
    }

    void Tokenizer::init(std::string_view input, char delimiter) {
        m_tokens.clear();
        if (input.empty()) return;

        // 대략적인 토큰 개수를 예약하여 vector 재할당 방지 (보통 10~20개 내외)
        if (m_tokens.capacity() == 0) m_tokens.reserve(20);

        size_t start = 0;
        size_t end = input.find(delimiter);

        while (end != std::string_view::npos) {
            m_tokens.push_back(trimView(input.substr(start, end - start)));
            start = end + 1;
            end = input.find(delimiter, start);
        }

        m_tokens.push_back(trimView(input.substr(start)));
    }

    int Tokenizer::getSize() const {
        return static_cast<int>(m_tokens.size());
    }

    bool Tokenizer::getAt(int nIndex, std::string& str) const {
        if (nIndex >= 0 && nIndex < getSize()) {
            str = std::string(m_tokens[nIndex]); // 이때 비로소 복사 발생
            return true;
        } else {
            str = "";
            return false;
        }
    }

    // 고성능 숫자 변환 (std::from_chars 이용)
    bool Tokenizer::getAt(int nIndex, int& var) const {
        if (nIndex >= 0 && nIndex < getSize() && !m_tokens[nIndex].empty()) {
            auto sv = m_tokens[nIndex];
            auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), var);
            if (ec == std::errc{}) {
                return true; // 에러 없이 성공적으로 변환됨
            }
        }
        var = 0;
        return false;
    }

    bool Tokenizer::getAt(int nIndex, double& var) const {
        if (nIndex >= 0 && nIndex < getSize() && !m_tokens[nIndex].empty()) {
            auto sv = m_tokens[nIndex];
            // Note: double용 from_chars는 일부 컴파일러에서 지원하지 않을 수 있음
            // 지원하지 않는 경우 기존 std::stod(std::string(sv)) 사용
            try {
                var = std::stod(std::string(sv));
                return true;
            } catch (...) { 
                var = 0.0; 
                return false;
            }
        }
        var = 0.0;
        return false;
    }

    bool Tokenizer::getAt(int nIndex, unsigned short& var) const {
        int temp = 0;
        if (getAt(nIndex, temp)) { // int 파싱 성공 시에만
            var = static_cast<unsigned short>(temp);
            return true;
        }
        var = 0;
        return false;
    }

    bool Tokenizer::getAt(int nIndex, unsigned long& var) const {
        if (nIndex >= 0 && nIndex < getSize() && !m_tokens[nIndex].empty()) {
            auto sv = m_tokens[nIndex];
            auto [ptr, ec] = std::from_chars(sv.data(), sv.data() + sv.size(), var);
            if (ec == std::errc{}) {
                return true;
            }
        }
        var = 0;
        return false;
    }

    std::string_view Tokenizer::trimView(std::string_view s) {
        auto start = s.find_first_not_of(" \t\n\r");
        if (start == std::string_view::npos) return "";
        auto end = s.find_last_not_of(" \t\n\r");
        return s.substr(start, end - start + 1);
    }

    // 💡 추가됨: string_view를 string으로 변환해서 반환하는 래퍼 함수
    std::string Tokenizer::trim(std::string_view s) {
        return std::string(trimView(s));
    }

} // namespace utils
} // namespace powerEngine
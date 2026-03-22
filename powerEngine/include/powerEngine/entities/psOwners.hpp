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

    struct Owner {
        int id;                  // Owner number
        std::string ow_name;    // Alphanumeric identifier

        void set_data(const std::string& line, Util::Tokenizer& tk);
        void print(std::ostream& os = std::cout) const 
        { 
           os << "Owner [" << std::right << std::setw(6) << id << "] " 
           << std::left << std::setw(12) << ow_name << "\n";    
        }
    };

    class psOwners {
    public:
        // 소유자 번호로 이름을 찾는 헬퍼 함수
        std::string getOwnerName(int ownerNum) const {
            auto it = m_owners.find(ownerNum);
            if (it != m_owners.end()) {
                return it->second.ow_name;
            }
            return "Unknown";
        }
        
        void reserve(size_t count) { m_owners.reserve(count); }
        const std::unordered_map<int, Owner>& getOwners() const { return m_owners; } 
        void addOwner(const std::string& line, Util::Tokenizer& tk);   
        void linkBuses(const psBuses& busMgr);  
    private:
        std::unordered_map<int, Owner> m_owners;
    };
} // namespace Entity
} // namespace powerEngine
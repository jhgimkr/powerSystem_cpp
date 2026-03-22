#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <unordered_map> 
#include <iomanip>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    struct Bus;
    class psBuses;

    struct Zone 
    {
        int id;                  // Zone number
        std::string zo_name;    // Alphanumeric identifier

        void set_data(const std::string& line, Util::Tokenizer& tk);
        void print(std::ostream& os = std::cout) const 
        { 
            os << "Bus [" << std::right << std::setw(6) << id << "] " 
               << std::left << std::setw(12) << zo_name << "\n";
        }
    };

    class psZones 
    {
    public:
        std::string getZoneName(int zoneNum) const {
            auto it = m_zones.find(zoneNum);
            if (it != m_zones.end()) {
                return it->second.zo_name;
            }
            return "Unknown Zone";
        }
        void reserve(size_t count) { m_zones.reserve(count); }
        const std::unordered_map<int, Zone>& getOwners() const { return m_zones; } 
        void addZone(const std::string& line, Util::Tokenizer& tk);   
        void linkBuses(const psBuses& busMgr);  
    private:
        std::unordered_map<int, Zone> m_zones;
    };
} // namespace Entity
} // namespace powerEngine
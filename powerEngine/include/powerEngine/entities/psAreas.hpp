#pragma once
#include <vector>
#include <string>
#include <cmath>
#include <iostream>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    class psBuses;

    struct Area {
        int id;                // Area number (Key)
        int slack_bus_id;           // Area slack bus number (ISW)
        int slack_bus_idx = -1;     // Area slack bus internal index
        double scheduled_exchange;  // Desired net interchange (MW)
        double tolerance;           // Tolerance bandwidth (MW)
        std::string area_name;         // Area name

        double actual_exchange;

        void set_data(const std::string& line, Util::Tokenizer& tk);
    };

    class psAreas {
    public:
        std::vector<Area> areas;
            // 서브루틴 ARADAT 역할 수행
        bool loadAreaData(
            const std::string& filePath,
            std::vector<Area>& areas,
            const std::vector<int>& inb_map, // INB(MACH) 맵핑용
            std::vector<struct Gen>& generators,
            double bmva,
            int slack_bus_idx, // NSW 관련
            int& noar,
            int iprint);

        // 서브루틴 ADJARA 역할 수행
        void adjustAreaInterchange(
            std::vector<Area>& areas,
            const std::vector<struct Bus>& buses,
            const std::vector<struct Line>& lines,
            std::vector<struct Gen>& generators,
            double bmva, int iprint);

        void reserve(size_t count) { m_areas.reserve(count); }
        const std::vector<Area>& getAreas() const { return m_areas; } 
        void addArea(const std::string& line, Util::Tokenizer& tk);   
        void linkBuses(const psBuses& busMgr);               
    private:
        std::vector<Area> m_areas;            
    };
} // namespace Entity
} // namespace powerEngine
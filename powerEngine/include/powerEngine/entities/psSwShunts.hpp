#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <fstream>
#include <iomanip>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    class psBuses;
    
    struct ShuntBlock {
        int n = 0;      // Number of steps (Ni)
        double b = 0.0; // Admittance increment (Bi, Mvar)

        void print(std::ostream& os = std::cout) const 
        {
            os << std::left << std::setw(6) << n 
               << std::left << std::setw(9) << std::fixed << std::setprecision(3)<< b ;
        }
    };

    struct SwShunt {
        int id;
        int bus_id;                  // Bus number
        int bus_idx = -1;         // Internal bus index
        int modsw;              // Control mode (0~5)
        double vswhi, vswlo;    // Voltage/Var limits
        int swrem;              // Remote bus number
        int swrem_idx = -1;     // Remote bus internal index
        double rmpct;           // Remote control percentage
        std::string rmidnt;     // VSC DC line name
        double binit;           // Initial admittance (Mvar)
        
        // 최대 8개의 블록 저장
        std::vector<ShuntBlock> blocks;

        void set_data(const std::string& line, Util::Tokenizer& tk);
        void print(std::ostream& os = std::cout) const 
        { 
            os << "Switch Shunt bus : " << std::right << std::setw(6) << bus_id
                << std::right << std::setw(6) << bus_idx 
                <<" mode : " <<  std::left << std::setw(6) << modsw 
                <<" voltage limit : " << std::left << std::setw(12) << vswhi 
                << std::left << std::setw(12) << vswlo 
                <<" remote control % :" << std::left << std::setw(6) << rmpct
                <<" control bus : "<< std::left << std::setw(6) << swrem
                <<"binit : " << std::left << std::setw(6) << binit;
            
                os << "\n";      
        }
    };

    class psSwShunts 
    {
    public:
        void reserve(size_t count) { m_shunts.reserve(count); }
        const std::vector<SwShunt>& getSwitchedShunts() const { return m_shunts; }
        void addSwitchedShunt(const std::string& line, Util::Tokenizer& tk);  
        void linkBuses(const psBuses& busMgr);

    private:
        std::vector<SwShunt> m_shunts;
    };
} // namespace Entity
} // namespace powerEngine
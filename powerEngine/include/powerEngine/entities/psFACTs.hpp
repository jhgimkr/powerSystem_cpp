#pragma once

#include <vector>
#include <string>
#include <cmath>
#include <iostream>
#include <iomanip>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    class psBuses;

    struct FACTs {
        int n;              // Device number
        int i, j;           // Sending end (I) and Terminal end (J) bus numbers
        int i_idx = -1;     // Internal index for bus I
        int j_idx = -1;     // Internal index for bus J (0 if STATCOM)
        
        int mode;           // Control mode (0-8)
        double p_des, q_des; // Desired P and Q (MW, Mvar)
        double v_set;       // Voltage setpoint (pu)
        double sh_mx;       // Max shunt current (MVA)
        double tr_mx;       // Max bridge power transfer (MW)
        double vt_mn, vt_mx; // Terminal bus voltage limits (pu)
        double vs_mx;       // Max series voltage (pu)
        double i_mx;        // Max series current (MVA)
        double lin_x;       // Dummy series reactance (pu)
        double rm_pct;      // Voltage control percentage
        int owner;
        
        // Mode에 따라 의미가 달라짐 (R/X, V_mag/Ang, Vd/Vq)
        double set1, set2;
        int vs_ref;         // Series voltage reference (0: V_i, 1: I_series)

        void parse(const std::string& line, Util::Tokenizer& tk);
        
        
        void print(std::ostream& os = std::cout) const 
        { 
            os << "FACTS [" << std::right << std::setw(6) << n << "] " 
            << std::left << std::setw(12) << mode << "\n";     
        }
    };

    class psFACTs {
    public:
        void linkBuses(const psBuses& busMgr);
        
        void reserve(size_t count) { m_devices.reserve(count); }

        const std::vector<FACTs>& getDevices() const { return m_devices; }

    private:
        std::vector<FACTs> m_devices;
    };

} // namespace Entity
} // namespace powerEngine
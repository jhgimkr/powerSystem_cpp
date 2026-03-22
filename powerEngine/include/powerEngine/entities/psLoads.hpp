#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <complex>
#include <iomanip>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    struct Bus;
    class psBuses;

    struct Load {
        int bus_id;              // 연결된 모선 번호 (I, External ID)
        int bus_idx = -1;        // 내부 인덱스 (NL, BusManager를 통해 설정)
        std::string id = "1";          // 부하 식별자 (ID, '1 ', '2 ' 등)
        int status = 1;          // 투입 상태 (STATUS)
        int area = 1;            // 지역 번호 (AREA)
        int zone = 1;            // 영역 번호 (ZONE)

        double pl = 0.0;         // Constant Power P (MW)
        double ql = 0.0;         // Constant Power Q (MVar)
        double ip = 0.0;         // Constant Current P (MW at unit V)
        double iq = 0.0;         // Constant Current Q (MVar at unit V)
        double yp = 0.0;         // Constant Admittance P (MW at unit V)
        double yq = 0.0;         // Constant Admittance Q (MVar at unit V)
        int owner = 0;           // 소유자 번호 (OWNER)

        // 고성능 파싱 함수
        void set_data(const std::string& line, Util::Tokenizer& tk);
        // Load 구조체 내부에 추가
        std::complex<double> getComplexLoad(double vm) const;

        void print(std::ostream& os = std::cout) const 
        { 
            os << "Load busid :" << std::right << std::setw(4) << bus_id << std::right << std::setw(4)<< bus_idx 
                <<" pl : " << std:: right << std::setw(9) << std::fixed << std::setprecision(3) << pl  
                <<" ql : " << std:: right << std::setw(9) << std::fixed << std::setprecision(3) << ql  
                <<" ip : " << std:: right << std::setw(9) << std::fixed << std::setprecision(3) << ip  
                <<" iq : " << std:: right << std::setw(9) << std::fixed << std::setprecision(3) << iq  
                <<" yp : " << std:: right << std::setw(9) << std::fixed << std::setprecision(3) << yp  
                <<" yq : " << std:: right << std::setw(9) << std::fixed << std::setprecision(3) << yq 
                << "\n";   
        }        
    };

    class psLoads {
    public:
        // 서브루틴 LDRAT 역할 수행
        void scaleLoad(
            const std::string& inputPath,
            std::vector<Bus>& buses,
            double bmva,
            int iprint);

        void reserve(size_t count) { m_loads.reserve(count); }
        const std::vector<Load>& getLoads() const { return m_loads; }
        void addLoad(const std::string& line, Util::Tokenizer& tk);  
        void linkBuses(const psBuses& busMgr);
    private:
        std::vector<Load> m_loads;
    private:
        struct ScaleResult {
            double old_p = 0.0, new_p = 0.0;
            double old_q = 0.0, new_q = 0.0;
        };
    };
} // namespace Entity
} // namespace powerEngine
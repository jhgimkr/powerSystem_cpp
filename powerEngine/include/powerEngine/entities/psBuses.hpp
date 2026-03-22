#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <iomanip>
#include <unordered_map> 
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    struct Gen;
    struct psGens;

    // 1. BusType 정의 (Strongly Typed Enum)
    enum class BusType {
        PQ = 1,
        PV = 2,
        SLACK = 3,
        ISOLATED = 4
    };

    // 2. BusType용 출력 연산자 오버로딩 (구조체 외부 전역 함수로 정의)
    inline std::ostream& operator<<(std::ostream& os, BusType type) {
        switch (type) {
            case BusType::PQ:       os << "PQ";    break;
            case BusType::PV:       os << "PV";    break;
            case BusType::SLACK:    os << "SLACK"; break;
            case BusType::ISOLATED: os << "ISO";   break;
            default:                os << "NONE";  break;
        }
        return os;
    }

    struct Bus {
        int id;                  // 모선 번호
        std::string name;        // 모선 이름
        BusType type;            // 1:PQ, 2:PV, 3:Slack, 4:Isolated
        double v_mag = 1.0;      // 전압 (V) [pu]
        double v_ang = 0.0;      // 위상각 (A) [degree]
        double p_load = 0.0;     // 부하 유효전력 (DP)
        double q_load = 0.0;     // 부하 무효전력 (DQ)
        double shuntB = 0.0;     // 병렬 서셉턴스 (SR)
        double base_kv = 0.0;    // 기저 전압 (KV)
        double gl = 0.0;         // G(L): 대지 컨덕턴스
        double bl = 0.0;         // B(L): 대지 서셉턴스
        int area = 1;            // 지역 번호
        int zone = 1;            // 영역 번호
        int owner = 1;           // 소유자 번호

        double p_cal = 0.0;      // 계산된 P
        double q_cal = 0.0;      // 계산된 Q
        double p_mismatch = 0.0; 
        double q_mismatch = 0.0; // Q-mismatch도 추가하는 것이 좋음

        // --- OPF(최적조류계산) 전용 멤버 변수 --
        double v_mag_old = 1.0;

        // 초기화 및 파싱 함수 (선언)
        void set_data(const std::string& line, Util::Tokenizer& tk);
            
        // 상태 확인 헬퍼 함수
        bool isSlack() const { return type == BusType::SLACK; }
        bool isPV() const { return type == BusType::PV; }        
        bool isPQ() const { return type == BusType::PQ; }        
        bool isDisconnected() const { return type == BusType::ISOLATED; }

        // 전압 정보를 문자열로 요약 출력하는 함수
        void print(std::ostream& os = std::cout) const 
        { 
            os << "Bus [" << std::right << std::setw(5) << id << "] " 
            << std::left << std::setw(12) << (name.empty() ? "NoName" : name) 
            << " | Type: " << std::right << std::setw(5) << type  
            << " | V = " << std::fixed << std::setprecision(4) << std::setw(7) << v_mag << " pu"
            << " | Ang = " << std::setw(8) << v_ang << " deg"
            << " | Load: " << std::setprecision(2) << std::setw(7) << p_load << " MW / " << q_load << " MVAR"
            << "\n";
        }
    };

     enum class ChangeType {
        LoadChange = 1,
        GenChange = 2,
        ShuntChange = 3,
        AddBus = 4,
        RatioLoads = 5
    };

    class psBuses {
    public:

        int toInternal(int externalId) const {
            auto it = m_id_to_idx.find(externalId);
            return (it != m_id_to_idx.end()) ? it->second : -1;
        }

        void reserve(size_t count) { m_buses.reserve(count); }
        const std::vector<Bus>& getBuses() const { return m_buses; }
        void addBus(const std::string& line, Util::Tokenizer& tk);

        Bus& getBus(int index); 
        const Bus& getBus(int index) const;

        /**
         * @brief 3권선 변압기 모델링을 위한 가상 모선(Star Point) 추가
         * @param name 가상 모선 이름 (예: "TR_NAME_STAR")
         * @param vm 초기 전압 크기 (pu, VMSTAR)
         * @param va 초기 전압 위상 (deg, ANSTAR)
         * @return 생성된 모선의 내부 인덱스(idx)
         */
        int addVirtualBus(const std::string& name, double vm, double va);
    private:
        std::vector<Bus> m_buses;
        std::unordered_map<int, int> m_id_to_idx; // std::map보다 빠른 속도
        int swing_bus_idx = -1;  // NSW 역할 

        void validateIndex(int index) const 
        {
            if (index < 0 || index >= static_cast<int>(m_buses.size())) 
            {
                throw std::out_of_range("Bus index out of range");
            }
        }
        void updateSwingBus(std::vector<Bus>& buses, std::vector<Gen>& generators, 
                            int& nsw_idx, int& mg_sw_idx);
    };
} // namespace Entity
} // namespace powerEngine
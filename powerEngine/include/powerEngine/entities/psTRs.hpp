#pragma once

#include <vector>
#include <cmath>
#include <iostream>
#include <complex>
#include <iomanip>
#include <string>
#include <algorithm>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    struct Bus;
    class psBuses;
    
    struct TransformerWinding 
    {
        double windv = 1.0;         // 권선비 (pu 또는 kV)
        double nomv = 0.0;          // 정격 전압 (kV)
        double ang = 0.0;           // 위상각 (deg)
        double rata = 0.0;          // 정상 상태 용량 (MVA)
        double ratb = 0.0;          
        double ratc = 0.0;          
        int control_mode = 0;       // 제어 모드 (0:고정, 1:전압, 2:Mvar, 3:위상각)
        int control_bus_id = 0;     // 제어 대상 모선 번호
        int control_bus_idx = -1;
        double tap_max = 1.1;
        double tap_min = 0.9;       // 탭/각 제어 한계
        double v_max = 1.1;
        double v_min = 0.9;         // 제어 대상 전압 한계
        int no_of_tap = 33;         // 탭 단계 수
        int tab_imp_table = 0;      
        double cr = 0.0, cx = 0.0;  

        void parse(const std::string& line, Util::Tokenizer& tk);
        void print(std::ostream& os = std::cout) const;
    };

    struct Transformer 
    {
        int id;
        int from_bus_id = 0;
        int to_bus_id = 0;
        int ter_bus_id = 0;
        int from_bus_idx = -1;    // NDLTC
        int to_bus_idx = -1;
        int ter_bus_idx = -1;

        // --- 조류계산 및 OPF 제어 변수 (psOPF 호환) ---
        double tap = 1.0;     // 현재 탭비 (windings[0].windv를 바탕으로 계산/업데이트)
        double tap_min = 0.9;
        double tap_max = 1.1;
        double tang = 0.0;
        double tang_max = 0.0;
        double tang_min = 0.0;
        double g = 0.0;            // 변압기 컨덕턴스 (OPF 감도 계산용)
        double b = 0.0;            // 변압기 서셉턴스 (OPF 감도 계산용)

        int control_bus_idx = -1;  // KONLTC
        double v_target = 1.0;     // 목표 전압 (VLTC)
        bool side_to = false;      // 제어 위치 여부

        std::string ckt = "1";
        int cw = 1;                // 1:pu, 2:kV
        int cz = 1;                // 1:system base, 2:unit base
        int cm = 1;                // The magnetizing admittance
        double mag1 = 0.0;         // Core loss conductance
        double mag2 = 0.0;         // Magnetizing susceptance
        int nmetr = 2;             
        std::string name;
        int status = 1;            // 1:운전, 0:정지
        int oi;
        double fi;

        // Record 2: 임피던스 정보
        double r12, x12;   // if cw = 1 & cz = 1, [pu] on system base. if cw = 1 & cz = 2, [pu] on unit base
        double sbase12;    // [MVA]
        double r23, x23;
        double sbase23;
        double r31, x31;
        double sbase31;
        double vmstar = 1.0, anstar = 0.0;

        std::complex<double> z1_star, z2_star, z3_star;
        int star_bus_idx = -1;

        double p_from = 0.0;  // From 모선에서의 유효전력 주입량 (pu)
        double q_from = 0.0;  // From 모선에서의 무효전력 주입량 (pu)
        double p_to = 0.0;    // To 모선에서의 유효전력 주입량 (pu)
        double q_to = 0.0;    // To 모선에서의 무효전력 주입량 (pu)
        
        // 각 권선 데이터 (Record 3, 4, 5)
        TransformerWinding windings[3];

        bool isThreeWinding() const { return ter_bus_id != 0; }

        void parseRecord1(const std::string& line, Util::Tokenizer& tk);
        void parseRecord2(const std::string& line, Util::Tokenizer& tk);
        void prepareImpedance(double systemBaseMVA);
               
        void print(std::ostream& os = std::cout) const;
    };

    class psTRs {
    public:
        void reserve(size_t count) { m_transformers.reserve(count); }
        std::vector<Transformer>& getTransformers() { return m_transformers; } // 수정 가능하도록 레퍼런스 반환
        const std::vector<Transformer>& getTransformers() const { return m_transformers; }
        
        void addTransformer(const std::vector<std::string>& lines, Util::Tokenizer& tk);
        void linkBuses(const psBuses& busMgr);
        void prepareForAnalysis(psBuses& busMgr, double systemBaseMVA); 

    private:
        std::vector<Transformer> m_transformers;

        // 서브루틴 ADJTAP: 자동 탭 조정 로직
        void adjustTap(
            std::vector<struct Bus>& buses,
            std::vector<Transformer>& transformers,
            const std::vector<double>& xq_bus,
            double v_eps, double tap_eps, int itc, int iprint);
    };
} // namespace Entity
} // namespace powerEngine
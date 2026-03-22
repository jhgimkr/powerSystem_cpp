#pragma once
#include <vector>
#include <cmath>
#include <iostream>
#include <iomanip>
#include <string>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    struct Bus;
    class psBuses;

    struct Gen {
        int bus_id;                // I: 모선 번호
        std::string id = "1";      // ID: 기기 식별자 ('1', '2' 등)
        int bus_idx = -1;          // 연결된 모선 인덱스 (NG)
        
        // --- 조류계산 및 OPF 제어 변수 ---
        double p_gen = 0.0;        // 발전 유효전력 (GP) [MW]
        double q_gen = 0.0;        // 발전 무효전력 (GQ) [Mvar]
        double q_min = -9990.0;    // 최소 무효전력 (GQL) [Mvar]
        double q_max = 9990.0;     // 최대 무효전력 (GQU) [Mvar]
        double v_set = 1.0;        // 설정 전압 (GV) - psOPF의 vSet과 매칭 [pu]
        
        // --- OPF(최적조류계산) 전용 멤버 변수 추가 ---
        double v_min = 0.95;       // 발전기 단자 전압 하한 (보통 0.95 pu)
        double v_max = 1.05;       // 발전기 단자 전압 상한 (보통 1.05 pu)
        double cost_a = 0.0;       // 비용 함수 2차항 계수 (a * Pg^2)
        double cost_b = 0.0;       // 비용 함수 1차항 계수 (b * Pg)
        double cost_c = 0.0;       // 비용 함수 상수항 (c)
        double p_max = 9999.0;     // 최대 유효전력 (Pmax) [MW]
        double p_min = -9999.0;    // 최소 유효전력 (Pmin) [Mvar]
        double p_gen_old;

        // --- 발전기 상태 및 제어 정보 ---
        int remote_bus = 0;        // 원격 제어 모선 번호
        int remote_bus_idx = -1;   // 원격 제어 모선 인덱스
        int ireg = 0;              // IREG: 전압 제어 대상 모선 (0이면 본인)
        int status = 1;            // 발전기 상태 (IG: 1=동작, 0=정지, <0=무효전력 한계 도달)
        
        // --- 기기 정수 및 변압기 정보 ---
        double mbase = 100.0;      // MBASE: 기기 용량 기준 (MVA)
        double zr = 0.0, zx = 1.0; // ZR, ZX: 기기 임피던스 (pu)
        double rt = 0.0, xt = 0.0; // RT, XT: 승압 변압기 임피던스 (pu)
        double gtap = 1.0;         // GTAP: 변압기 탭비
        double rmpct = 100.0;      // RMPCT: 무효전력 분담률 (%)
        
        int switch_count = 0;      // ADJGEN용 타입 전환 횟수 카운트
        int ks_switch = 0;         // KSWTCH(I)

        // --- 멤버 함수 ---
        void set_data(const std::string& line, Util::Tokenizer& tk);
        bool hasValidVarBank(double systemBaseMVA = 100.0) const;
        
        void print(std::ostream& os = std::cout) const;
    };

    class psGens {
    public:
        // 서브루틴 ADJGEN: 발전기 전압 조정 및 PQ 타입 전환 체크
        void adjustGeneratorVoltage(
            std::vector<struct Bus>& buses,
            std::vector<Gen>& generators,
            const std::vector<double>& xq_bus,
            double eps_gen,
            int iprint);

        // 서브루틴 GENRAT: 특정 구역의 발전량 스케일링
        void scaleGeneration(
            const std::string& inputPath,
            std::vector<Gen>& generators,
            const std::vector<Bus>& buses,
            double bmva,
            int iprint);

        void reserve(size_t count) { m_generators.reserve(count); }
        std::vector<Gen>& getGenerators() { return m_generators; } // 수정 가능하도록 리턴
        const std::vector<Gen>& getGenerators() const { return m_generators; }
        
        void addGenerator(const std::string& line, Util::Tokenizer& tk);
        void linkBuses(const psBuses& busMgr);
        
    private:
        std::vector<Gen> m_generators;

        struct ScaleResult {
            double old_p = 0.0, new_p = 0.0;
            double old_q = 0.0, new_q = 0.0;
        };
    };
} // namespace Entity
} // namespace powerEngine
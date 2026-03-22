#pragma once

#include <vector>
#include <string>
#include <map>
#include <iomanip>
#include <algorithm>
#include "../utils/Tokenizer.hpp"

namespace powerEngine {
namespace Entity {
    struct Bus;
    class psBuses;

    struct Line {
        int id;
        int from_bus_id;           // I: From Bus 번호
        int to_bus_id;             // J: To Bus 번호
        int from_bus_idx = -1;     // 내부 인덱스 (psOPF의 fromBusIdx)
        int to_bus_idx = -1;       // 내부 인덱스 (psOPF의 toBusIdx)
        std::string ckt = "1";     // CKT: 회선 식별자
        
        // --- 선로 정수 ---
        double r = 0.0;            // R: 저항 (pu)
        double x = 0.0;            // X: 리액턴 (pu)
        double y = 0.0;            // B: 전체 충전 서셉턴스 (pu)
        double g = 0.0;            // r, x로 계산된 컨덕턴스
        double b = 0.0;            // r, x로 계산된 서셉턴스
        
        // --- 용량 제한 (OPF 과부하 패널티 계산용) ---
        double rate1 = 0.0;        // mratg1 (psOPF에서 line.rate1로 참조) [MVA]
        double rate2 = 0.0;        // mratg2 [MVA]
        double rate3 = 0.0;        // mratg3 [MVA]
        double normal_rating = 0.0;
          
        // --- 조류 계산 결과 저장 (psOPF에서 참조) ---
        double p_from = 0.0;       // From측 유효전력 조류 (psOPF의 pFrom) [pu]
        double q_from = 0.0;       // From측 무효전력 조류 [pu]
        double p_to = 0.0;         // To측 유효전력 조류 (psOPF의 pTo) [pu]
        double q_to = 0.0;         // To측 무효전력 조류 [pu]

        // --- 기타 파라미터 ---
        double gi = 0.0, bi = 0.0; // From측 라인 션트
        double gj = 0.0, bj = 0.0; // To측 라인 션트
        int status = 1;            // ST: 상태 (1: 운전, 0: 정지)
        double length = 0.0;       // LEN: 선로 길이

        // 고성능 파싱 함수
        void set_data(const std::string& line, Util::Tokenizer& tk);
        
        void print(std::ostream& os = std::cout) const 
        { 
            os << "Line " << std::setw(5) << from_bus_id << " -> " << std::setw(5) << to_bus_id 
               << " [CKT " << ckt << "] "
               << " r:" << std::fixed << std::setprecision(5) << std::setw(8) << r
               << " x:" << std::setw(8) << x
               << " rate:" << std::setw(7) << rate1 << " MW"
               << " p_flow:" << std::setw(8) << p_from << "\n";
        }
    };   

    class psLines {
    public:
        // LINDAT: 선로 데이터 초기 로딩 및 모선 인덱싱
        void loadInitialLineData(
            const std::string& inputPath,
            std::vector<Line>& lines,
            std::map<int, int>& busExternalToInternal,
            std::vector<int>& busInternalToExternal,
            double bmva,
            double degr,
            int& totalBuses,
            int& totalLines,
            int& totalTaps,
            int& ierr);
            
        // 서브루틴 LINCH: 선로 상태 변경 처리
        void processLineChanges(
            const std::string& inputPath,
            std::vector<Line>& lines,
            std::vector<int>& outageTable,
            const std::vector<int>& busIndexMap,
            const std::vector<Bus>& buses,
            double bmva,
            int& networkStatus,
            int iprint);

        void reserve(size_t count) { m_lines.reserve(count); }
        std::vector<Line>& getLines() { return m_lines; } // 수정 가능하도록 레퍼런스 반환
        const std::vector<Line>& getLines() const { return m_lines; } 
        
        void addBranch(const std::string& line, Util::Tokenizer& tk); 
        void linkBuses(const psBuses& busMgr);

    private:
        int findLineIndex(const std::vector<Line>& lines, int fromBus, int toBus, const std::string& ckt);
        std::vector<Line> m_lines;        
    };
} // namespace Entity
} // namespace powerEngine
#pragma once

#include <vector>
#include <unordered_map>
#include "../../network/psSystem.hpp" 
#include "../../maths/BpaSparseSolver.hpp"
#include "../../maths/math_utils.hpp"
#include "../../utils/Logger.hpp"
#include "NewtonRaphson.hpp" // 💡 Solution 구조체와 YBusElement 재사용을 위해 포함

namespace powerEngine {
namespace Solve {

    class FastDecoupled {
    public:
        // SystemData를 주입받아 생성
        FastDecoupled(const Network::SystemData& system);
        ~FastDecoupled() = default;

        // 1. 초기화 및 Y-Bus 생성 (NR과 동일)
        bool initialize();
        void setBPASparseSolver();
        void buildYBus(); 

        // 💡 2. FDLF의 핵심: 변하지 않는 상수 행렬 B' 와 B'' 생성
        void buildBMatrices();

        // 3. 메인 루프 실행
        bool solve();

        const Solution& getSolution() const { return m_solution; }

    private:
        // 4. 오차 계산 (isP_step이 true면 P-Theta 단계, false면 Q-V 단계)
        double calculateMismatch(bool isP_step);

        // --- 내부 변수 ---
        const Network::SystemData& m_sysData;   
        Math::BpaSparseSolver m_solver;     // B'와 B''를 동시에 담을 솔버

        Solution m_solution;           
        std::vector<YBusElement> m_Ydiag; 
        std::vector<std::unordered_map<int, YBusElement>> m_Yoff; 
        
        std::vector<double> m_P_sch; 
        std::vector<double> m_Q_sch; 
        std::vector<Entity::BusType> m_busType;
    };

} // namespace Solve
} // namespace powerEngine
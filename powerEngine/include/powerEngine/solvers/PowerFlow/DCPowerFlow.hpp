#pragma once

#include <vector>
#include <unordered_map>
#include "../../network/psSystem.hpp" 
#include "../../maths/BpaSparseSolver.hpp"
#include "../../utils/Logger.hpp"
#include "NewtonRaphson.hpp" // Solution 구조체 재사용

namespace powerEngine {
namespace Solve {

    class DCPowerFlow {
    public:
        DCPowerFlow(const Network::SystemData& system);
        ~DCPowerFlow() = default;

        bool initialize();
        void setBPASparseSolver();
        
        // 💡 DC 조류계산 전용 선형 행렬(B_dc) 생성
        void buildBDCMatrix();

        // 메인 실행 (루프 없이 딱 1번만 계산합니다!)
        bool solve();

        const Solution& getSolution() const { return m_solution; }

    private:
        const Network::SystemData& m_sysData;   
        Math::BpaSparseSolver m_solver;     

        Solution m_solution;           
        
        // DC 전용 B 행렬 데이터 (1차원)
        std::vector<double> m_Bdiag; 
        std::vector<std::unordered_map<int, double>> m_Boff; 
        
        std::vector<double> m_P_sch; 
        std::vector<Entity::BusType> m_busType;
    };

} // namespace Solve
} // namespace powerEngine
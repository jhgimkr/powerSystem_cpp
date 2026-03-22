// include/powerEngine/psPowerEngine.hpp
#pragma once
#include "psAPI.hpp"
#include <string>

#include "powerEngine/solvers/Reliability/psContingencyAnalyzer.hpp"
#include "powerEngine/solvers/Reliability/psMonteCarloSimulator.hpp"

namespace powerEngine {

    namespace Solve { 
        class psPowerFlow; 
        class psOPF;
    } 

    class psReliability;
    class psShortCircuit;
    class psCPF;


    namespace Reliability { // 💡 오타 수정 (Relaiablity -> Reliability)
        class psContingencyAnalyzer;
        class psMonteCarloSimulator; // 💡 전방 선언 추가
    }

    enum class SimType {
        POWER_FLOW,
        SHORT_CIRCUIT,
        CPF,
        RELIABILITY,
        OPF,
        CA  // 💡 상정사고 해석 (Contingency Analysis)
    };

    class POWERENGINE_API psPowerEngine 
    {
    public:
        // 생성자에서 시뮬레이션 타입을 받습니다.
        psPowerEngine(SimType simType);
        ~psPowerEngine();

        bool runSimulation(const std::string& filePath);        

    private:
        SimType m_simType;

        // 각 해석별 전담 매니저 포인터들
        Solve::psPowerFlow* m_pPowerFlow;
        
        // 💡 통일성을 위해 포인터로 변경!
        Reliability::psContingencyAnalyzer* m_pContingencyAnalyzer; 
        Reliability::psMonteCarloSimulator* m_pMonteCarloSimulator;
        
        psShortCircuit* m_pShortCircuit;
        psCPF* m_pCPF;
        psReliability* m_pReliability;
        Solve::psOPF* m_pOPF;
    };

} // namespace powerEngine
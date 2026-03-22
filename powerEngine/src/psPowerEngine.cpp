#include "powerEngine/psPowerEngine.hpp"
#include "powerEngine/solvers/PowerFlow/psPowerFlow.hpp"
// #include "powerEngine/solvers/ShortCircuit/psShortCircuit.hpp"
// #include "powerEngine/solvers/Reliability/psReliability.hpp"
#include "powerEngine/solvers/OPF/psOPF.hpp" // OPF 헤더 추가 확인
#include "powerEngine/utils/Logger.hpp" // 로거 경로 맞게 수정

#include <iostream>

namespace powerEngine {

    psPowerEngine::psPowerEngine(SimType simType) 
        : m_simType(simType), 
          m_pPowerFlow(nullptr), 
          m_pContingencyAnalyzer(nullptr), // 💡 초기화 추가
          m_pShortCircuit(nullptr), 
          m_pCPF(nullptr), 
          m_pReliability(nullptr), 
          m_pOPF(nullptr)
    {
        // 💡 넘어온 타입에 맞춰 매니저를 메모리에 올립니다.
        switch (m_simType) 
        {
            case SimType::POWER_FLOW:
                LOG_INFO("Initialized for Power Flow.");
                m_pPowerFlow = new Solve::psPowerFlow();
                break;

            case SimType::CA:
                LOG_INFO("Initialized for Contingency Analysis (CA).");
                // 💡 상정사고 해석은 내부적으로 조류계산을 엄청나게 돌려야 하므로 PF 엔진이 필수입니다!
                m_pPowerFlow = new Solve::psPowerFlow(); 
                // m_pContingencyAnalyzer는 runSimulation에서 데이터 로드 후 생성합니다.
                break;

            case SimType::SHORT_CIRCUIT:
                LOG_INFO("Initialized for Short Circuit.");
                break;

            case SimType::RELIABILITY:
                LOG_INFO("Initialized for Monte Carlo Reliability Analysis.");
                // 💡 몬테카를로 역시 내부적으로 수만 번의 조류계산을 하므로 PF 엔진이 필요합니다.
                m_pPowerFlow = new Solve::psPowerFlow();
                break;

            case SimType::OPF:
                LOG_INFO("[Engine] Initialized for Optimal Power Flow.");
                m_pPowerFlow = new Solve::psPowerFlow();
                break;

            default:
                LOG_ERROR("Unknown Simulation Type!");
                break;
        }
    }

    psPowerEngine::~psPowerEngine() 
    {
        // C++에서는 nullptr을 delete 해도 안전합니다.
        delete m_pPowerFlow;
        delete m_pContingencyAnalyzer; // 💡 메모리 해제 추가
        delete m_pMonteCarloSimulator; // 💡 메모리 해제
        delete m_pShortCircuit;
        delete m_pCPF;
        delete m_pReliability;
        delete m_pOPF;
    }

    // 통합 실행 함수
    bool psPowerEngine::runSimulation(const std::string& filePath) 
    {
        switch (m_simType) 
        {
            case SimType::POWER_FLOW:
                if (m_pPowerFlow && m_pPowerFlow->loadData(filePath)) 
                {
                    Solve::PfOptions options;
                    m_pPowerFlow->solve(Solve::PfMethod::DC_POWER_FLOW, options, true);
                    return m_pPowerFlow->solve(Solve::PfMethod::DC_POWER_FLOW, options, true);
                }
                break;
                
            case SimType::CA:
                // 1. PF 엔진을 통해 계통 기본 데이터(.raw) 로드
                if (m_pPowerFlow && m_pPowerFlow->loadData(filePath)) 
                {
                    // 2. 데이터 로드가 완료되었으므로 상정사고 분석기 생성!
                    // 🚨 주의: m_pPowerFlow에 계통 데이터 객체를 반환하는 getSystem() 함수가 있어야 합니다.
                    m_pContingencyAnalyzer = new Reliability::psContingencyAnalyzer(&m_pPowerFlow->getSystem(), m_pPowerFlow);
                    
                    // 3. 상정사고 시나리오 목록 파일 로드 (예: SVRIND.CTL)
                    // (실제 파일 경로를 매개변수로 받도록 추후 확장 가능)
                    m_pContingencyAnalyzer->loadContingencyList("SVRIND.CTL");

                    // 4. 분석 시작! (메인 루프)
                    m_pContingencyAnalyzer->runAnalysis();
                    
                    return true;
                }
                break;

            case SimType::RELIABILITY:
            // 💡 1. 계통 데이터 로드
                if (m_pPowerFlow && m_pPowerFlow->loadData(filePath)) 
                {
                    // 2. 몬테카를로 시뮬레이터 생성 (공유 포인터 구조에 맞춰 인자 전달)
                    // 현재 엔진 구조가 생포인터를 사용 중이므로, 임시 shared_ptr를 만들어 전달하거나 
                    // 시뮬레이터 생성자를 수정하여 대응합니다.
                    auto pSys = std::shared_ptr<Network::psSystem>(&m_pPowerFlow->getSystem(), [](Network::psSystem*){});
                    auto pSol = std::shared_ptr<Solve::psPowerFlow>(m_pPowerFlow, [](Solve::psPowerFlow*){});

                    m_pMonteCarloSimulator = new Reliability::psMonteCarloSimulator(pSys, pSol);

                    // 3. 시뮬레이션 실행 (예: 10,000회)
                    m_pMonteCarloSimulator->runSimulation(10000);

                    // 4. 결과 리포트 출력
                    m_pMonteCarloSimulator->printReport();

                    return true;
                }
                break;
            case SimType::OPF:
                if (m_pPowerFlow && m_pPowerFlow->loadData(filePath)) 
                {                    
                    auto& sysData = m_pPowerFlow->getSystem().getSystemData();
                
                    double total_p = 0;
                    for(auto& b : *sysData.m_pLoads) 
                        total_p += b.pl;
                    LOG_INFO("Loaded Total Load: %f MW", total_p);

                    
                    auto pSys = std::shared_ptr<Network::psSystem>(&m_pPowerFlow->getSystem(), [](Network::psSystem*){});
                    auto pSol = std::shared_ptr<Solve::psPowerFlow>(m_pPowerFlow, [](Solve::psPowerFlow*){});
                    
                    m_pOPF = new Solve::psOPF(pSys, pSol);
                    
                    std::string opffilePath = R"(E:\workspace\power_system_platform\powerSystemPlatform\powerData\PTI\IEEE9Bus_OPF.dat)";

                    if(m_pOPF->loadControlParams(opffilePath))
                    {
                        LOG_INFO("[Engine] Running OPF Analysis (Mode 3: P & Q Optimization)...");
                        
                        // 2. OPF 실행 (mode 3: P-Part & Q-Part 전체 수행)
                        if (m_pOPF->runAnalysis(3)) 
                        {
                            // 3. 리포트 출력 및 저장
                            m_pOPF->printOPFReport();
                            return true;
                        }                      
                    }
                }
                break;

            // ... 나머지 분기들 ...
        }
        return false;
    }

} // namespace powerEngine
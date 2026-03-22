#include <iomanip> 
#include <iostream>
#include <string>
#include "powerEngine/psPowerEngine.hpp"

using namespace powerEngine;

int main()
{
    std::cout << "======================================================" << std::endl;
    std::cout << "       Power System Platform : Test Application       " << std::endl;
    std::cout << "======================================================" << std::endl;

    // 💡 계통 데이터 경로 (IEEE 9-Bus)
    std::string filePath = "E:/workspace/power_system_platform/powerSystemPlatform/powerData/PTI/ieee9bus_v32.raw";

    /**
     * Simulation Kind 선택:
     * 1: Power Flow (단일 조류계산)
     * 2: Contingency Analysis (N-1 상정사고 해석)
     * 3: Monte Carlo (신뢰도 분석)
     * 4: Optimal Power Flow (OPF: 최적 조류계산)
     */
    int SimKind = 4; // 💡 OPF 테스트를 위해 4번으로 설정

    switch(SimKind)
    {
        case 1:
        {
            std::cout << "\n>>> Mode: Single Power Flow (FDLF)..." << std::endl;
            psPowerEngine pfEngine(SimType::POWER_FLOW);
            pfEngine.runSimulation(filePath);
            break;
        }
        case 2:
        {
            std::cout << "\n>>> Mode: Contingency Analysis (N-1)..." << std::endl;
            psPowerEngine caEngine(SimType::CA);
            caEngine.runSimulation(filePath);
            break;
        }
        case 3:
        {
            std::cout << "\n>>> Mode: Monte Carlo Reliability Simulation..." << std::endl;
            psPowerEngine relEngine(SimType::RELIABILITY);
            // 💡 팁: 엔진 내부 runSimulation에서 횟수를 조절할 수 있습니다.
            relEngine.runSimulation(filePath);
            break;
        }
        case 4: // 💡 추가된 OPF 케이스
        {
            std::cout << "\n>>> Mode: Optimal Power Flow (Cost & Loss Optimization)..." << std::endl;
            psPowerEngine opfEngine(SimType::OPF);
            
            // 데이터 로드 -> P-Part 최적화 -> Q-Part 최적화 -> 리포트 출력까지 한 번에 수행
            if (opfEngine.runSimulation(filePath)) {
                std::cout << "\n[Success] OPF Optimization completed successfully." << std::endl;
            } else {
                std::cerr << "\n[Error] OPF Optimization failed." << std::endl;
            }
            break;
        }
        default:
            std::cout << "Invalid Simulation Kind selected." << std::endl;
            break;    
    }

    std::cout << "\n======================================================" << std::endl;
    std::cout << "              Test Application Finished.              " << std::endl;
    std::cout << "======================================================" << std::endl;

    return 0;
}
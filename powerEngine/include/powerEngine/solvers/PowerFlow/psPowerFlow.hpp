#pragma once
#include <memory>
#include <string>
#include "../../network/psSystem.hpp" 
#include "powerEngine/solvers/PowerFlow/NewtonRaphson.hpp"
#include "powerEngine/solvers/PowerFlow/FastDecoupled.hpp"
#include "powerEngine/solvers/PowerFlow/DCPowerFlow.hpp"

namespace powerEngine {
    namespace Network 
    {
        class psSystem;
    }
namespace Solve {
    // 💡 1. 전방 선언: 헤더 의존성을 줄여서 컴파일 속도를 극대화합니다.

    class NewtonRaphson;
    class FastDecoupled;
    class DCPowerFlow;

    // 💡 2. 조류 계산 알고리즘 종류를 정의하는 열거형 (Enum)
    enum class PfMethod {
        NEWTON_RAPHSON,
        FAST_DECOUPLED,
        DC_POWER_FLOW,
        GAUSS_SEIDEL
    };

    // 💡 3. 조류 계산 옵션을 담는 구조체 (수렴 조건, 최대 반복 횟수 등)
    struct PfOptions {
        int maxIter = 50;
        double tolerance = 1e-4;
        bool enableFlatStart = false; // 평탄 시작(V=1.0, 델타=0) 여부
    };

    class psPowerFlow 
    {
    public:
        // 생성자: 해석할 계통 네트워크 데이터(psSystem)의 포인터를 넘겨받습니다.
        psPowerFlow();
        ~psPowerFlow();
        
        bool loadData(const std::string& filePath);

        // 메인 실행 함수: 외부(Engine)에서 알고리즘과 옵션을 선택해서 호출합니다.
        bool solve(Solve::PfMethod method, const Solve::PfOptions& options, bool ipPrint);

        // 결과 요약 출력
        void printReport(const std::string& outfilename = "") const;
        Network::psSystem& getSystem() { return m_pSystem; }
        const Solution& getSolution(PfMethod method) const;
        void refreshSolvers();

        void updateBusVoltages();  
        void calculateBranchFlows();
        double calculateTotalLoss();
        
    private:
        Network::psSystem m_pSystem; // 계통 데이터 (Buses, Lines, Gen 등)

        // 각 알고리즘별 솔버 객체들 (스마트 포인터로 관리하면 메모리 누수가 없습니다)
        std::unique_ptr<Solve::NewtonRaphson> m_nrSolver;
        std::unique_ptr<Solve::FastDecoupled> m_fdSolver;
        std::unique_ptr<DCPowerFlow> m_dcSolver;

        const Solution* m_pSolution = nullptr;  
    };
} // namespace Solve
} // namespace powerEngine
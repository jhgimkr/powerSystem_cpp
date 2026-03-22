#pragma once

#include <vector>
#include <memory>
#include <string>
#include <functional>
#include "powerEngine/solvers/PowerFlow/psPowerFlow.hpp"

namespace powerEngine {
namespace Solve {
    enum ControlTypeP {
        P_CONTROL_GEN_P = 31, // Fortran D3(1)
        P_CONTROL_PHASE = 32  // Fortran D3(2)
    };

    enum StateTypeP {
        P_STATE_SLACK_P = 41, // Fortran D4(1)
        P_STATE_LINE_P  = 42,  // Fortran D4(2)
        P_STATE_TRANS_P = 43
    };

    enum ControlTypeQ {
        Q_CONTROL_TAP     = 11, // Fortran D1(1)
        Q_CONTROL_VOLTAGE = 12,  // Fortran D1(2)
        Q_CONTROL_SHUNT = 13
    };

    enum StateTypeQ {
        Q_STATE_GEN_Q   = 21, // Fortran D2(1)
        Q_STATE_LINE_Q  = 22, // Fortran D2(2)
        Q_STATE_VOLTAGE = 23,  // Fortran D2(3)
        Q_STATE_TRANS_Q = 24
    };
    class psOPF {
    public:
        psOPF(std::shared_ptr<Network::psSystem> system, std::shared_ptr<psPowerFlow> solver);
        ~psOPF() = default;

        bool initializeSystem();
        void setupVariableMapping();
        void syncControlVariablesToVector();


        bool loadControlParams(const std::string& filePath);

        void solve(int mode);

        bool runAnalysis(int mode);

        void solvePQDecoupled();

        void saveResultToCSV(const std::string& filename);
        void saveResultToText(const std::string& filename);
        void printOPFReport();


        double evaluateObjectiveAtStep(double alpha) ;  // FUNCP
        double evaluateObjectiveAtStepQ(double alpha); // FUNCQ
 
        double fibonacciSearch(int flag, double maxAlpha); // FIBI
        void computeGradientsP(std::vector<double>& grad1, std::vector<double>& grad2); // GRDUP
        void computeGradientsQState(std::vector<double>& x_grad); // GRDWX
        void computeGradientsPState(std::vector<double>& xp_grad); // GRDXP
        void computeLossGradients(int flag); // LOSS
        bool proceedPPart(); // PREDP
        bool proceedQPart(); // PRCEDQ
        void applyControlVarsQ(const std::vector<double>& uu);  // SETUU
        void applyControlVarsP(const std::vector<double>& uup); // SETUUP
        double calculateTotalFuelCost(); // UPOBJ
        void calculateLineFlowLimitsP(); // XLMTP
        void calculateLineFlowLimitsQ(); // XLMTQ
        void calculateQPartObjective(double& B, double& PNTY, double& powerLoss); // XOBJ
        void calculatePPartPenalty(double& B, double& PNTY); // XPOBJ
        void updatePPartStateVariables(); // XXPSET
        void updateQPartStateVariables(); // XXSET
        void uta_solve();   // OPF
            
        bool checkTotalConvergence();

        void execute();
        void displayProgress(const std::string& part, int iter, double cost, double pnty, double abn);

    private:

        bool checkGlobalConvergence();
        void saveCurrentStateAsOld();
        void syncSlackGenerator();
       
        double calculateFuelCost();
        double calculateVoltagePenalty();
        double calculateGenerationPenalty();
        double calculateCostWithPenalty();   
        double calculateBranchPenalty();
        double calculateLossWithPenalty();

        bool runPPartOptimization();
        bool runPPartOptimization_org();
        bool runQPartOptimization();
        bool runQPartOptimization_org();



        double estimateCostAtStep(const std::vector<double>& grads, double lambda);
        double estimateLossAtStep(const std::vector<double>& grads, double lambda);

        std::vector<double> computeReducedGradientsP();
        std::vector<double> computeReducedGradientsQ();

        double findOptimalStepSize(std::function<double(double)> objFunc, double alphaL);

        void updateGeneratorPower(const std::vector<double>& grads, double lambda);
        void updateControlVariablesQ(const std::vector<double>& grads, double lambda);

        // 💡 에러 발생했던 감도 해석 함수들 선언 추가
        double calculateVoltageSensitivity(int busIdx);
        double calculateQPenaltyGradient(const Entity::Gen& gen);
        double calculateTapSensitivity(const Entity::Transformer& trans);

        std::shared_ptr<Network::psSystem> m_pSystem;
        std::shared_ptr<psPowerFlow> m_pSolver;

        double m_penaltyWeight = 1000.0;
        double m_epsilon = 1e-4;

        double m_alpha = 0.05;
        double m_alpha_q = 0.05;
        int m_mode;    // 0 : load lfow only,  1 : P part, 2 : Q part, 3 : Both of P-Q
        PfOptions options;
        

        std::vector<double> m_sigma;

        // 1. 제어 및 모드 설정 (Control & Mode)
        int m_iswh;         // ISWH: 최적화 모드 (0:PF, 1:P-Part, 2:Q-Part, 3:P-Q)
        int m_kdat;         // KDAT: 출력 제어 코드 (0:상세, 1:간략)
        int m_maxIter = 20;      // MITER: 전체 P-Q 교대 최적화 최대 반복 횟수
        int m_mpstep = 20;       // MPSTEP: P-Part 내의 최대 경사 하강 스텝 수
        int m_mqstep = 20;       // MQSTEP: Q-Part 내의 최대 경사 하강 스텝 수

        // 2. 수렴 허용 오차 (Tolerance)
        double m_epsilon_p = 1e-4;  // EPSP: P-Part 수렴 판정 기준 (연료비)
        double m_epntyp = 1e-3;     // EPNTYP: P-Part 페널티 수렴 판정 기준
        double m_epsilon_q = 1e-4;  // EPSQ: Q-Part 수렴 판정 기준 (손실)
        double m_epntyq = 1e-3;     // EPNTYQ: Q-Part 페널티 수렴 판정 기준
        double m_epstot = 1e-3;     // EPSTOT: 전역 수렴 판정 기준 (Pg, V 변화량)
        
        double m_aeps = 1e-5;       // AEPS: 조류계산 위상각 수렴 오차
        double m_veps = 1e-5;       // VEPS: 조류계산 전압 수렴 오차

        // 3. 페널티 및 알고리즘 제어 (Penalty & Algorithm Control)

        double m_currentSigma; // 현재 루프에서 적용 중인 Sigma 값
        
        double m_oscp = 0.5;       // OSCP: P-Part 진동 방지 계수
        double m_oscq = 0.5;       // OSCQ: Q-Part 진동 방지 계수
        double m_fuel_scale = 2.0; // FUELSC: 연료비 단위 조정 스케일러

        // 4. 가중치 계수 (Weighting Factors)
        double m_weight_phase_shifter = 1.0; // WHTPHS: 위상 변전기 제어 가중치
        double m_weight_gen_volt = 1.0;      // WHTGV: 발전기 전압 제어 가중치

        // 5. 전압 운전 한계 (Voltage Limits)
        double m_vmin_gen = 0.95;   // BLOGV: 발전기 모선 최소 전압
        double m_vmax_gen = 1.05;   // BHIGV: 발전기 모선 최대 전압
        double m_vmin_load = 0.95;  // BLOBV: 부하 모선 최소 전압
        double m_vmax_load = 1.05;  // BHIBV: 부하 모선 최대 전압

        // 6. 시스템 상수
        double m_baseMVA;    // BMVA: 계통 기준 용량 (기본 100.0)

        // Dimensions
        int m_mn;        // 모선 수 (Number of Nodes/Buses)
        int m_ml;        // 선로 수 (Number of Lines/Branches)
        int m_mu;        // Q-Part 제어 변수 개수
        int m_mx;        // Q-Part 상태 변수 개수
        int m_npcon;     // P-Part 제어 변수 개수
        int m_npsta;     // P-Part 상태 변수 개수
        
        // --- 2. Q-Part 최적화 변수 (無效電力/電壓) ---
        std::vector<double> m_uu;       // 제어 변수 벡터 (UU: Vset, Tap, Shunt)
        std::vector<double> m_rgrdQ;    // 현재 단계 축소 경사도 (Reduced Gradient)
        std::vector<double> m_rgrdoq;   // 이전 단계 축소 경사도 (RGRDOQ)
        std::vector<double> m_ossq;     // 진동 방지 가중치 (OSSQ)
        
        std::vector<double> m_xQ;       // 상태 변수 벡터 (XX: V, Qg, Qflow)
        std::vector<double> m_xGradQ;   // 상태 변수 경사도 (XGRD)
        std::vector<double> m_sigmaQ;   // 페널티 가중치 (SIGMA for Q)
        std::vector<double> m_xlmtLow;  // 상태 변수 하한 (XLMTL)
        std::vector<double> m_xlmtHigh; // 상태 변수 상한 (XLMTH)

        // --- 3. P-Part 최적화 변수 (有效電力/費用) ---
        std::vector<double> m_uup;      // 제어 변수 벡터 (UUP: Pg, Phase)
        std::vector<double> m_rgrdP;    // 현재 단계 축소 경사도 (RGRDP)
        std::vector<double> m_rgrdop;   // 이전 단계 축소 경사도 (RGRDOP)
        std::vector<double> m_ossp;     // 진동 방지 가중치 (OSSP)

        std::vector<double> m_xP;       // 상태 변수 벡터 (XXP: Pslack, Pflow)
        std::vector<double> m_xGradP;   // 상태 변수 경사도 (XPGRD)
        std::vector<double> m_sigmaP;   // 페널티 가중치 (SIGMA for P)
        std::vector<double> m_xpLimitLow;  // 상태 변수 하한 (XPLMTL)
        std::vector<double> m_xpLimitHigh; // 상태 변수 상한 (XPLMTH)

        // --- 4. 수반 변수 및 작업용 벡터 (Adjoint & Work Vectors) ---
        std::vector<double> m_yAdjQ;    // Q-Part Adjoint 변수 (Y for Q)
        std::vector<double> m_yAdjP;    // P-Part Adjoint 변수 (Y for P)
        std::vector<double> m_workX;    // SOLVE용 모선 작업 벡터 (X)

        // --- 5. 수렴 및 최적화 파라미터 ---
        double m_palra;    // P-Part 이동 보폭 (Alpha * Lambda)
        double m_qalra;    // Q-Part 이동 보폭
        double m_pntyP;    // P-Part 페널티 함수 값 (B)
        double m_pntyQ;    // Q-Part 페널티 함수 값 (B)
        double m_sigina = 10.0;       // SIGINA: 페널티 가중치(Sigma) 초기값
        double m_sigmtr = 1.0;       // SIGMTR: Sigma 증폭 계수 (Multiplier)
        
        // --- 6. 매핑 정보 (ULOC, XLOC) ---
        std::vector<int> m_uLoc;   // Q 제어 변수 위치 인덱스
        std::vector<int> m_uTyp;   // Q 제어 변수 타입
        std::vector<int> m_xLoc;   // Q 상태 변수 위치 인덱스
        std::vector<int> m_xTyp;   // Q 상태 변수 타입
        
        std::vector<int> m_upLoc;  // P 제어 변수 위치 인덱스
        std::vector<int> m_upTyp;  // P 제어 변수 타입
        std::vector<int> m_xpLoc;  // P 상태 변수 위치 인덱스
        std::vector<int> m_xpTyp;  // P 상태 변수 타입
    };

}
}
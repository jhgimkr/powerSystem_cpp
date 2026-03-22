#include <vector>
#include <functional>
#include <cmath>
#include <algorithm>
#include <fstream>
#include <iostream>
#include <iomanip>

#include "powerEngine/solvers/OPF/psOPF.hpp"
#include "powerEngine/utils/Logger.hpp"
#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/network/psSystem.hpp"

#include <filesystem>
namespace fs = std::filesystem;

namespace powerEngine {
namespace Solve {

    psOPF::psOPF(std::shared_ptr<Network::psSystem> system, std::shared_ptr<psPowerFlow> solver)
        : m_pSystem(system), m_pSolver(solver) {
        m_sigma.assign(m_pSystem->getSystemData().numLines, 100.0);
               
        options.maxIter = 50;
    }

    void psOPF::setupVariableMapping() {
        auto& sysData = m_pSystem->getSystemData();
        auto& buses = *sysData.m_pBuses;
        auto& lines = *sysData.m_pLines;
        auto& gens = *sysData.m_pGenerators;
        auto& trans = *sysData.m_pTransformers;
        auto& swshunts = *sysData.m_pSwitchShunts;

        // 1. Q-Part 제어 변수 매핑 (m_mu)
        // 주의: 멤버 변수이므로 여기서 새로 선언하지 않고 clear만 수행
        m_uLoc.clear();
        m_uTyp.clear();
        
        // (1) 변압기 탭 제어 (D1(1))
        for (size_t i = 0; i < trans.size(); ++i) {
            //if (trans[i].is_variable_tap) 
            { 
                m_uTyp.push_back(Q_CONTROL_TAP);
                m_uLoc.push_back(static_cast<int>(i));
            }
        }
        // (2) 발전기 전압 제어 (D1(2))
        for (size_t i = 0; i < buses.size(); ++i) {
            // PV 모선(2) 또는 Slack 모선(3)이 전압 제어 대상
            if (buses[i].type == Entity::BusType::PV || buses[i].type == Entity::BusType::SLACK) {
                m_uTyp.push_back(Q_CONTROL_VOLTAGE);
                m_uLoc.push_back(static_cast<int>(i));
            }
        }
        // (3) 스위치 샤전트 제어
        for (size_t i = 0; i < swshunts.size(); ++i) {
            //if (swshunts[i].is_controllable) 
            { 
                m_uTyp.push_back(Q_CONTROL_SHUNT);
                m_uLoc.push_back(static_cast<int>(i));
            }
        }
        m_mu = static_cast<int>(m_uLoc.size());

        // 2. Q-Part 상태 변수 매핑 (m_mx)
        m_xLoc.clear();
        m_xTyp.clear();
        
        // (1) 발전기 무효전력 감시 (D2(1))
        for (size_t i = 0; i < gens.size(); ++i) {
            m_xTyp.push_back(Q_STATE_GEN_Q);
            m_xLoc.push_back(static_cast<int>(i));
        }
        // (2) 선로 무효전력 조류 감시 (D2(2))
        for (size_t i = 0; i < lines.size(); ++i) {
            //if (lines[i].has_q_limit) 
            {
                m_xTyp.push_back(Q_STATE_LINE_Q);
                m_xLoc.push_back(static_cast<int>(i));
            }
        }

        // (2-1) 변압기 무효전력 조류 감시 추가
        for (size_t i = 0; i < trans.size(); ++i) {
            //if (trans[i].has_q_limit) 
            {
                m_xTyp.push_back(Q_STATE_TRANS_Q); // 변압기 전용 타입
                m_xLoc.push_back(static_cast<int>(i)); // trans 벡터의 인덱스
            }
        }

        // (3) 부하 모선 전압 감시 (D2(3))
        for (size_t i = 0; i < buses.size(); ++i) {
            // 보통 전압 위반은 부하 모선(PQ, Type 1)에서 감시함
            if (buses[i].type == Entity::BusType::PQ) 
            {
                m_xTyp.push_back(Q_STATE_VOLTAGE);
                m_xLoc.push_back(static_cast<int>(i));
            }
        }
        m_mx = static_cast<int>(m_xLoc.size());

        // 3. P-Part 제어 변수 매핑 (m_npcon)
        m_upLoc.clear();
        m_upTyp.clear();
        
        // (1) 발전기 유효전력 제어 (D3(1)) - 슬랙(Swing) 발전기 제외
        for (size_t i = 0; i < gens.size(); ++i) {
            if (buses[gens[i].bus_idx].type != Entity::BusType::SLACK) {
                m_upTyp.push_back(P_CONTROL_GEN_P);
                m_upLoc.push_back(static_cast<int>(i));
            }
        }
        // (2) 위상 변전기 제어 (D3(2))
        for (size_t i = 0; i < trans.size(); ++i) {
            //if (trans[i].is_phase_shifter) 
            { 
                m_upTyp.push_back(P_CONTROL_PHASE);
                m_upLoc.push_back(static_cast<int>(i));
            }
        }
        m_npcon = static_cast<int>(m_upLoc.size());

        // 4. P-Part 상태 변수 매핑 (m_npsta)
        m_xpLoc.clear();
        m_xpTyp.clear();
        
        // (1) 슬랙 발전기 유효전력 감시 (D4(1))
        for (size_t i = 0; i < gens.size(); ++i) {
            if (buses[gens[i].bus_idx].type == Entity::BusType::SLACK) {
                m_xpTyp.push_back(P_STATE_SLACK_P);
                m_xpLoc.push_back(static_cast<int>(i));
            }
        }
        // (2) 일반 선로 조류 감시 (용량 감시)
        for (size_t i = 0; i < lines.size(); ++i) {
            //if (lines[i].has_p_limit) 
            {
                m_xpTyp.push_back(P_STATE_LINE_P);
                m_xpLoc.push_back(static_cast<int>(i));
            }
        }
        // 변압기 별도 감시 (trans 벡터 순회)
        for (size_t i = 0; i < trans.size(); ++i) {
            //if (trans[i].has_p_limit) 
            {
                // P_STATE_LINE_P와 로직이 같다면 동일 타입 부여 가능
                m_xpTyp.push_back(P_STATE_TRANS_P); 
                m_xpLoc.push_back(static_cast<int>(i)); 
            }
        }
        m_npsta = static_cast<int>(m_xpLoc.size());

        LOG_INFO("Mapping Completed: MU=%d, MX=%d, NPCON=%d, NPSTA=%d", 
                m_mu, m_mx, m_npcon, m_npsta);
    }

    bool psOPF::initializeSystem() {
        // 1. 시스템 규모 변수 확인 (SysData 등에서 이미 읽었다고 가정)
        // m_mn: 모선 수, m_ml: 선로 수, m_mg: 발전기 수
             
        auto& sysData = m_pSystem->getSystemData();
        m_mn = sysData.numBuses;
        m_ml = sysData.numLines;

        if (m_mn <= 0 || m_ml <= 0) return false;

        // 2. Q-Part 제어 변수(UU) 및 상태 변수(XX) 크기 설정
        // MU: 발전기 전압 제어 + 가변 탭 제어
        // MX: 부하 모선 전압 감시 + 발전기 Qg 감시 + 선로 Q 조류 감시
        m_uu.resize(m_mu);
        m_rgrdQ.resize(m_mu);
        m_ossq.assign(m_mu, 1.0);     // 진동 방지 가중치 초기값 1.0
        m_rgrdoq.assign(m_mu, 0.0);   // 이전 단계 기울기 초기화
        
        m_xQ.resize(m_mx);
        m_xGradQ.resize(m_mx);
        m_sigmaQ.assign(m_mx, m_sigina); // 초기 Sigma 설정
        m_xlmtLow.resize(m_mx);
        m_xlmtHigh.resize(m_mx);

        // 3. P-Part 제어 변수(UUP) 및 상태 변수(XXP) 크기 설정
        // NPCON: 일반 발전기 Pg 제어 + 위상 변전기 제어
        // NPSTA: 슬랙 발전기 Pg 감시 + 선로 P 조류 감시
        m_uup.resize(m_npcon);
        m_rgrdP.resize(m_npcon);
        m_ossp.assign(m_npcon, 1.0);
        m_rgrdop.assign(m_npcon, 0.0);

        m_xP.resize(m_npsta);
        m_xGradP.resize(m_npsta);
        m_sigmaP.assign(m_npsta, m_sigina);
        m_xpLimitLow.resize(m_npsta);
        m_xpLimitHigh.resize(m_npsta);

        // 4. 수반 변수(Adjoint) 및 공통 작업 벡터
        m_yAdjQ.assign(m_ml, 0.0); // 변압기/선로 수만큼 할당
        m_yAdjP.assign(m_ml, 0.0);
        m_workX.assign(m_mn, 0.0); // 모선 수만큼 할당 (SOLVE용)

        // 5. 초기 수렴 지표 초기화
        m_palra = 1.0; 
        m_qalra = 1.0;
        m_pntyP = 100.0; // 초기에는 큰 값으로 설정
        m_pntyQ = 100.0;

        // 6. 제어 변수 초기값 매핑 (Fortran의 310번 루프 및 10번 루프)
        // 이 단계에서 실제 발전기 Vset이나 Pg 값을 m_uu, m_uup에 복사합니다.
        syncControlVariablesToVector();

        LOG_INFO("System vectors initialized: MU=%d, MX=%d, NPCON=%d, NPSTA=%d", 
                m_mu, m_mx, m_npcon, m_npsta);

        return true;
    }

    /**
     * @brief 실제 계통의 물리량을 최적화용 제어 벡터(UU, UUP)로 복사
     */
    void psOPF::syncControlVariablesToVector() {
        auto& sysData = m_pSystem->getSystemData();
        auto& buses = *sysData.m_pBuses;
        auto& gens = *sysData.m_pGenerators;
        auto& trans = *sysData.m_pTransformers;
        auto& swshunts = *sysData.m_pSwitchShunts;

        // --- 1. Q-Part 제어 변수 동기화 (m_uu) ---
        // m_uTyp[i]에 따라 서로 다른 컨테이너에서 현재 운전 값을 가져옵니다.
        for (int i = 0; i < m_mu; ++i) {
            int loc = m_uLoc[i];
            
            switch (m_uTyp[i]) {
                case Q_CONTROL_TAP:
                    // 변압기 탭(Ratio) 값을 복사
                    m_uu[i] = trans[loc].tap;
                    break;

                case Q_CONTROL_VOLTAGE:
                    // 발전기 모선의 현재 전압 크기(Vmag)를 복사
                    m_uu[i] = buses[loc].v_mag;
                    break;

                case Q_CONTROL_SHUNT:
                    // 가변 샤전트의 현재 서셉턴스(B) 값을 복사
                    m_uu[i] = swshunts[loc].binit;
                    break;

                default:
                    LOG_ERROR("Unknown Q-Control Type at index %d", i);
                    break;
            }
        }

        // --- 2. P-Part 제어 변수 동기화 (m_uup) ---
        for (int i = 0; i < m_npcon; ++i) {
            int loc = m_upLoc[i];

            switch (m_upTyp[i]) {
                case P_CONTROL_GEN_P:
                    // 발전기 유효전력 출력(Pg) 값을 복사
                    m_uup[i] = gens[loc].p_gen;
                    break;

                case P_CONTROL_PHASE:
                    // 위상 변전기(Phase Shifter)의 현재 각도(Degree)를 복사
                    m_uup[i] = trans[loc].tang; 
                    break;

                default:
                    LOG_ERROR("Unknown P-Control Type at index %d", i);
                    break;
            }
        }

        LOG_INFO("Control variables synchronized to vectors: UU(%d), UUP(%d)", m_mu, m_npcon);
    }
    /**
     * @brief Fortran의 main program OPF 로직을 C++로 이식한 메인 솔버
     */
    // OPF
    void psOPF::uta_solve() {
         
        LOG_INFO("Running initial Power Flow...");
        if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, false)) {
            LOG_ERROR("Initial Power Flow did not converge. Check input data.");
            return;
        }
        m_pSolver->printReport("LF_initial.out");

        // ISWH: 0=LoadFlow, 1=P-Part, 2=Q-Part, 3=Both
        if (m_iswh == 0) {
            LOG_INFO("ISWH is 0. Power Flow completed. Exiting.");
            return;
        }

        // 3. 최적화 메인 루프 (MITER 반복)
        for (int iter = 1; iter <= m_maxIter; ++iter) {
            LOG_INFO("=== OPF Main Iteration [%d / %d] ===", iter, m_maxIter);

            bool pPartDone = false;
            bool qPartDone = false;

            // --- Q-Part Optimization (ISWH 2 or 3) ---
            if (m_iswh == 2 || m_iswh == 3) {
                LOG_INFO("--- Starting Q-Part (Loss & Voltage Optimization) ---");
                for (int qStep = 1; qStep <= m_mpstep; ++qStep) {
                    calculateLineFlowLimitsQ();     // XLMTQ: 동적 Q 한계 계산
                    updateQPartStateVariables();    // XXSET: 상태 변수 동기화
                    
                    computeLossGradients(0);        // LOSS(0): 상태 변수 경사도
                    computeLossGradients(1);        // LOSS(1): 제어 변수 경사도
                    computeGradientsQState();       // GRDWX: 전압 페널티 경사도
                    
                    // 검색 방향 결정 및 업데이트 실행 (PRCEDQ + FIBI 포함)
                    if (!proceedQPart()) { 
                        LOG_INFO("Q-Part converged at step %d", qStep);
                        break; 
                    }
                }
                qPartDone = true;
            }

            // --- P-Part Optimization (ISWH 1 or 3) ---
            if (m_iswh == 1 || m_iswh == 3) {
                LOG_INFO("--- Starting P-Part (Fuel Cost & Flow Optimization) ---");
                for (int pStep = 1; pStep <= m_mqstep; ++pStep) {
                    calculateLineFlowLimitsP();     // XLMTP: 동적 P 한계 계산
                    updatePPartStateVariables();    // XXPSET: 상태 변수 동기화
                    
                    computeGradientsP();            // GRDUP: 비용 경사도
                    computeGradientsPState();       // GRDXP: 선로 페널티 경사도
                    
                    // 검색 방향 결정 및 업데이트 실행 (PRCEDP + FIBI 포함)
                    if (!proceedPPart()) {
                        LOG_INFO("P-Part converged at step %d", pStep);
                        break;
                    }
                }
                pPartDone = true;
            }

            // 4. 전체 수렴 조건 체크 (PALRA, QALRA 기반)
            if (checkTotalConvergence()) {
                LOG_INFO("OPF successfully converged at Iteration %d", iter);
                break;
            }

            // 5. Sigma(Penalty 가중치) 업데이트
            updateSigmaMultiplier(); // SIGMA = SIGMA * SIGMTR
        }

        // 6. 최종 결과 저장 및 출력
        finalizeAndPrintReport();
    }

    void psOPF::execute() 
    {
        // 1. 초기화 및 초기 조류계산 (Fortran: SysData, order, pwrflw)
        std::cout << "\n" << std::string(80, '=') << std::endl;
        std::cout << " [OPF ENGINE START] Reading System Data and Running Initial LF..." << std::endl;
          
        LOG_INFO("Running initial Power Flow...");
        if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, false)) {
            LOG_ERROR("Initial Power Flow did not converge. Check input data.");
            return;
        }
        m_pSolver->printReport("LF_initial.out");

        // ISWH: 0=LoadFlow, 1=P-Part, 2=Q-Part, 3=Both
        if (m_iswh == 0) {
            LOG_INFO("ISWH is 0. Power Flow completed. Exiting.");
            return;
        }

        // 초기 Sigma 및 파라미터 설정 (Fortran: SIGINA)
        for (int j = 0; j < m_mx; ++j) m_sigmaQ[j] = m_sigina;
        for (int j = 0; j < m_npsta; ++j) m_sigmaP[j] = m_sigina;

        double oldFP = 0.0, oldFQ = 0.0;
        int iter = 0;

        // 2. 메인 최적화 루프 (Fortran: MITER 루프)
        while (iter < m_mIter) {
            iter++;
            std::cout << "\n" << std::string(80, '*') << std::endl;
            std::cout << " [MAIN ITERATION " << std::setw(2) << iter << "]" << std::endl;

            // --- Q-PART (ISWH 2 or 3) ---
            if (m_iswh >= 2) {
                std::cout << "  > Q-Part Optimization (Loss & Voltage)..." << std::endl;
                for (int qStep = 1; qStep <= m_mqstep; ++qStep) {
                    calculateLineFlowLimitsQ();     // XLMTQ
                    updateQPartStateVariables();    // XXSET
                    
                    // Gradients & Adjoint Solve
                    computeLossGradients(0);        // LOSS(0)
                    computeGradientsQState(m_xGradQ); // GRDWX
                    m_pSolver->solveAdjointQ(m_xGradQ, m_yAdjQ); // SOLVE(1, DEQ, VOQ)
                    computeLossGradients(1);        // LOSS(1) - Reduced Gradient 완성
                    
                    // Proceed (FIBI 포함)
                    if (!proceedQPart()) break; 
                    
                    // 물리적 상태 업데이트 (중요!)
                    m_pSolver->solve(); 
                }
                // 실시간 상태 출력
                double qCost = calculateTotalLoss(); // PLOSS
                double qPnty, qAbn;
                calculateQPartPenalty(qPnty, qAbn); // XOBJ
                displayProgress("Q-PART", iter, qCost, qPnty, qAbn);
            }

            // --- P-PART (ISWH 1 or 3) ---
            if (m_iswh == 1 || m_iswh == 3) {
                std::cout << "  > P-Part Optimization (Fuel Cost & Flow)..." << std::endl;
                for (int pStep = 1; pStep <= m_mpstep; ++pStep) {
                    calculateLineFlowLimitsP();     // XLMTP
                    updatePPartStateVariables();    // XXPSET
                    
                    // Gradients & Adjoint Solve
                    computeGradientsP();            // GRDUP
                    computeGradientsPState(m_xGradP); // GRDXP
                    m_pSolver->solveAdjointP(m_xGradP, m_yAdjP); // SOLVE(1, DEP, VOP)
                    
                    // Proceed (FIBI 포함)
                    if (!proceedPPart()) break;

                    m_pSolver->solve();
                }
                // 실시간 상태 출력
                double pCost = calculateTotalFuelCost(); // UPOBJ
                double pPnty, pAbn;
                calculatePPartPenalty(pPnty, pAbn); // XPOBJ
                displayProgress("P-PART", iter, pCost, pPnty, pAbn);
            }

            // 3. 전체 수렴 판정 (Fortran: PALRA, QALRA 체크)
            if (checkTotalConvergence()) {
                std::cout << "\n >>> [SUCCESS] OPF Converged within Tolerance." << std::endl;
                break;
            }

            // 4. Sigma 업데이트 (Penalty 가중치 강화)
            for (auto& s : m_sigmaQ) s *= m_sigmtr;
            for (auto& s : m_sigmaP) s *= m_sigmtr;
        }

        // 5. 최종 리포트 출력
        finalizeAndReport();
    }
    // XLMTQ
    void psOPF::calculateLineFlowLimitsQ() {
        auto& sysData = m_pSystem->getSystemData();
        auto& lines = *sysData.m_pLines;
        auto& trans = *sysData.m_pTransformers;
        double baseMVA = sysData.baseMVA;

        for (int j = 0; j < m_mx; ++j) 
        {
            double S_max = 0.0;
            double P = 0.0;
            int loc = m_xLoc[j];

            // --- 타입별 데이터 추출 ---
            if (m_xTyp[j] == Q_STATE_LINE_Q) {
                auto& line = lines[loc];
                S_max = line.rate1 / baseMVA;
                P = std::max(std::abs(line.p_from), std::abs(line.p_to));
            } 
            else if (m_xTyp[j] == Q_STATE_TRANS_Q) {
                auto& tr = trans[loc];
                S_max = tr.windings.ratea / baseMVA; // 변압기 용량(MVA)
                P = std::max(std::abs(tr.p_from), std::abs(tr.p_to));
            } 
            else continue; // 전압 감시 등 다른 타입은 스킵

            // --- 동적 Q 한계 계산 (원의 방정식) ---
            // 유효전력(P)이 이미 S_max를 넘었을 경우를 대비해 수치적 최소 여유(0.05) 부여
            double margin = 0.98; // 2% 안전 마진
            double s_limit = S_max * margin;
            
            if (P < s_limit) {
                m_xlmtHigh[j] = std::sqrt(std::pow(s_limit, 2) - std::pow(P, 2));
            } else {
                m_xlmtHigh[j] = 0.05; // 아주 좁은 통로만 허용
            }

            m_xlmtLow[j] = -m_xlmtHigh[j];
        }
    }
    /**
     * @brief 실시간 수렴 과정을 콘솔에 깔끔하게 출력하는 헬퍼 함수
     */
    void psOPF::displayProgress(const std::string& part, int iter, double cost, double pnty, double abn) 
    {
        std::cout << "  [" << part << " Result]"
                << " Cost: " << std::fixed << std::setprecision(5) << std::setw(12) << cost
                << " | Penalty: " << std::setw(10) << pnty
                << " | Abnormality: " << std::setprecision(8) << abn << std::endl;
    }

    bool psOPF::checkTotalConvergence() {
        // 1. P-Part 수렴 조건 체크 (PALRA: Alpha * Ramda)
        // 이전 단계에서 저장된 m_palra 값이 설정된 허용 오차(m_epsTot)보다 작은지 확인
        bool pConverged = (std::abs(m_palra) <= m_epsTot);

        // 2. Q-Part 수렴 조건 체크 (QALRA: Alpha * Ramda)
        bool qConverged = (std::abs(m_qalra) <= m_epsTot);

        // 3. 제약 조건 위반 상태 체크 (Abnormality Index)
        // 수치적으로는 최적점이라도 제약 조건을 심하게 위반하고 있으면 미수렴으로 간주
        bool pLimitOk = (m_pntyP < m_epntyP); // P-part 위반 합계 < 허용치
        bool qLimitOk = (m_pntyQ < m_epntyQ); // Q-part 위반 합계 < 허용치

        // 로그 출력 (디버깅용)
        LOG_INFO("[Convergence Check] P-Step: %.6f, Q-Step: %.6f, P-Viol: %.6f, Q-Viol: %.6f", 
                m_palra, m_qalra, m_pntyP, m_pntyQ);

        // 모든 조건이 만족되어야 최종 수렴으로 인정
        if (pConverged && qConverged && pLimitOk && qLimitOk) {
            LOG_INFO("<<< OPF TOTAL CONVERGENCE ACHIEVED >>>");
            return true;
        }

        return false;
    }

    bool psOPF::loadControlParams(const std::string& filePath) 
    {
        // fs::path p(filePath);
        // if (fs::exists(p.parent_path())) {
        //     LOG_INFO("Directory exists: %s", p.parent_path().string().c_str());
        //     for (const auto& entry : fs::directory_iterator(p.parent_path())) {
        //         LOG_INFO("Found file in folder: %s", entry.path().filename().string().c_str());
        //     }
        // } else {
        //     LOG_ERROR("Directory NOT found: %s", p.parent_path().string().c_str());
        // }

        std::ifstream inFile(filePath);
        if (!inFile.is_open()) {
            LOG_ERROR("OPF.dat is not existed: %s", filePath.c_str());
            return false;
        }

        std::string line;
        
        // [1~8단계] 제어 파라미터 읽기 (기존 코드와 동일)
        if (std::getline(inFile, line)) 
        { 
            std::stringstream ss(line); ss >> m_iswh >> m_kdat; 
        }
        if (std::getline(inFile, line)) 
        { 
            std::stringstream ss(line); ss >> m_epsilon_p >> m_epntyp >> m_epsilon_q >> m_epntyq >> m_epstot; 
        }
        if (std::getline(inFile, line)) 
        {
             std::stringstream ss(line); ss >> m_mpstep >> m_mqstep >> m_maxIter; 
        }
        if (std::getline(inFile, line)) 
        {
             std::stringstream ss(line); ss >> m_sigina >> m_sigmtr; 
        }
        if (std::getline(inFile, line)) 
        {
             std::stringstream ss(line); ss >> m_oscp >> m_oscq >> m_fuel_scale; 
            }
        if (std::getline(inFile, line)) 
        { 
            std::stringstream ss(line); ss >> m_weight_phase_shifter >> m_weight_gen_volt; 
        }
        if (std::getline(inFile, line)) 
        { 
            std::stringstream ss(line); ss >> m_aeps >> m_veps; 
        }
        if (std::getline(inFile, line)) 
        { 
            std::stringstream ss(line); ss >> m_vmin_gen >> m_vmax_gen >> m_vmin_load >> m_vmax_load; 
        }

        // ---------------------------------------------------------
        // 💡 [추가 로직] 이어서 발전기 비용 계수(a, b, c) 읽기
        // ---------------------------------------------------------
        if (m_pSystem && m_pSystem->getSystemData().m_pGenerators == nullptr) 
        {
            LOG_ERROR("Generator data is null.");
            return false;
        }

        auto& generators = *m_pSystem->getSystemData().m_pGenerators;
        LOG_INFO("연속해서 발전기 비용 계수를 읽는 중...");

        while (std::getline(inFile, line)) {
            // 주석(//)이나 빈 줄 제외
            if (line.empty() || line.find("//") == 0) continue;

            std::stringstream ss(line);
            int busID;
            double max, min, a, b, c;

            // 형식: BusID  a  b  c
            if (ss >> busID >>max >> min >> a >> b >> c) {
                bool found = false;
                for (auto& gen : generators) {
                    if (gen.bus_id == busID) {
                        gen.p_max = max;
                        gen.p_min = min;
                        gen.cost_a = a;
                        gen.cost_b = b;
                        gen.cost_c = c;
                        found = true;
                        break;
                    }
                }
                if (!found) LOG_WARN("There is no generator at Bus %d.", busID);
            }
        }

        inFile.close(); // 모든 데이터를 읽은 후 닫기

        // 모드에 따른 수렴 조건 조정 (기존 추가 로직)
        if (m_iswh == 1) { m_mqstep = 0; m_epsilon_q = 1e10; } 
        else if (m_iswh == 2) { m_mpstep = 0; m_epsilon_p = 1e10; }
        
        m_currentSigma = m_sigina;

        LOG_INFO("OPF Control & Cost Parameters Loaded Successfully.");
        return true;
    }

    void psOPF::solve(int mode) 
    {
        if (mode == 0) {
            m_pSolver->solve(PfMethod::NEWTON_RAPHSON, options, true);
        } 
        else if (mode == 1) {
            runPPartOptimization(); // 연료비만 깎음
        } 
        else if (mode == 2) {
            runQPartOptimization(); // 손실만 잡음
        } 
        else if (mode == 3) {
            solvePQDecoupled();     // P-Q를 번갈아가며 수렴할 때까지(m_epstot) 반복
        }
    }

    void psOPF::solvePQDecoupled() 
    {
        bool isConverged = false;
        int iter = 0;
        int current_iter = 1.0;

        LOG_INFO("==================================================================================");
        LOG_INFO("   Combined P-Q Decoupled OPF Start (Global Convergence Target: %.6f)", m_epsilon);
        LOG_INFO("==================================================================================");

        while (!isConverged && iter < m_maxIter) {
            
            // [Step 1] P-Part: 연료비 최적화 (1회 업데이트)
            if (!runPPartOptimization()) {
                LOG_ERROR("P-Part failed at global iteration %d", iter);
                break;
            }

            // [Step 2] Q-Part: 손실/전압 최적화 (1회 업데이트)
            // runQPartOptimization 내부에서도 solve()와 updateBranchFlows()가 1회 실행되어야 함
            if (!runQPartOptimization()) {
                LOG_ERROR("Q-Part failed at global iteration %d", iter);
                break;
            }

            // solvePQDecoupled 루프 내부 예시
            m_currentSigma = m_sigina * std::pow(m_sigmtr, current_iter); // 가중치 강화
            double v_penalty = calculateVoltagePenalty();
            double fuel_cost = calculateFuelCost();

            double total_objective = fuel_cost + v_penalty; // 전체 목적 함수

            // [Step 3] 전역 수렴 판정 (Pg와 V의 변화량 체크)
            // 내부에서 saveCurrentStateAsOld()를 호출하여 현재 상태를 백업함
            isConverged = checkGlobalConvergence();

            // 현재 비용 및 손실 출력 (Iteration 결과 요약)
            double currentCost = calculateCostWithPenalty();
            double totalLoss = m_pSolver->calculateTotalLoss() * m_pSystem->getSystemData().baseMVA;
            
            LOG_INFO(" Global Iter %d | Cost: %.2f | Loss: %.3f MW | Status: %s", 
                    iter, currentCost, totalLoss, isConverged ? "Converged" : "Iterating...");

            iter++;
        }

        if (isConverged) {
            LOG_INFO("==================================================================================");
            LOG_INFO(" >>> OPF Successfully Converged in %d Global Iterations.", iter);
            LOG_INFO("==================================================================================");
            
            // 최종 결과 리포트 출력
            m_pSolver->solve(PfMethod::NEWTON_RAPHSON, options, true); 
        }
    }
    bool psOPF::checkGlobalConvergence() 
    {
        auto& sysData = m_pSystem->getSystemData();
        bool p_converged = true;
        bool q_converged = true;

        // 1. P-Part 수렴 판정: 발전기 출력(Pg) 변화량 체크
        // 이전 Iteration의 Pg값과 현재 Pg값의 차이(Infinity Norm)를 계산합니다.
        double max_delta_p = 0.0;
        for (auto& gen : *sysData.m_pGenerators) {
            double delta_p = std::abs(gen.p_gen - gen.p_gen_old); // p_gen_old 저장이 필요함
            if (delta_p > max_delta_p) max_delta_p = delta_p;
        }

        // 설정된 임계값(예: 0.0001 p.u.)보다 작으면 P-Part 수렴으로 간주
        if (max_delta_p > m_epsilon_p) {
            p_converged = false;
        }

        // 2. Q-Part 수렴 판정: 모선 전압(V_mag) 변화량 체크
        double max_delta_v = 0.0;
        for (int i = 0; i < sysData.numBuses; ++i) {
            auto& bus = (*sysData.m_pBuses)[i];
            double delta_v = std::abs(bus.v_mag - bus.v_mag_old); // v_mag_old 저장이 필요함
            if (delta_v > max_delta_v) max_delta_v = delta_v;
        }

        if (max_delta_v > m_epsilon_q) {
            q_converged = false;
        }

        // 3. 로그 출력 (디버깅용)
        LOG_INFO(" [Global Convergence Check] Max dPg: %.6f, Max dV: %.6f", max_delta_p, max_delta_v);

        // 4. 상태 업데이트 (현재 값을 다음 비교를 위해 저장)
        saveCurrentStateAsOld(); 

        return (p_converged && q_converged);
    }

    void psOPF::saveCurrentStateAsOld() 
    {
        auto& sysData = m_pSystem->getSystemData();

        // 1. 발전기 유효전력(Pg) 백업 (P-Part 수렴 판정용)
        if (sysData.m_pGenerators) {
            for (auto& gen : *sysData.m_pGenerators) {
                gen.p_gen_old = gen.p_gen;
            }
        }

        // 2. 모선 전압 크기(V_mag) 백업 (Q-Part 수렴 판정용)
        if (sysData.m_pBuses) {
            for (auto& bus : *sysData.m_pBuses) {
                bus.v_mag_old = bus.v_mag;
            }
        }

        // 3. 변압기 탭(Tap) 백업 (Q-Part 제어 변수 수렴 판정용)
        if (sysData.m_pTransformers) {
            for (auto& trans : *sysData.m_pTransformers) {
                // 변압기 winding 0의 탭 값을 백업 (필요 시)
                // trans.tap_old = trans.windings[0].windv / trans.windings[1].windv;
            }
        }

        // LOG_DEBUG("Current state saved to 'old' variables for convergence check.");
    }

    bool psOPF::runAnalysis(int mode) {
        LOG_INFO("======================================================");
        LOG_INFO("       psOPF : TOTAL SYSTEM OPTIMIZATION START        ");
        LOG_INFO("======================================================");

        PfOptions options;
        options.maxIter = 50;

        if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, true)) {
            LOG_ERROR("Initial Power Flow failed. OPF aborted.");
            return false;
        }

        bool success = false;
        if (mode == 1 || mode == 3) success = runPPartOptimization_org();
        if (mode == 2 || mode == 3) success = runQPartOptimization();

        if (success) {
            printOPFReport();
            saveResultToCSV("OPF_Result_Final.csv");
            saveResultToText("OPF_Summary_Report.txt");
        }
        return success;
    }

    bool psOPF::runPPartOptimization() {
        auto& sysData = m_pSystem->getSystemData();
 
        // 1. 조류계산 수행 (현 상태 반영)
        if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, false)) {
            return false;
        }

        // 2. 물리량 업데이트 및 슬랙 동기화
        m_pSolver->calculateBranchFlows();
        syncSlackGenerator(); // KCL 기반 슬랙 발전량 동기화 로직 (분리 권장)

        // 3. 축약 경사 및 스텝 사이즈 결정
        std::vector<double> grads = computeReducedGradientsP();
        auto costEval = [&](double lambda) { return estimateCostAtStep(grads, lambda); };
        double lambda = findOptimalStepSize(costEval, m_alpha);

        // 4. 제어 변수(Pg) 업데이트 및 Clamp
        updateGeneratorPower(grads, lambda);

        return true;
    }

    void psOPF::syncSlackGenerator() {
        auto& sysData = m_pSystem->getSystemData();
        
        // 1. 슬랙 발전기 찾기
        for (auto& gen : *sysData.m_pGenerators) {
            if (gen.bus_idx == sysData.slackBusIdx) 
            {
                double netInjectionPU = 0.0;
                
                // 2. 해당 슬랙 모선에 연결된 모든 선로의 유출입 합산 (KCL)
                if (sysData.m_pLines) {
                    for (const auto& line : *sysData.m_pLines) {
                        if (line.status == 0) continue;
                        // p_from, p_to는 이미 updateBranchFlows()에서 계산된 최신값임
                        if (line.from_bus_idx == gen.bus_idx) netInjectionPU += line.p_from;
                        else if (line.to_bus_idx == gen.bus_idx) netInjectionPU += line.p_to;
                    }
                }
                
                // 3. 해당 슬랙 모선에 연결된 모든 변압기 유출입 합산
                if (sysData.m_pTransformers) {
                    for (const auto& trans : *sysData.m_pTransformers) {
                        if (trans.status == 0) continue;
                        if (trans.from_bus_idx == gen.bus_idx) netInjectionPU += trans.p_from;
                        else if (trans.to_bus_idx == gen.bus_idx) netInjectionPU += trans.p_to;
                    }
                }

                // 4. 해당 모선의 부하(Load) 합산 (P_gen = P_net + P_load)
                double busLoadPU = 0.0;
                if (sysData.m_pLoads) {
                    for (const auto& ld : *sysData.m_pLoads) {
                        if (ld.status == 1 && ld.bus_idx == gen.bus_idx) {
                            busLoadPU += (ld.pl / sysData.baseMVA);
                        }
                    }
                }
                
                // 5. 최종 슬랙 발전기 출력값 업데이트 (p.u.)
                gen.p_gen = netInjectionPU + busLoadPU; 
                
                // 6. 물리적 한계치 Clamping (p_min, p_max 제약 준수)
                if (gen.p_gen > gen.p_max) {
                    LOG_WARN("Slack Gen %d hit P_MAX (%.2f MW)", gen.id, gen.p_max * sysData.baseMVA);
                    gen.p_gen = gen.p_max;
                } else if (gen.p_gen < gen.p_min) {
                    LOG_WARN("Slack Gen %d hit P_MIN (%.2f MW)", gen.id, gen.p_min * sysData.baseMVA);
                    gen.p_gen = gen.p_min;
                }

                LOG_DEBUG(" [Slack Sync Success] Bus: %d, Pg: %.4f p.u.", gen.bus_idx, gen.p_gen);
                break; // 슬랙 발전기는 보통 하나이므로 찾으면 루프 종료
            }
        }
    }

    bool psOPF::runQPartOptimization() {
        auto& sysData = m_pSystem->getSystemData();

        // 1. 조류계산 수행 (현 상태 V, Theta 확정)
        // Q-Part는 전압과 탭을 바꾸므로 Y-Bus 재구축이 필수적입니다.
        if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, false)) {
            LOG_ERROR("Power Flow failed during Q-Part. OPF Aborted.");
            return false;
        }

        // 2. 물리량 업데이트
        // 바뀐 전압과 위상각을 바탕으로 선로/변압기 흐름(p, q)을 재산출합니다.
        m_pSolver->calculateBranchFlows();

        // 3. 현재 손실 및 비용 계산
        // 손실(Loss)뿐만 아니라 전압 위반에 대한 Penalty가 포함되어야 합니다.
        double currentLossWithPenalty = calculateLossWithPenalty();

        // 4. 축약 경사(Reduced Gradient) 산출
        // 무효전력 제어 변수(V_set, Tap)에 대한 손실 함수의 기울기를 구합니다.
        std::vector<double> gradsQ = computeReducedGradientsQ();
        
        // 5. 최적 스텝 사이즈(lambda) 결정 (Line Search)
        // 손실을 가장 효과적으로 줄이는 이동 거리를 찾습니다.
        auto lossEval = [&](double lambda) { return estimateLossAtStep(gradsQ, lambda); };
        double lambda = findOptimalStepSize(lossEval, m_alpha_q); // Q-Part 전용 알파 사용 권장

        // 6. 제어 변수 업데이트 및 제약 조건 Clamp
        // 발전기 전압 설정값(V_set) 및 변압기 탭(Tap) 값을 업데이트합니다.
        updateControlVariablesQ(gradsQ, lambda);

        // 7. 슬랙 발전기 동기화
        // 전압과 탭이 변하면 계통 손실량이 변하므로, 슬랙 발전기의 Pg도 다시 맞춰야 합니다.
        syncSlackGenerator();

        return true;
    }   

    // ==========================================================
    // [ P-Part : Generation Cost Minimization ]
    // ==========================================================
    bool psOPF::runPPartOptimization_org() {
        auto& sysData = m_pSystem->getSystemData();
        double oldCost = 1e20;
        PfOptions options;
        options.maxIter = 50;

        LOG_INFO("----------------------------------------------------------------------------------");
        LOG_INFO(" [P-Part Optimization] : Fuel Cost Minimization Start");
        LOG_INFO("----------------------------------------------------------------------------------");
        // 발전기 대수에 따라 헤더를 유동적으로 출력하면 더 좋습니다.
        LOG_INFO(" Iter | Total Cost ($/h) | Delta Cost |  Pg_Slack  |  Pg_Gen2  |  Pg_Gen3  | Loss(MW)");
        LOG_INFO("----------------------------------------------------------------------------------");

        for (int iter = 0; iter < m_maxIter; ++iter) {
            // 1. 조류계산 수행 (현 상태의 V, Theta 확정)
            if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, true)) {
                LOG_ERROR("Power Flow failed at iteration %d. OPF Aborted.", iter);
                return false;
            }

            // 💡 [핵심 추가] 각 선로 및 변압기의 p_from, p_to를 최신 V, Theta로 업데이트
            // 이 과정이 선행되어야 아래 2번의 KCL 계산과 손실 계산이 정확해집니다.
            m_pSolver->calculateBranchFlows();

            // 2. 슬랙 발전기 Pg 동기화 (KCL 기반: Pg = Net Injection + Load)
            for (auto& gen : *sysData.m_pGenerators) {
                if (gen.bus_idx == sysData.slackBusIdx) 
                {
                    double netInjectionPU = 0.0;
                    
                    // 선로 유출입 합산
                    if (sysData.m_pLines) {
                        for (const auto& line : *sysData.m_pLines) {
                            if (line.status == 0) continue;
                            if (line.from_bus_idx == gen.bus_idx) netInjectionPU += line.p_from;
                            else if (line.to_bus_idx == gen.bus_idx) netInjectionPU += line.p_to;
                        }
                    }
                    
                    // 변압기 유출입 합산
                    if (sysData.m_pTransformers) {
                        for (const auto& trans : *sysData.m_pTransformers) {
                            if (trans.status == 0) continue;
                            if (trans.from_bus_idx == gen.bus_idx) netInjectionPU += trans.p_from;
                            else if (trans.to_bus_idx == gen.bus_idx) netInjectionPU += trans.p_to;
                        }
                    }

                    // 해당 모선 부하 합산
                    double busLoadPU = 0.0;
                    if (sysData.m_pLoads) {
                        for (const auto& ld : *sysData.m_pLoads) {
                            if (ld.status == 1 && ld.bus_idx == gen.bus_idx) {
                                busLoadPU += (ld.pl / sysData.baseMVA);
                            }
                        }
                    }
                    
                    // 최종 슬랙 발전기 출력 확정
                    gen.p_gen = netInjectionPU + busLoadPU; 
                    LOG_DEBUG("Slack Sync - Inj: %.4f, Load: %.4f, Final Pg: %.4f", netInjectionPU, busLoadPU, gen.p_gen);                  
                }
            }

            // 3. 현재 비용 계산 및 로그 출력
            double currentCost = calculateCostWithPenalty();
            double deltaCost = (iter == 0) ? 0.0 : oldCost - currentCost;
            
            // m_pSolver->calculateTotalLoss() 내부에서 업데이트된 p_from, p_to를 사용함
            double totalLossMW = m_pSolver->calculateTotalLoss() * sysData.baseMVA;

            // 발전기별 출력 상태 문자열 생성 (MW 단위)
            std::string pgStatus = "";
            for (const auto& gen : *sysData.m_pGenerators) {
                char buf[32];
                sprintf(buf, "%10.2f | ", gen.p_gen * sysData.baseMVA);
                pgStatus += buf;
            }

            LOG_INFO(" %3d  | %16.2f | %10.2f | %s%8.3f", 
                    iter, currentCost, deltaCost, pgStatus.c_str(), totalLossMW);

            // 4. 수렴 판정
            if (iter > 0 && std::abs(deltaCost) < m_epsilon) {
                LOG_INFO("----------------------------------------------------------------------------------");
                LOG_INFO(" >>> P-Part Converged Successfully in %d iterations.", iter);
                break;
            }
            oldCost = currentCost;

            // 5. 축약 경사(Reduced Gradient) 산출
            std::vector<double> grads = computeReducedGradientsP();
            
            // 6. 최적 스텝 사이즈(lambda) 결정 (Line Search)
            auto costEval = [&](double lambda) { return estimateCostAtStep(grads, lambda); };
            double lambda = findOptimalStepSize(costEval, m_alpha);
            
            // 7. 제어 변수(Pg) 업데이트 및 제약 조건 Clamp
            updateGeneratorPower(grads, lambda);
        }
        return true;
    }

    // ==========================================================
    // [ Q-Part : Loss Minimization & Tap Control ]
    // ==========================================================
    bool psOPF::runQPartOptimization_org() {
        LOG_INFO(">>> Starting Q-Part Optimization (Loss & Tap Control)");
        double oldLoss = 1e20;
        PfOptions options;

        for (int iter = 0; iter < m_maxIter; ++iter) {
            if (!m_pSolver->solve(PfMethod::FAST_DECOUPLED, options, false)) return false;

            double currentLoss = calculateLossWithPenalty();
            if (std::abs(oldLoss - currentLoss) < m_epsilon) break;
            oldLoss = currentLoss;

            std::vector<double> gradsQ = computeReducedGradientsQ();
            auto lossEval = [&](double lambda) { return estimateLossAtStep(gradsQ, lambda); };
            double lambda = findOptimalStepSize(lossEval, m_alpha);

            updateControlVariablesQ(gradsQ, lambda);
        }
        return true;
    }

    std::vector<double> psOPF::computeReducedGradientsQ() {
        auto& sysData = m_pSystem->getSystemData();
        std::vector<double> gradients;

        for (auto& gen : *sysData.m_pGenerators) {
            double dL_dV = calculateVoltageSensitivity(gen.bus_idx); 
            double dP_dV = calculateQPenaltyGradient(gen);
            gradients.push_back(dL_dV + dP_dV);
        }

        for (auto& trans : *sysData.m_pTransformers) {
            if (trans.status == 0) continue;
            double dL_dTap = calculateTapSensitivity(trans);
            gradients.push_back(dL_dTap);
        }
        return gradients;
    }

    void psOPF::updateControlVariablesQ(const std::vector<double>& grads, double lambda) {
        auto& sysData = m_pSystem->getSystemData();
        int idx = 0;

        for (auto& gen : *sysData.m_pGenerators) {
            gen.v_set -= lambda * grads[idx++];
            gen.v_set = std::clamp(gen.v_set, gen.v_min, gen.v_max); // vMin -> v_min
            (*sysData.m_pBuses)[gen.bus_idx].v_mag = gen.v_set;
        }

        for (auto& trans : *sysData.m_pTransformers) {
            if (trans.status == 0) continue;
            trans.tap -= lambda * grads[idx++];
            trans.tap = std::clamp(trans.tap, trans.tap_min, trans.tap_max);
        }
        m_pSolver->refreshSolvers(); 
    }

    double psOPF::calculateVoltageSensitivity(int busIdx) {
        auto& sysData = m_pSystem->getSystemData();
        double dLoss_dV = 0.0;

        for (int i = 0; i < sysData.numLines; ++i) {
            auto& line = (*sysData.m_pLines)[i];
            if (line.from_bus_idx != busIdx && line.to_bus_idx != busIdx) continue;

            int otherBusIdx = (line.from_bus_idx == busIdx) ? line.to_bus_idx : line.from_bus_idx;
            auto& b1 = (*sysData.m_pBuses)[busIdx];
            auto& b2 = (*sysData.m_pBuses)[otherBusIdx];

            double theta_ij = b1.v_ang - b2.v_ang;
            dLoss_dV += line.g * (2.0 * b1.v_mag - 2.0 * b2.v_mag * std::cos(theta_ij));
        }
        return dLoss_dV;
    }

    double psOPF::calculateQPenaltyGradient(const Entity::Gen& gen) {
        if (gen.q_gen > gen.q_max) return 2.0 * m_penaltyWeight * (gen.q_gen - gen.q_max);
        if (gen.q_gen < gen.q_min) return 2.0 * m_penaltyWeight * (gen.q_gen - gen.q_min);
        return 0.0;
    }

    double psOPF::calculateTapSensitivity(const Entity::Transformer& trans) {
        auto& sysData = m_pSystem->getSystemData();
        auto& b1 = (*sysData.m_pBuses)[trans.from_bus_idx];
        auto& b2 = (*sysData.m_pBuses)[trans.to_bus_idx];
        double theta = b1.v_ang - b2.v_ang;
        return 2.0 * trans.g * (trans.tap * b1.v_mag * b1.v_mag - b1.v_mag * b2.v_mag * std::cos(theta));
    }

    double psOPF::calculateCostWithPenalty() {
        double fuelCost = calculateFuelCost();          // 발전 비용 (P-Part)
        double vPenalty = calculateVoltagePenalty();    // 전압 위반 (Q-Part)
        double pPenalty = calculateGenerationPenalty(); // 발전 한계 위반 (P-Part)
        double bPenalty = calculateBranchPenalty();     // 선로/변압기 과부하 (P/Q-Part 공통)

        return fuelCost + vPenalty + pPenalty + bPenalty;
    }

    // FUNCP
    double psOPF::evaluateObjectiveAtStep(double alpha) {
        // 1. 임시 상태 업데이트 (Control Variable Update)
        // UUUP = UUP - Gradient * alpha 로직
        updateTemporaryGenerators(alpha); 

        // 2. 목적 함수값 계산 (연료비 + 각종 페널티)
        double fuelCost = calculateFuelCost();           // UPOBJ(UUUP)
        double pPenalty = calculateGenerationPenalty();  // B (발전 한계 위반)
        double vPenalty = calculateVoltagePenalty();     // B (전압 위반)
        double bPenalty = calculateBranchPenalty();      // B (선로 위반)

        // 3. 최종 Augmented Cost 반환
        return fuelCost + pPenalty + vPenalty + bPenalty; // F
    }

    // FUNCQ
    double psOPF::evaluateObjectiveAtStepQ(double alpha) {
        // 1. 제어 변수(Tap, V_set) 가상 업데이트
        // UUU = UU - GradientQ * alpha
        updateTemporaryControlVariablesQ(alpha); 

        // 2. 계통 상태 계산 (선형 근사 또는 간이 조류계산)
        // Fortran의 XXSET 과정에 해당
        predictSystemStateQ(alpha);

        // 3. 목적 함수값 계산
        double loss = calculateTransmissionLoss();      // FA = PLOSS
        double vPenalty = calculateVoltagePenalty();    // B (전압 위반 페널티)
        double qPenalty = calculateGenerationQPenalty(); // B (무효전력 한계 위반)
        double bPenalty = calculateBranchPenalty();     // B (선로 용량 위반)

        // 4. 최종 결과 반환
        return loss + vPenalty + qPenalty + bPenalty;   // F = FA + B
    }

    // FIBI
    double psOPF::fibonacciSearch(int flag, double maxAlpha) {
        double a = 0.0;
        double b = maxAlpha;
        
        // 1. 피보나치 수열 생성 (예: n=20 정도면 충분)
        std::vector<double> fbnc = {1, 2};
        while (fbnc.back() < (1.0 / m_epsilon_line_search)) {
            fbnc.push_back(fbnc[fbnc.size()-1] + fbnc[fbnc.size()-2]);
        }
        
        int n = fbnc.size() - 1;
        
        // 2. 구간 좁히기 루프
        for (int k = n; k >= 2; --k) {
            double all = (fbnc[k-2] / fbnc[k]) * (b - a);
            double w = a + all;
            double v = b - all;
            
            double fw = evaluateObjective(flag, w); // flag에 따라 P 또는 Q 비용 계산
            double fv = evaluateObjective(flag, v);
            
            if (fw > fv) {
                a = w;
            } else {
                b = v;
            }
        }
        
        return (a + b) / 2.0; // 최적의 Step Size 반환
    }

    // GRDUP
    void psOPF::computeGradientsP(std::vector<double>& grad1, std::vector<double>& grad2) {
        auto& generators = *m_pSystem->getSystemData().m_pGenerators;
        
        for (size_t i = 0; i < generators.size(); ++i) {
            auto& gen = generators[i];
            if (gen.is_slack) continue; // 슬랙은 제어 변수에서 제외하는 것이 일반적

            double pg_mw = gen.p_gen * m_baseMVA; // p.u. -> MW 변환
            double p_min = gen.p_min * m_baseMVA;
            double p_max = gen.p_max * m_baseMVA;

            // 1. 하한 위반 시 (Lower Bound)
            if (pg_mw <= p_min) {
                grad1[i] = 2.0 * gen.cost_a * p_min + gen.cost_b;
                grad2[i] = 1e20; // 줄이는 방향 차단
            }
            // 2. 상한 위반 시 (Upper Bound)
            else if (pg_mw >= p_max) {
                grad1[i] = 1e20; // 늘리는 방향 차단
                grad2[i] = -(2.0 * gen.cost_a * p_max + gen.cost_b);
            }
            // 3. 정상 범위 (In-Range)
            else {
                double incrementalCost = 2.0 * gen.cost_a * pg_mw + gen.cost_b;
                grad1[i] = incrementalCost;
                grad2[i] = -incrementalCost;
            }
        }
    }
    // GRDWX
    void psOPF::computeGradientsQState(std::vector<double>& x_grad) {
        auto& buses = *m_pSystem->getSystemData().m_pBuses;
        double sigma = m_currentSigma; // SIGINA * SIGMTR^iter

        for (size_t j = 0; j < buses.size(); ++j) {
            auto& bus = buses[j];
            double v = bus.v_mag; // XX(J)
            double v_min, v_max;

            // 모선 타입에 따른 한계치 설정 (BLOGV, BLOBV 등)
            if (bus.type == BusType::GEN || bus.type == BusType::SLACK) {
                v_min = m_vmin_gen; v_max = m_vmax_gen;
            } else {
                v_min = m_vmin_load; v_max = m_vmax_load;
            }

            // 1. 하한 위반 (Lower Bound Violation)
            if (v < v_min) {
                x_grad[j] = -2.0 * sigma * (v_min - v);
            }
            // 2. 상한 위반 (Upper Bound Violation)
            else if (v > v_max) {
                x_grad[j] = 2.0 * sigma * (v - v_max);
            }
            // 3. 정상 범위 (Inside Limits)
            else {
                x_grad[j] = 0.0;
            }
        }
    }

    // GRDXP
    void psOPF::computeGradientsPState(std::vector<double>& xp_grad) {
        auto& sysData = m_pSystem->getSystemData();
        double sigma = m_currentSigma;

        // 1. 슬랙 발전기 Pg 제약 경사도 (XXP(1))
        auto& slackGen = (*sysData.m_pGenerators)[sysData.slackBusIdx]; 
        double pg = slackGen.p_gen;
        double p_min = slackGen.p_min;
        double p_max = slackGen.p_max;

        if (pg < p_min) {
            xp_grad[0] = -2.0 * sigma * (p_min - pg);
        } else if (pg > p_max) {
            xp_grad[0] = 2.0 * sigma * (pg - p_max);
        } else {
            xp_grad[0] = 0.0;
        }

        // 2. 송전선로 조류 제약 경사도 (XXP(I), I=2...NPSTA)
        // 여기서는 선로의 P_flow가 제약 조건 리스트에 매핑되어 있다고 가정합니다.
        int gradIdx = 1;
        for (const auto& line : *sysData.m_pLines) {
            double p_flow = std::abs(line.p_from); // 선로 흐름
            double p_limit = line.rateA / sysData.baseMVA; // 정격 용량 p.u.

            if (p_flow > p_limit) {
                xp_grad[gradIdx] = 2.0 * sigma * (p_flow - p_limit);
            } else {
                xp_grad[gradIdx] = 0.0;
            }
            gradIdx++;
        }
    }

    // LOSS
    void psOPF::computeLossGradients(int flag) {
        auto& sysData = m_pSystem->getSystemData();
        double baseMVA = sysData.baseMVA;

        if (flag == 0) { // 상태 변수 미분 (XGRD)
            // 1. 모선 전압에 대한 미분
            for (auto& bus : *sysData.m_pBuses) {
                double dLoss_dV = 0.0;
                // 해당 모선에 연결된 모든 선로(Branch) 순회
                for (auto& line : *sysData.m_pLines) {
                    if (line.from == bus.id || line.to == bus.id) {
                        double r = line.r; // 선로 저항
                        double v = bus.v_mag;
                        double p = line.p_from;
                        double q = line.q_from;
                        
                        // P_loss 미분 공식 적용 (V^3에 반비례)
                        dLoss_dV -= 2.0 * (p*p + q*q) * r / (v*v*v);
                    }
                }
                // 전압 상태 변수용 gradient 배열에 누적
            }
        } 
        else { // 제어 변수 미분 (RGRD)
            // 2. 변압기 탭에 대한 미분
            for (auto& trans : *sysData.m_pTransformers) {
                double r = trans.r;
                double a = trans.tap;
                double v = (*sysData.m_pBuses)[trans.from_idx].v_mag;
                double p = trans.p_from;
                double q = trans.q_from;

                // 탭 미분 공식 적용 (a^3에 반비례)
                double dLoss_dTap = -2.0 * (p*p + q*q) * r / (a*a*a * v*v);
                // 제어 변수용 gradient 배열에 저장
            }
        }
    }

    // PREDP
    bool psOPF::proceedPPart() {
        auto& generators = *m_pSystem->getSystemData().m_pGenerators;
        double maxAlpha = 9999.9;
        double epOut = 0.0001;

        // 1. 최대 이동 가능 거리(Alpha Limit) 계산
        for (size_t i = 0; i < generators.size(); ++i) {
            if (m_gradP[i] == 0.0) continue;

            double p_val = 0.0;
            double current_p = generators[i].p_gen;
            
            if (m_gradP[i] > 0.0) // 증가 방향 (상한선 체크)
                p_val = (generators[i].p_max - current_p) / m_gradP[i];
            else // 감소 방향 (하한선 체크)
                p_val = (current_p - generators[i].p_min) / std::abs(m_gradP[i]);

            maxAlpha = std::min(maxAlpha, p_val);
        }

        if (maxAlpha < epOut) {
            LOG_WARN("Alpha limit is too small. P-Part optimization might be converged.");
            return false; 
        }

        // 2. 최적의 이동 비율(RAMDA) 찾기 (피보나치 탐색 호출)
        double ramda = fibonacciSearch(1, maxAlpha); 
        LOG_INFO("P-Part Step: MaxAlpha = %.5f, Ramda = %.5f", maxAlpha, ramda);

        // 3. 실제 제어 변수 업데이트
        double stepSize = maxAlpha * ramda;
        for (size_t i = 0; i < generators.size(); ++i) {
            double deltaP = -m_gradP[i] * stepSize;
            generators[i].p_gen += deltaP;

            // 4. Shaping (경계치 정밀 조정)
            if (std::abs(generators[i].p_gen - generators[i].p_min) < 0.01)
                generators[i].p_gen = generators[i].p_min;
            else if (std::abs(generators[i].p_gen - generators[i].p_max) < 0.01)
                generators[i].p_gen = generators[i].p_max;
        }

        // 5. 슬랙 발전기 동기화 및 결과 확인
        syncSlackGenerator();
        double currentCost = evaluateCurrentObjective(1);
        
        return (ramda > m_eps_ramda); // RAMDA가 충분히 크면 계속 진행
    }

    // PRCEDQ
    bool psOPF::proceedQPart() {
        auto& sysData = m_pSystem->getSystemData();
        double maxAlpha = 9999.9;
        double epOut = 0.001;

        // 1. 최대 이동 가능 거리(Alpha Limit) 계산 (Tap & V_set)
        for (size_t i = 0; i < m_controlVarsQ.size(); ++i) {
            if (m_gradQ[i] == 0.0) continue;

            double p_val = 0.0;
            double current_u = m_controlVarsQ[i].val;
            
            if (m_gradQ[i] > 0.0) // 증가 방향 (상한 체크)
                p_val = (m_controlVarsQ[i].max - current_u) / m_gradQ[i];
            else // 감소 방향 (하한 체크)
                p_val = (current_u - m_controlVarsQ[i].min) / std::abs(m_gradQ[i]);

            maxAlpha = std::min(maxAlpha, p_val);
        }

        if (maxAlpha < epOut) {
            LOG_WARN("Q-Part Alpha limit is too small. Optimization converged.");
            return false; 
        }

        // 2. 최적의 이동 비율(RAMDA) 찾기 (FIBI - Loss 기준)
        double ramda = fibonacciSearch(0, maxAlpha); 
        LOG_INFO("[Q-Part] MaxAlpha: %.5f, Ramda: %.5f", maxAlpha, ramda);

        // 3. 실제 제어 변수(Tap, V_set) 업데이트
        double stepSize = maxAlpha * ramda;
        for (size_t i = 0; i < m_controlVarsQ.size(); ++i) {
            double deltaU = -m_gradQ[i] * stepSize;
            m_controlVarsQ[i].val += deltaU;

            // 4. Shaping & 객체 반영
            applyControlVarQToSystem(i, m_controlVarsQ[i].val);
        }

        // 5. 결과 평가 및 조류계산 동기화
        double currentLoss = evaluateCurrentObjective(0);
        
        return (ramda > m_eps_ramda); 
    }

    // SETUU
    void psOPF::applyControlVarsQ(const std::vector<double>& uu) {
        auto& sysData = m_pSystem->getSystemData();

        for (size_t i = 0; i < m_controlVarsQ.size(); ++i) {
            auto& ctrl = m_controlVarsQ[i];
            double newValue = uu[i];

            if (ctrl.type == ControlType::TRANSFORMER_TAP) {
                // 1. 변압기 탭 업데이트
                // sysData.m_pTransformers[ctrl.index].tap = newValue;
                applyTapToSystem(ctrl.index, newValue);
            } 
            else if (ctrl.type == ControlType::GENERATOR_VOLTAGE) {
                // 2. 발전기 전압(Vset) 업데이트
                // sysData.m_pBuses[ctrl.index].v_mag = newValue;
                applyVoltageToSystem(ctrl.index, newValue);
            }
        }
        
        LOG_DEBUG("Q-Part control variables (UU) have been decoded and applied to system.");
    }

    // SETUUP
    void psOPF::applyControlVarsP(const std::vector<double>& uup) {
        auto& sysData = m_pSystem->getSystemData();
        auto& generators = *sysData.m_pGenerators;

        for (size_t i = 0; i < m_controlVarsP.size(); ++i) {
            auto& ctrl = m_controlVarsP[i];
            double newValue = uup[i];

            if (ctrl.type == ControlType::GENERATOR_P) {
                // 1. 발전기 유효전력 출력 업데이트
                // ctrl.index는 해당 발전기의 vector 내 인덱스라고 가정
                generators[ctrl.index].p_gen = newValue;
                LOG_DEBUG("Generator at Bus %d updated to Pg = %.4f p.u.", 
                        generators[ctrl.index].bus_idx, newValue);
            } 
            else if (ctrl.type == ControlType::PHASE_SHIFTER_ANGLE) {
                // 2. 위상 변전기 각도 업데이트
                // sysData.m_pLines[ctrl.index].phase_shift = newValue;
                applyPhaseShiftToLine(ctrl.index, newValue);
            }
        }
        
        // 슬랙 모선은 제어 변수가 아니므로, 다른 발전기들의 P 변화에 맞춰 
        // 나중에 조류계산(Power Flow)을 통해 자동으로 수급 균형이 맞춰집니다.
        LOG_INFO("P-Part control variables (UUP) successfully applied.");
    }

    // UPOBJ
    double psOPF::calculateTotalFuelCost() {
        double totalCost = 0.0;
        auto& sysData = m_pSystem->getSystemData();
        auto& generators = *sysData.m_pGenerators;

        // 1. 일반 발전기 (Control Variables) 비용 계산
        for (size_t i = 0; i < m_controlVarsP.size(); ++i) {
            auto& ctrl = m_controlVarsP[i];
            if (ctrl.type != ControlType::GENERATOR_P) continue;

            auto& gen = generators[ctrl.index];
            double pg = gen.p_gen; // p.u. 단위

            // 제약 조건 검사 (Fortran의 102번 로직)
            if (pg < gen.p_min || pg > gen.p_max) {
                LOG_WARN("Generator at Bus %d exceeds limits (Pg: %.4f)", gen.bus_idx, pg);
                // 최적화 도중에는 STOP 대신 페널티로 처리하는 것이 일반적입니다.
            }

            // 비용 합산 (MW 단위 변환 고려: Pg * BaseMVA)
            double pg_mw = pg * sysData.baseMVA;
            totalCost += (gen.cost_a * pg_mw * pg_mw) + (gen.cost_b * pg_mw) + gen.cost_c;
        }

        // 2. 슬랙 발전기 (State Variable) 비용 계산
        // sysData.slackBusIdx를 사용하여 슬랙 발전기에 접근
        auto& slackGen = generators[sysData.slackBusIdx];
        double slack_pg_mw = slackGen.p_gen * sysData.baseMVA;
        
        totalCost += (slackGen.cost_a * slack_pg_mw * slack_pg_mw) + 
                    (slackGen.cost_b * slack_pg_mw) + 
                    slackGen.cost_c;

        return totalCost;
    }

    // XLMTP
    void psOPF::calculateLineFlowLimitsP() {
        auto& sysData = m_pSystem->getSystemData();
        auto& lines = *sysData.m_pLines;

        // J=1은 슬랙 발전기이므로 J=2(인덱스 1)부터 시작
        for (size_t j = 1; j < m_xpLimitHigh.size(); ++j) {
            // 실제 선로 데이터와 매핑 (XPLOC)
            int lineIdx = m_xPLocation[j]; 
            auto& line = lines[lineIdx];

            double S_max = line.rateA / sysData.baseMVA; // p.u. 정격 용량
            double P = std::abs(line.p_from);
            double Q = std::abs(line.q_from);

            bool isSafe = false;
            // 1. 안전 영역 체크 (Fortran 로직 이식)
            if (P <= 0.8 * S_max && Q <= 0.6 * S_max) isSafe = true;
            else if (P <= 0.7 * S_max && Q <= 0.7 * S_max) isSafe = true;
            else if (P <= 0.9 * S_max && Q <= 0.43 * S_max) isSafe = true;

            if (isSafe) {
                m_xpLimitHigh[j] = S_max;
            } else {
                // 2. 무효전력을 점유하고 남은 용량 계산
                double remainingSq = (S_max * S_max) - (Q * Q);
                m_xpLimitHigh[j] = (remainingSq > 0) ? std::sqrt(remainingSq) : 0.0;
            }

            // 3. 양방향 한계 설정
            m_xpLimitLow[j] = -m_xpLimitHigh[j];
        }
    }

    // XOBJ
    void psOPF::calculateQPartObjective(double& B, double& PNTY, double& powerLoss) {
        auto& sysData = m_pSystem->getSystemData();
        B = 0.0; PNTY = 0.0; PLOSS = 0.0;

        // 1. 페널티 계산 (State Variables)
        for (size_t j = 0; j < m_xQ.size(); ++j) {
            double val = m_xQ[j];
            double low = m_xlmtLow[j];
            double high = m_xlmtHigh[j];
            double sig = m_sigmaQ[j];

            if (val < low) {
                double diff = low - val;
                B += sig * diff * diff;
                PNTY += diff;
            } else if (val > high) {
                double diff = val - high;
                B += sig * diff * diff;
                PNTY += diff;
            }
        }

        // 2. 계통 손실 계산 (Transmission Loss)
        for (const auto& line : *sysData.m_pLines) {
            double vs = (*sysData.m_pBuses)[line.from_idx].v_mag;
            double vr = (*sysData.m_pBuses)[line.to_idx].v_mag;
            double g = line.g; // 컨덕턴스 (R / (R^2 + X^2))
            double theta = (*sysData.m_pBuses)[line.from_idx].v_ang - 
                        (*sysData.m_pBuses)[line.to_idx].v_ang;

            // 변압기 탭이 있다면 vs에 곱해줌 (Fortran의 TAPP 역할)
            if (line.is_transformer) {
                vs *= line.tap;
                theta += line.phase_shift;
            }

            // 테일러 근사 기반 손실 계산
            double cos_approx = 1.0 - (theta * theta) / 2.0;
            PLOSS += g * std::pow(vs - vr, 2) + 2.0 * vs * vr * g * (1.0 - cos_approx);
        }
    }

    // XPOBJ
    void psOPF::calculatePPartPenalty(double& B, double& PNTY) {
        auto& sysData = m_pSystem->getSystemData();
        B = 0.0;
        PNTY = 0.0;

        // 1. 슬랙 발전기 Pg 페널티 (XXP(1))
        auto& slackGen = (*sysData.m_pGenerators)[sysData.slackBusIdx];
        double pg = slackGen.p_gen;
        double p_min = m_xpLimitLow[0];  // XPLMTL(1)
        double p_max = m_xpLimitHigh[0]; // XPLMTH(1)
        double sig_slack = m_sigmaP[0];

        if (pg < p_min) {
            double diff = p_min - pg;
            B = sig_slack * diff * diff * 10.0; // 슬랙 가중치 10배
            PNTY = diff;
        } else if (pg > p_max) {
            double diff = pg - p_max;
            B = sig_slack * diff * diff * 10.0;
            PNTY = diff;
        }

        // 2. 송전선로 조류 페널티 (XXP(J), J=2...NPSTA)
        for (size_t j = 1; j < m_xpLimitHigh.size(); ++j) {
            double flow = m_xP[j]; // 현재 선로 조류 상태 변수
            double low = m_xpLimitLow[j];
            double high = m_xpLimitHigh[j];
            double sig = m_sigmaP[j];

            if (flow < low) {
                double diff = low - flow;
                B += sig * diff * diff;
                PNTY += diff;
            } else if (flow > high) {
                double diff = flow - high;
                B += sig * diff * diff;
                PNTY += diff;
            }
        }
    }

    // XXPSET
    void psOPF::updatePPartStateVariables() {
        auto& sysData = m_pSystem->getSystemData();
        auto& buses = *sysData.m_pBuses;
        auto& lines = *sysData.m_pLines;

        // 1. 첫 번째 상태 변수: 슬랙 모선의 총 유효전력 출력 (XXP[0])
        double slackP = 0.0;
        int slackIdx = sysData.slackBusIdx;

        // 슬랙 모선에 연결된 모든 선로의 흐름 합산
        for (const auto& line : lines) {
            if (line.from_idx == slackIdx) {
                slackP += line.p_from; // 나가는 조류
            } else if (line.to_idx == slackIdx) {
                slackP -= line.p_to;   // 들어오는 조류 (부호 주의)
            }
        }
        // 모선 부하(Load) 반영
        slackP += buses[slackIdx].p_load;
        m_xP[0] = slackP;

        // 2. 나머지 상태 변수: 주요 선로의 유효전력 흐름 (XXP[1...])
        for (size_t j = 1; j < m_xpLocation.size(); ++j) {
            int lineIdx = m_xpLocation[j];
            double p_from = std::abs(lines[lineIdx].p_from);
            double p_to = std::abs(lines[lineIdx].p_to);

            // 더 큰 값을 제약 조건 감시용 상태 변수로 선택
            m_xP[j] = std::max(p_from, p_to);
        }
    }

    // XXSET
    void psOPF::updateQPartStateVariables() {
        auto& sysData = m_pSystem->getSystemData();
        auto& buses = *sysData.m_pBuses;
        auto& lines = *sysData.m_pLines;

        for (size_t j = 0; j < m_xQ.size(); ++j) {
            int type = m_xQType[j];
            int loc = m_xQLocation[j]; // XLOC(J)

            switch (type) {
                case TYPE_Q_FLOW: // 332: 선로 무효전력 조류
                    m_xQ[j] = std::max(std::abs(lines[loc].q_from), std::abs(lines[loc].q_to));
                    break;

                case TYPE_VOLTAGE: // 334: 모선 전압
                    m_xQ[j] = buses[loc].v_mag;
                    break;

                case TYPE_GEN_Q: // 336: 발전기 무효전력 출력 (Qg)
                {
                    double sumQ = 0.0;
                    // 모선에 연결된 선로 조류 합산
                    for (const auto& line : lines) {
                        if (line.from_idx == loc) sumQ += line.q_from;
                        else if (line.to_idx == loc) sumQ -= line.q_to;
                    }
                    // Qg = Q_flow + Q_load - Q_shunt
                    m_xQ[j] = sumQ + buses[loc].q_load - buses[loc].q_shunt;
                    break;
                }
            }
        }
    }

    // PWRFLW
    bool PowerFlowSolver::runDecoupledNR() {
        for (int itc = 1; itc <= m_itMax; ++itc) {
            // 1. P-Theta Step
            computeMismatches(0); // pqinjc(0)
            std::vector<double> deltaTheta = solveLinearSystem(m_matrixP);
            
            int ka = 0;
            for (int i = 0; i < m_numBuses; ++i) {
                if (std::abs(deltaTheta[i]) > m_aEps) ka++;
                m_buses[i].angle += deltaTheta[i];
            }

            // 2. Q-V Step
            computeMismatches(1); // pqinjc(1)
            // 발전기 Q 한계 체크 및 행렬 재구성 로직 포함
            std::vector<double> deltaV = solveLinearSystem(m_matrixQ);
            
            int kv = 0;
            for (int i = 0; i < m_numBuses; ++i) {
                if (std::abs(deltaV[i]) > m_vEps) kv++;
                m_buses[i].v_mag += deltaV[i];
                
                // 전압 발산 체크
                if (m_buses[i].v_mag < 0.1 || m_buses[i].v_mag > 2.0) return false;
            }

            // 3. 수렴 체크
            if (ka == 0 && kv == 0) {
                calculateFinalBranchFlows(); // 762번 루프 로직
                LOG_INFO("Power Flow converged in %d iterations.", itc);
                return true;
            }
        }
        return false; // 최대 반복 횟수 초과
    }


    void psOPF::updateGeneratorPower(const std::vector<double>& gradients, double lambda) {
        auto& sysData = m_pSystem->getSystemData();
        int genIdx = 0;
        for (auto& gen : *sysData.m_pGenerators) {
            if (gen.bus_idx == sysData.slackBusIdx) continue;
            double deltaP = -lambda * gradients[genIdx++];
            gen.p_gen += deltaP;
            gen.p_gen = std::clamp(gen.p_gen, gen.p_min, gen.p_max); // pMin -> p_min
        }
    }

    double psOPF::findOptimalStepSize(std::function<double(double)> objFunc, double alphaL) {
        double a = 0.0, b = alphaL;
        std::vector<double> fbnc = { 1.0, 1.0 };
        double limit = 1.0 / m_alpha;
        while (fbnc.back() < limit) fbnc.push_back(fbnc[fbnc.size() - 1] + fbnc[fbnc.size() - 2]);

        int k = fbnc.size() - 1;
        double ratio = fbnc[k - 2] / fbnc[k];
        double x1 = a + ratio * (b - a), x2 = b - ratio * (b - a);
        double f1 = objFunc(x1), f2 = objFunc(x2);

        while (k > 2) {
            if (f1 < f2) { b = x2; x2 = x1; f2 = f1; ratio = fbnc[k - 3] / fbnc[k - 1]; x1 = a + ratio * (b - a); f1 = objFunc(x1); }
            else { a = x1; x1 = x2; f1 = f2; ratio = fbnc[k - 3] / fbnc[k - 1]; x2 = b - ratio * (b - a); f2 = objFunc(x2); }
            k--;
        }
        return ((a + b) / 2.0) / alphaL; 
    }

    std::vector<double> psOPF::computeReducedGradientsP() {
        auto& sysData = m_pSystem->getSystemData();
        std::vector<double> gradients;
        auto slackGenIt = std::find_if(sysData.m_pGenerators->begin(), sysData.m_pGenerators->end(),
            [&](const auto& g) { return g.bus_idx == sysData.slackBusIdx; });
        
        double slackPgMW = slackGenIt->p_gen * sysData.baseMVA;
        double slackGrad = 2.0 * slackGenIt->cost_a * slackPgMW + slackGenIt->cost_b;

        for (auto& gen : *sysData.m_pGenerators) {
            if (gen.bus_idx == sysData.slackBusIdx) continue;
            double pgMW = gen.p_gen * sysData.baseMVA;
            gradients.push_back((2.0 * gen.cost_a * pgMW + gen.cost_b) - slackGrad);
        }
        return gradients;
    }

    double psOPF::estimateCostAtStep(const std::vector<double>& gradients, double lambda) 
    {
        auto& sysData = m_pSystem->getSystemData();
        double estimatedTotalCost = 0.0;
        double estimatedNonSlackPgMW = 0.0; 

        // 1. 시스템의 총 유효전력 부하 합산 (이미 MW 단위인 ld.pl 사용)
        double totalLoadMW = 0.0;
        if (sysData.m_pLoads) {
            for (const auto& ld : *(sysData.m_pLoads)) {
                if (ld.status == 0) continue;
                // 💡 로그에서 315.0이 확인되었으므로 baseMVA를 곱하지 않고 그대로 더함
                totalLoadMW += ld.pl; 
            }
        }

        // 2. 일반 발전기들의 가상 출력(Pg) 변화 및 비용 계산
        int gradIdx = 0;
        if (sysData.m_pGenerators) {
            for (auto& gen : *(sysData.m_pGenerators)) 
            {
                if (gen.bus_idx == sysData.slackBusIdx) continue;

                // Pg_est(MW) = (현재 p.u. - lambda * 기울기) * 100
                double deltaP = -lambda * gradients[gradIdx++];
                double currentPgMW = gen.p_gen * sysData.baseMVA;
                double estPgMW = currentPgMW + (deltaP * sysData.baseMVA);

                // 제약 조건 적용
                estPgMW = std::clamp(estPgMW, gen.p_min * sysData.baseMVA, gen.p_max * sysData.baseMVA);

                // 비용 합산
                estimatedTotalCost += (gen.cost_a * estPgMW * estPgMW + gen.cost_b * estPgMW + gen.cost_c);
                estimatedNonSlackPgMW += estPgMW;
            }
        }

        // 3. 슬랙 발전기의 정확한 예상 출력 계산 (P_slack = P_load + P_loss - P_gens)
        double currentLossMW = m_pSolver->calculateTotalLoss() * sysData.baseMVA;
        double estSlackPgMW = (totalLoadMW + currentLossMW) - estimatedNonSlackPgMW;

        // 4. 슬랙 발전기 찾기 및 제약/비용 처리
        auto slackGenIt = std::find_if(sysData.m_pGenerators->begin(), sysData.m_pGenerators->end(), 
            [&](const auto& g) { return g.bus_idx == sysData.slackBusIdx; });

        if (slackGenIt != sysData.m_pGenerators->end()) {
            double sPmin = slackGenIt->p_min * sysData.baseMVA;
            double sPmax = slackGenIt->p_max * sysData.baseMVA;

            // 슬랙 발전기 출력 제약 패널티
            if (estSlackPgMW > sPmax) 
                estimatedTotalCost += m_penaltyWeight * std::pow(estSlackPgMW - sPmax, 2);
            else if (estSlackPgMW < sPmin) 
                estimatedTotalCost += m_penaltyWeight * std::pow(sPmin - estSlackPgMW, 2);
            
            // 슬랙 비용 합산
            double slackCost = (slackGenIt->cost_a * estSlackPgMW * estSlackPgMW + 
                                slackGenIt->cost_b * estSlackPgMW + 
                                slackGenIt->cost_c);

            estimatedTotalCost += slackCost;
        }

        return estimatedTotalCost;
    }   
    double psOPF::calculateLossWithPenalty() 
    { 
        return m_pSolver->calculateTotalLoss(); 
    }

    double psOPF::estimateLossAtStep(const std::vector<double>& gradients, double lambda) {
        auto& sysData = m_pSystem->getSystemData();
        double estLossDiff = 0.0, penalty = 0.0;
        int idx = 0;

        for (auto& gen : *sysData.m_pGenerators) {
            double currentGrad = gradients[idx++]; // 현재 발전기의 기울기 저장
            double deltaV = -lambda * currentGrad;
            
            double targetV = gen.v_set + deltaV;
            double estV = std::clamp(targetV, gen.v_min, gen.v_max);
            
            // 제약 조건을 벗어난 양에 대해 패널티 부여
            if (std::abs(estV - targetV) > 1e-6) {
                penalty += m_penaltyWeight * std::pow(targetV - estV, 2);
            }
            
            // dLoss = (dL/dV) * deltaV
            estLossDiff += currentGrad * deltaV;
        }
        
        double currentTotalLoss = m_pSolver->calculateTotalLoss();
        return (currentTotalLoss + estLossDiff) + penalty;
    }

    // 1. 콘솔에 최적화 요약 리포트 출력
    void psOPF::printOPFReport() {
        auto& sysData = m_pSystem->getSystemData();
        double finalCost = calculateCostWithPenalty();
        double finalLoss = m_pSolver->calculateTotalLoss();

        std::cout << "\n======================================================" << std::endl;
        std::cout << "             FINAL OPF OPTIMIZATION REPORT            " << std::endl;
        std::cout << "======================================================" << std::endl;
        std::cout << " Total Generation Cost : " << std::fixed << std::setprecision(2) << finalCost << " $/hr" << std::endl;
        std::cout << " Total System Loss     : " << std::fixed << std::setprecision(4) << finalLoss * sysData.baseMVA << " MW" << std::endl;
        std::cout << "------------------------------------------------------" << std::endl;
        std::cout << " [Generator Summary]" << std::endl;
        
        if (sysData.m_pGenerators) {
            for (const auto& gen : *(sysData.m_pGenerators)) {
                std::cout << " Bus " << std::setw(4) << gen.bus_id 
                        << " | Pg: " << std::setw(8) << gen.p_gen * sysData.baseMVA << " MW"
                        << " | Vg: " << std::setw(6) << gen.v_set << " p.u." << std::endl;
            }
        }
        std::cout << "======================================================" << std::endl;
    }

    // 2. 엑셀에서 확인 가능한 CSV 파일 저장
    void psOPF::saveResultToCSV(const std::string& filename) {
        
        const double M_PI = 3.14159265358979323846;

        auto& sysData = m_pSystem->getSystemData();
        std::ofstream file(filename);

        if (!file.is_open()) {
            LOG_ERROR("Failed to open CSV file for saving: %s", filename.c_str());
            return;
        }

        file << "Type,BusNo,Pg(MW),Qg(MVar),Vm(p.u.),Va(deg),Cost($/hr)\n";

        if (sysData.m_pGenerators) {
            for (const auto& gen : *(sysData.m_pGenerators)) {
                double pgMW = gen.p_gen * sysData.baseMVA;
                double qgMVar = gen.q_gen * sysData.baseMVA;
                double cost = gen.cost_a * pgMW * pgMW + gen.cost_b * pgMW + gen.cost_c;
                
                auto& bus = (*sysData.m_pBuses)[gen.bus_idx];
                file << "Generator," << gen.bus_id << "," << pgMW << "," << qgMVar << "," 
                    << bus.v_mag << "," << bus.v_ang * (180.0/M_PI) << "," << cost << "\n";
            }
        }
        file.close();
        LOG_INFO("OPF results saved to CSV: %s", filename.c_str());
    }

    // 3. 텍스트 파일 형식 리포트 저장
    void psOPF::saveResultToText(const std::string& filename) {
        auto& sysData = m_pSystem->getSystemData();
        std::ofstream file(filename);
        if (!file.is_open()) return;

        file << "==========================================================\n";
        file << "           psOPF : OPTIMIZATION FINAL REPORT              \n";
        file << "==========================================================\n";
        file << " Total Iterations : " << m_maxIter << "\n";
        file << " Final Total Cost : " << std::fixed << std::setprecision(2) << calculateCostWithPenalty() << " $/hr\n";
        file << " Final Total Loss : " << m_pSolver->calculateTotalLoss() * sysData.baseMVA << " MW\n";
        file << "----------------------------------------------------------\n";
        file << " BUS    Pg(MW)    Qg(MVar)   V(p.u.)   Cost($/h)\n";

        if (sysData.m_pGenerators) {
            for (const auto& gen : *(sysData.m_pGenerators)) {
                double pgMW = gen.p_gen * sysData.baseMVA;
                double cost = gen.cost_a * pgMW * pgMW + gen.cost_b * pgMW + gen.cost_c;
                file << std::setw(5) << gen.bus_id << "  "
                    << std::fixed << std::setprecision(2) << std::setw(8) << pgMW << "  "
                    << std::setw(8) << gen.q_gen * sysData.baseMVA << "  "
                    << std::setprecision(4) << std::setw(7) << (*sysData.m_pBuses)[gen.bus_idx].v_mag << "  "
                    << std::setprecision(2) << std::setw(10) << cost << "\n";
            }
        }
        file << "==========================================================\n";
        file.close();
        LOG_INFO("OPF summary report saved to TXT: %s", filename.c_str());
    }

    double psOPF::calculateVoltagePenalty() {
        auto& sysData = m_pSystem->getSystemData();
        double totalPenalty = 0.0;

        // 현재 반복 회차에 따른 페널티 강도 계산 (Sigma = SIGINA * SIGMTR^iter)
        // 메인 루프에서 m_currentSigma를 업데이트한다고 가정합니다.
        double sigma = m_currentSigma; 

        if (!sysData.m_pBuses) return 0.0;

        for (const auto& bus : *sysData.m_pBuses) {
            double v = bus.v_mag;
            double v_min, v_max;

            // 1. 모선 타입에 따른 한계치 설정 (발전기 모선 vs 부하 모선)
            // if (bus.type == BusType::GEN || bus.type == BusType::SLACK) {
            if (bus.type == 2 || bus.type == 3) {
                v_min = m_vmin_gen; // BLOGV
                v_max = m_vmax_gen; // BHIGV
            } else {
                v_min = m_vmin_load; // BLOBV
                v_max = m_vmax_load; // BHIBV
            }

            // 2. 위반량 계산 (Violation)
            double violation = 0.0;
            if (v < v_min) {
                violation = v_min - v;
            } else if (v > v_max) {
                violation = v - v_max;
            }

            // 3. 이차 페널티 가산 (Penalty = 0.5 * sigma * violation^2)
            if (violation > 0.0) {
                totalPenalty += 0.5 * sigma * (violation * violation);
            }
        }

        return totalPenalty;
    }

    double psOPF::calculateGenerationPenalty() {
        auto& sysData = m_pSystem->getSystemData();
        double totalPenalty = 0.0;
        
        // 현재 루프 회차에 따른 페널티 강도 (sigma = SIGINA * SIGMTR^iter)
        double sigma = m_currentSigma; 

        if (!sysData.m_pGenerators) return 0.0;

        for (const auto& gen : *sysData.m_pGenerators) {
            // 단위 주의: 모든 계산은 p.u. 기준으로 수행합니다.
            double p = gen.p_gen; 
            double p_min = gen.p_min; // 데이터 로드 시 p.u.로 변환되어 있어야 함
            double p_max = gen.p_max;

            double violation = 0.0;

            // 1. 위반량(Violation) 산출
            if (p < p_min) {
                violation = p_min - p;
            } else if (p > p_max) {
                violation = p - p_max;
            }

            // 2. 이차 페널티 계산 (Penalty = 0.5 * sigma * violation^2)
            if (violation > 0.0) {
                // PNTY 가중치가 별도로 있다면 곱해줍니다. (예: Fortran의 PNTY=100.0)
                totalPenalty += 0.5 * sigma * (violation * violation);
                
                if (gen.bus_idx == sysData.slackBusIdx) {
                    LOG_DEBUG("Slack Gen %d Violation: %.4f p.u.", gen.id, violation);
                }
            }
        }

        return totalPenalty;
    }

    double psOPF::calculateBranchPenalty() 
    {

        auto& sysData = m_pSystem->getSystemData();
        double totalPenalty = 0.0;
        double sigma = m_currentSigma; // SIGINA * SIGMTR^iter

        // 1. 송전선로(Lines) 용량 위반 체크
        if (sysData.m_pLines) {
            for (const auto& line : *sysData.m_pLines) {
                if (line.status == 0 || line.rate1 <= 0.0) continue;

                // 현재 선로에 흐르는 복소 전력 크기 (S = sqrt(P^2 + Q^2))
                // p_from, q_from 등은 updateBranchFlows()에서 계산된 값
                double s_from = std::sqrt(line.p_from * line.p_from + line.q_from * line.q_from);
                double s_to = std::sqrt(line.p_to * line.p_to + line.q_to * line.q_to);
                double s_max_flow = std::max(s_from, s_to) * sysData.baseMVA; // MW 또는 MVA 단위 변환

                // 위반량 계산 (현재 흐름이 허용 용량 rateA를 넘었는가?)
                if (s_max_flow > line.rate1) {
                    double violation = s_max_flow - line.rate1;
                    totalPenalty += 0.5 * sigma * (violation * violation);
                    
                    LOG_DEBUG("Line %d Overload: %.2f / %.2f MVA", line.id, s_max_flow, line.rate1);
                }
            }
        }

        // 2. 변압기(Transformers) 용량 위반 체크
        if (sysData.m_pTransformers) {
            for (const auto& trans : *sysData.m_pTransformers) {
                double rate = trans.windings->rata;
                if (trans.status == 0 || rate <= 0.0) continue;

                double s_from = std::sqrt(trans.p_from * trans.p_from + trans.q_from * trans.q_from);
                double s_to = std::sqrt(trans.p_to * trans.p_to + trans.q_to * trans.q_to);
                double s_max_flow = std::max(s_from, s_to) * sysData.baseMVA;

                if (s_max_flow > rate) {
                    double violation = s_max_flow - rate;
                    totalPenalty += 0.5 * sigma * (violation * violation);

                    LOG_DEBUG("Trans %d Overload: %.2f / %.2f MVA", trans.id, s_max_flow, rate);
                }
            }
        }

        return totalPenalty;
    }

    double psOPF::calculateFuelCost() {
        auto& sysData = m_pSystem->getSystemData();
        double totalFuelCost = 0.0;
        
        // FUELSC: Fortran 코드에 있던 연료비 스케일링 인자 (기본값 1.0)
        double fuelScale = m_fuel_scale; 

        if (!sysData.m_pGenerators) return 0.0;

        for (const auto& gen : *sysData.m_pGenerators) {
            // 1. p.u. 단위를 MW 단위로 변환 (Pg_mw = Pg_pu * BaseMVA)
            double pg_mw = gen.p_gen * sysData.baseMVA;

            // 2. 2차 비용 함수 계산: Cost = a*Pg^2 + b*Pg + c
            // gen.cost_a, cost_b, cost_c는 데이터 로드 시 저장된 계수들입니다.
            double cost = (gen.cost_a * pg_mw * pg_mw) + 
                        (gen.cost_b * pg_mw) + 
                        (gen.cost_c);

            // 3. 음수 비용 방지 및 스케일링 적용
            if (cost < 0.0) cost = 0.0;
            totalFuelCost += (cost * fuelScale);
        }

        return totalFuelCost;
    }
} // namespace Solve
} // namespace powerEngine
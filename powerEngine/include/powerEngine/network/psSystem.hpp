#pragma once
#include <vector>
#include <string>
#include <iostream>
#include <fstream>
#include <iomanip>

#include "../utils/Tokenizer.hpp"
#include "../utils/Logger.hpp"
#include "../entities/psBuses.hpp"
#include "../entities/psLoads.hpp"
#include "../entities/psLines.hpp"
#include "../entities/psGens.hpp"
#include "../entities/psAreas.hpp"
#include "../entities/psFACTs.hpp"
#include "../entities/psMultiSections.hpp"
#include "../entities/psMultiTermDCs.hpp"
#include "../entities/psOwners.hpp"
#include "../entities/psSwShunts.hpp"
#include "../entities/psTRs.hpp" 
#include "../entities/psTwoTermDCs.hpp"
#include "../entities/psZones.hpp"
#include "../maths/BpaSparseSolver.hpp"

namespace powerEngine {
namespace Network {   
    struct SystemData 
    {
        int numBuses = 0;
        int numLines = 0;
        int numTrs = 0;
        int numGens = 0;
        int numSwShunts = 0;
        int slackBusIdx = -1;
        double baseMVA = 100.0;    // BMVA
        double baseFrq = 60.0;
        int maxIter = 20;          // ITMAX: 최대 반복 횟수
        double epsilonP = 1e-4;    // AEPS: 유효전력 허용 오차
        double epsilonV = 1e-4;    // VEPS: 무효전력/전압 허용 오차

        // 💡 상정고장 분석 등에서 상태값 수정을 위해 const 제거됨!
        std::vector<Entity::Bus>* m_pBuses = nullptr;
        std::vector<Entity::Line>* m_pLines = nullptr;
        std::vector<Entity::Load>* m_pLoads = nullptr;       
        std::vector<Entity::Gen>* m_pGenerators = nullptr;
        std::vector<Entity::Transformer>* m_pTransformers = nullptr;
        std::vector<Entity::SwShunt>* m_pSwitchShunts = nullptr;

        // 💡 인덱싱 변수(mms, mxs, jcx, jcn)는 BpaSparseSolver로 이동되어 삭제됨
        
        // 보고서용 이름 매핑
        std::vector<std::string> busNames;

        void print(std::ostream& os = std::cout) const 
        { 
            os << "System [" << std::right << std::setw(6) << baseMVA << "] " 
               << std::left << std::setw(12) << numBuses << "\n";   
        }
    };

    class psSystem {
    public:
        psSystem() = default;
        ~psSystem() = default;

        void clear() {
        }

        void loadData(const std::string& filePath);
        void setSystemSize();
        bool readData(const std::string& filePath);
        void linkBuses();
      
        void finalizeLoading();
       
        const SystemData& getSystemData() const { return m_sysData; }   
        SystemData& getSystemData() { return m_sysData; }  
        const std::string getTitle1() const { return m_title1;}
        const std::string getTitle2() const { return m_title2;}
    private:
        Entity::psBuses m_busMgr;
        Entity::psLoads m_loadMgr;
        Entity::psLines m_lineMgr;
        Entity::psGens m_genMgr;
        Entity::psTRs m_transformerMgr;
        Entity::psAreas m_areaMgr;
        Entity::psSwShunts m_switchedShuntMgr;
        Entity::psOwners m_ownerMgr;
        Entity::psTwoTermDCs m_twodclineMgr;
        Entity::psZones m_zoneMgr;

        int m_ic = 0;             // IC: 변경 코드 (보통 0)

        int m_psse_rev = 32;      // REV: PSS/E 버전 (32)
        int m_xfrrat = 0;         // XFRRAT
        int m_nxfrat = 0;         // NXFRAT
         
        std::string m_title1;     // 첫 번째 제목 줄
        std::string m_title2;     // 두 번째 제목 줄

        SystemData m_sysData;
    };
} // namespace Network
} // namespace powerEngine
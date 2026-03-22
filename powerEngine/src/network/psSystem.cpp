
#include <fstream>
#include <iostream>
#include <string>
#include "powerEngine/network/psSystem.hpp"

namespace powerEngine {
namespace Network {
    // PSS/E RAW 파일의 섹션 순서 (v32 기준)
    enum class RawSection {
        Bus = 0, Load, FixedShunt, Generator, Branch, Transformer, Area,
        TwoTerminalDC, VSCDC, ImpedanceCorrection, MultiTerminalDC, MultiSectionLine,
        Zone, InterAreaTransfer, Owner, FACTS, SwitchedShunt, GNE, Done
    };

    inline const char* toString(RawSection section) {       
        switch (section) {
            case RawSection::Bus: return "Bus";
            case RawSection::Load: return "Load";
            case RawSection::FixedShunt: return "FixedShunt";
            case RawSection::Generator: return "Generator";
            case RawSection::Branch: return "Branch";
            case RawSection::Transformer: return "Transformer";
            case RawSection::Area: return "Area";
            case RawSection::TwoTerminalDC: return "TwoTerminalDC";
            case RawSection::VSCDC: return "VSCDC";
            case RawSection::ImpedanceCorrection: return "ImpedanceCorrection";
            case RawSection::MultiTerminalDC: return "MultiTerminalDC";
            case RawSection::MultiSectionLine: return "MultiSectionLine";
            case RawSection::Zone: return "Zone";
            case RawSection::InterAreaTransfer: return "InterAreaTransfer";
            case RawSection::Owner: return "Owner";
            case RawSection::FACTS: return "FACTS";
            case RawSection::SwitchedShunt: return "SwitchedShunt";
            case RawSection::GNE: return "GNE";
            case RawSection::Done: return "Done";
            default: return "Unknown";
        }
    }
    // SystemManager.cpp
    void psSystem::finalizeLoading() 
    {
        // --------------------------------------------------------
        // 1. SystemData에 매니저들의 원본 데이터 주소 연결 (세팅)
        // --------------------------------------------------------

        // 💡 const_cast를 이용해 매니저가 주는 const 포인터를 일반 포인터로 캐스팅합니다.
        // 💡 함수 앞에 '&' 기호를 붙여서 주소값(포인터)으로 만든 뒤 캐스팅합니다.
        m_sysData.m_pBuses        = const_cast<std::vector<Entity::Bus>*>(&m_busMgr.getBuses());
        m_sysData.m_pLines        = const_cast<std::vector<Entity::Line>*>(&m_lineMgr.getLines());
        m_sysData.m_pLoads        = const_cast<std::vector<Entity::Load>*>(&m_loadMgr.getLoads());
        m_sysData.m_pTransformers = const_cast<std::vector<Entity::Transformer>*>(&m_transformerMgr.getTransformers());
        m_sysData.m_pGenerators   = const_cast<std::vector<Entity::Gen>*>(&m_genMgr.getGenerators());
        m_sysData.m_pSwitchShunts = const_cast<std::vector<Entity::SwShunt>*>(&m_switchedShuntMgr.getSwitchedShunts());
        m_sysData.numBuses = m_sysData.m_pBuses->size();
        m_sysData.numLines = m_sysData.m_pLines->size();
        m_sysData.numTrs   = m_sysData.m_pTransformers->size();
        m_sysData.numGens  = m_sysData.m_pGenerators->size();
        m_sysData.numSwShunts = m_sysData.m_pSwitchShunts->size();
    

        if (m_sysData.slackBusIdx == -1 && m_sysData.m_pBuses) 
        {
            for (int i = 0; i < m_sysData.numBuses; ++i) {
                if ((*m_sysData.m_pBuses)[i].type == Entity::BusType::SLACK) { // 3: Slack Bus
                    m_sysData.slackBusIdx = i;
                    break;
                }
            }
        }
    }
     
    void psSystem::loadData(const std::string& filePath)
    {
        setSystemSize();
        if (!readData(filePath)) 
        {
            LOG_ERROR("Failed to read RAW file. Please check the path.\n");
            return;
        }
        linkBuses();
        finalizeLoading();
        LOG_INFO(" Load Data completed");
    }
    void psSystem::setSystemSize()
    {
        m_busMgr.reserve(100);
        m_loadMgr.reserve(30);
        m_lineMgr.reserve(100);
        m_genMgr.reserve(20);
        m_transformerMgr.reserve(20);
        m_areaMgr.reserve(10);
        m_twodclineMgr.reserve(10);
        m_switchedShuntMgr.reserve(20);
    }
    
    bool psSystem::readData(const std::string& filePath) 
    {
        
        std::ifstream file(filePath);

        if (!file.is_open()) 
        {
            LOG_ERROR("Failed to read RAW file. Please check %s.\n", filePath.c_str());
            return false;
        }

        std::string line;
        Util::Tokenizer tk;

        // ==========================================
        // 1. 헤더 파싱 (첫 3줄)
        // ==========================================
        if (std::getline(file, line)) {
            // 슬래시('/') 이후는 주석이므로 잘라냅니다.
            size_t commentPos = line.find('/');
            std::string dataPart = (commentPos != std::string::npos) ? line.substr(0, commentPos) : line;
            
            tk.init(dataPart, ',');
            
            tk.getAt(0, m_ic);
            tk.getAt(1, m_sysData.baseMVA);
            tk.getAt(2, m_psse_rev);
            tk.getAt(3, m_xfrrat);
            tk.getAt(4, m_nxfrat);
            tk.getAt(5, m_sysData.baseFrq);
            
            std::cout <<"\n"<< "[System Info] Base MVA: " << m_sysData.baseMVA 
                    << ", Rev: " << m_psse_rev 
                    << ", Freq: " << m_sysData.baseFrq << "Hz\n";
        }
        
        // --- 2. 두 번째 줄 파싱 (Title 1) ---
        if (std::getline(file, line)) {
            m_title1 = Util::Tokenizer::trim(line);
            std::cout << "[Title 1] " << m_title1 << "\n";
        }

        // --- 3. 세 번째 줄 파싱 (Title 2) ---
        if (std::getline(file, line)) {
            m_title2 = Util::Tokenizer::trim(line);
            std::cout << "[Title 2] " << m_title2 << "\n";
        }
        // ==========================================
        // 2. 본문 섹션별 데이터 파싱
        // ==========================================
        RawSection currentSection = RawSection::Bus;
        
        // 변압기 멀티라인 파싱용 버퍼
        std::vector<std::string> transformerBuffer;
        int expectedTransformerLines = 0;

        while (std::getline(file, line)) 
        {
            // Tokenizer의 고성능 trim 함수 사용
            std::string trimmed = Util::Tokenizer::trim(line);
            
            if (trimmed.empty()) continue;

            // 파일 종료 조건 ('Q' 또는 'q')
            if (trimmed == "Q" || trimmed == "q") {
                break;
            }

            // 구역(Section) 전환 조건: "0"으로 시작하고 그 뒤가 공백이거나 '/' 인 경우
            if (trimmed.front() == '0' && (trimmed.size() == 1 || trimmed[1] == ' ' || trimmed[1] == '/')) 
            {
                currentSection = static_cast<RawSection>(static_cast<int>(currentSection) + 1);
                transformerBuffer.clear();
                continue;
            }

            // 현재 구역에 맞게 해당 Manager로 문자열 전달
            switch (currentSection) {
                case RawSection::Bus:
                    m_busMgr.addBus(trimmed, tk);
                    break;

                case RawSection::Load:
                    m_loadMgr.addLoad(trimmed, tk); // 로드 매니저 구현 시 주석 해제
                    break;

                case RawSection::Generator:
                    m_genMgr.addGenerator(trimmed, tk);
                    break;

                case RawSection::Branch:
                    m_lineMgr.addBranch(trimmed, tk);
                    break;

                case RawSection::Transformer: {
                    // 첫 번째 줄에서 K 노드 값을 확인하여 2권선(4줄) / 3권선(5줄) 판별
                    if (transformerBuffer.empty()) {
                        tk.init(trimmed, ',');
                        int k = 0;
                        tk.getAt(2, k);
                        expectedTransformerLines = (k == 0) ? 4 : 5;
                    }

                    transformerBuffer.push_back(trimmed);

                    // 예상된 줄 수를 모두 읽었으면 TransformerManager에 추가 후 버퍼 초기화
                    if (static_cast<int>(transformerBuffer.size()) == expectedTransformerLines) {
                        m_transformerMgr.addTransformer(transformerBuffer, tk);
                        transformerBuffer.clear();
                    }
                    break;
                }

                case RawSection::SwitchedShunt:
                    m_switchedShuntMgr.addSwitchedShunt(trimmed, tk);
                    break;

                case RawSection::Area:
                    m_areaMgr.addArea(trimmed, tk);
                    break;

                case RawSection::Owner:
                    m_ownerMgr.addOwner(trimmed, tk);
                    break;

                case RawSection::Zone:
                    m_zoneMgr.addZone(trimmed, tk);
                    break;

                default:
                    LOG_INFO("Missed the setting Data : %s", toString(currentSection));
                    break;
            }
        }

        LOG_INFO(" Data reading completed. Total buses parsed: %d\n",  m_busMgr.getBuses().size());
        return true;
    }
    
    void psSystem::linkBuses()
    {
        m_lineMgr.linkBuses(m_busMgr);
        m_loadMgr.linkBuses(m_busMgr);
        m_genMgr.linkBuses(m_busMgr);
        m_transformerMgr.linkBuses(m_busMgr);
        m_switchedShuntMgr.linkBuses(m_busMgr);
    }


} // namespcae Network
} // namespace powerEngine

#include <fstream>
#include <iomanip>
#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psGens.hpp"


namespace powerEngine {
namespace Entity {
    void Bus::set_data(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');

        tk.getAt(0, id);
        tk.getAt(1, name);
        tk.getAt(2, base_kv);
        int typ;
        tk.getAt(3, typ);
        if(typ == 1) type = BusType::PQ;
        else if(typ == 2 ) type = BusType::PV;
        else if(typ == 3 ) type = BusType::SLACK;
        else type = BusType::ISOLATED;

        tk.getAt(4, area);
        tk.getAt(5, zone);
        tk.getAt(6, owner);       
        tk.getAt(7, v_mag);
        tk.getAt(8, v_ang);
 
        if (!name.empty() && name.front() == '\'') 
        {
            name.erase(0, 1);
            if (!name.empty() && name.back() == '\'') name.pop_back();
        }   

     }
    void psBuses::addBus(const std::string& line, Util::Tokenizer& tk) {
        // 1. 새로운 Bus 객체 생성 및 데이터 파싱
        Bus newBus;
        newBus.set_data(line, tk);

        // 2. 이미 존재하는 모선 번호인지 중복 검사 (안전성 확보)
        if (m_id_to_idx.find(newBus.id) != m_id_to_idx.end()) {
            std::cerr << "[WARNING] Duplicate bus ID exists: ID " << newBus.id << "\n";
            return;
        }

        // 3. 내부 인덱스(0-based) 계산
        int internalIndex = static_cast<int>(m_buses.size());

        // 4. 외부 ID -> 내부 인덱스 매핑 저장 (아주 중요함!)
        m_id_to_idx[newBus.id] = internalIndex;

        // 5. 슬랙(Slack) 모선인 경우 인덱스 기록 (향후 조류 계산 기준점)
        if (newBus.isSlack()) {
            swing_bus_idx = internalIndex;
        }

        // 6. 배열에 최종 저장
        m_buses.push_back(newBus);
    }

    int psBuses::addVirtualBus(const std::string& name, double vm, double va) {
        Bus starBus;
        
        // 1. 가상 모선 식별자 설정
        // 실제 RAW 파일의 모선 번호와 겹치지 않도록 -1 또는 0 등으로 설정합니다.
        starBus.id = -1; 
        starBus.name = name;
        
        // 2. 물리적 속성 설정
        starBus.type = BusType::PQ;      // PQ Bus
        starBus.v_mag = vm;    // 초기 전압 (VMSTAR)
        starBus.v_ang = va;    // 초기 위상 (ANSTAR)
        
        // 3. 기본값 설정 (추후 TransformerManager에서 i_idx의 값을 복사해올 수 있음)
        starBus.area = 1;
        starBus.zone = 1;
        starBus.base_kv = 0.0; // Star point는 물리적 전압 베이스가 모호하므로 0 또는 계산된 값 사용

        // 4. 컨테이너에 추가
        m_buses.push_back(std::move(starBus));
        
        // 5. 새로 생성된 모선의 인덱스(마지막 요소) 반환
        return static_cast<int>(m_buses.size() - 1);
    }

    Bus& psBuses::getBus(int index) 
    {
        validateIndex(index);
        return m_buses[index];
    }

    const Bus& psBuses::getBus(int index) const 
    {
        validateIndex(index);
        return m_buses[index];
    }

    void psBuses::updateSwingBus(std::vector<Bus>& buses, std::vector<Gen>& generators, 
                                          int& nsw_idx, int& mg_sw_idx) {
        // 가장 큰 발전량을 가진 모선을 새로운 스윙 모선으로 선정
        double p_max = -1.0;
        int best_gen_idx = -1;

        for (size_t i = 0; i < generators.size(); ++i) {
            if (generators[i].p_gen > p_max) {
                p_max = generators[i].p_gen;
                best_gen_idx = i;
            }
        }

        if (best_gen_idx != -1) {
            mg_sw_idx = best_gen_idx;
            nsw_idx = generators[best_gen_idx].bus_idx;
            generators[best_gen_idx].status = 2; // Swing Type
            std::cout << "*** WARNING: NEW SWING BUS " << buses[nsw_idx].id << " ASSIGNED ***\n";
        }
    }

} // namespace Entity
} // namespace powerEngine
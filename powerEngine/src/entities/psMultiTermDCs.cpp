#include "powerEngine/entities/psBuses.hpp"
#include "powerEngine/entities/psMultiTermDCs.hpp"

namespace powerEngine {
namespace Entity {
    void MultiTerminalDcLine::parseRecord1(const std::string& line, Util::Tokenizer& tk) {
        tk.init(line, ',');
        int n = tk.getSize();
        if (n > 0) tk.getAt(0, i);
        if (n > 1) tk.getAt(1, n_conv);
        if (n > 2) tk.getAt(2, n_dcbs);
        if (n > 3) tk.getAt(3, n_dcln);
        if (n > 4) tk.getAt(4, mdc);
        if (n > 5) tk.getAt(5, v_conv);
        if (n > 6) { /* VCMOD 파싱 - 필요시 멤버 추가 */ }
        if (n > 7) tk.getAt(7, v_convn);
    }

    void MultiTerminalDcLine::addConverter(const std::string& line, Util::Tokenizer& tk) {
        MtdcConverter c;
        tk.init(line, ',');
        // ... tk.getAt을 사용하여 IB, N, ANGMX... 순서대로 파싱 (전술한 패턴과 동일)
        converters.push_back(std::move(c));
    }
    
    void MultiTerminalDcLine::addDcBus(const std::string& line, Util::Tokenizer& tk) 
    {
        // 1. 쉼표(,)를 구분자로 하여 Tokenizer를 초기화합니다.
        tk.init(line, ',');

        // 2. 파싱한 데이터를 담을 구조체 생성 및 기본값 세팅
        // (PSS/E 데이터 특성상 뒤쪽 데이터가 생략될 수 있으므로 기본값을 미리 깔아둡니다)
        MtdcBus dc_bus;
        dc_bus.ib = 0;
        dc_bus.ia = 1;
        dc_bus.zone = 1;
        dc_bus.name = "";
        dc_bus.idc2 = 0;
        dc_bus.r_grnd = 0.0;
        dc_bus.owner = 1;

        // 3. getAt(인덱스, 변수명)을 사용하여 순서대로 값을 꺼냅니다.
        // PSS/E MTDC Record 3 (DC Bus) 규격에 맞춘 인덱스입니다.
        tk.getAt(0, dc_bus.idc);      // IDC: DC 모선 번호 (필수)
        tk.getAt(1, dc_bus.ib);       // IB: 접지용 AC 모선 번호
        tk.getAt(2, dc_bus.ia);       // IA: Area 번호
        tk.getAt(3, dc_bus.zone);     // ZONE: Zone 번호
        tk.getAt(4, dc_bus.name);     // NAME: DC 모선 이름 (작은따옴표 포함 가능성 있음)
        tk.getAt(5, dc_bus.idc2);     // IDC2: 다른 접지 연결 DC 모선
        tk.getAt(6, dc_bus.r_grnd);   // RGRND: 접지 저항
        tk.getAt(7, dc_bus.owner);    // OWNER: 소유자 번호

        // 4. 파싱된 DC 모선 데이터를 부모의 리스트에 추가합니다.
        dc_buses.push_back(dc_bus);
    }

    void MultiTerminalDcLine::addDcLink(const std::string& line, Util::Tokenizer& tk) {
        MtdcLink lnk;
        tk.init(line, ',');
        tk.getAt(0, lnk.idc);
        
        int j_val;
        tk.getAt(1, j_val);
        if (j_val < 0) {
            lnk.jdc = -j_val;
            lnk.is_metered_j = true; // 음수면 J측이 Metered end
        } else {
            lnk.jdc = j_val;
        }
        // ... RDC, LDC 파싱
        dc_links.push_back(std::move(lnk));
    }

    void psMultiTermDCs::loadMultiTerminal(std::istream& is, Util::Tokenizer& tk) 
    {
        std::string line;
        while (std::getline(is, line)) {
            tk.init(line, ',');
            int id = 0;
            tk.getAt(0, id);
            if (id == 0) break;

            MultiTerminalDcLine mtdc;
            mtdc.parseRecord1(line, tk);

            // NCONV 만큼 컨버터 레코드 읽기
            for (int j = 0; j < mtdc.n_conv; ++j) {
                if (std::getline(is, line)) mtdc.addConverter(line, tk);
            }
            // NDCBS 만큼 DC 버스 레코드 읽기
            for (int j = 0; j < mtdc.n_dcbs; ++j) {
                if (std::getline(is, line)) mtdc.addDcBus(line, tk);
            }
            // NDCLN 만큼 DC 링크 레코드 읽기
            for (int j = 0; j < mtdc.n_dcln; ++j) {
                if (std::getline(is, line)) mtdc.addDcLink(line, tk);
            }

            m_multiTermDcLines.push_back(std::move(mtdc));
        }
    }
} // namespace Entity
} // namespace powerEngine
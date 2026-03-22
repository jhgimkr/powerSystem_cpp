#include "powerEngine/entities/psFACTs.hpp"
#include "powerEngine/entities/psBuses.hpp"

namespace powerEngine {
namespace Entity {
    void FACTs::parse(const std::string& line, Util::Tokenizer& tk) 
    {
        tk.init(line, ',');
        int nTok = tk.getSize();

        // 기본값 설정
        j = 0; mode = 1; p_des = 0.0; q_des = 0.0; v_set = 1.0;
        sh_mx = 9999.0; tr_mx = 9999.0; vt_mn = 0.9; vt_mx = 1.1;
        vs_mx = 1.0; i_mx = 0.0; lin_x = 0.05; rm_pct = 100.0;
        owner = 1; set1 = 0.0; set2 = 0.0; vs_ref = 0;

        if (nTok > 0) tk.getAt(0, n);
        if (nTok > 1) tk.getAt(1, i);
        if (nTok > 2) tk.getAt(2, j);
        if (nTok > 3) tk.getAt(3, mode);
        if (nTok > 4) tk.getAt(4, p_des);
        if (nTok > 5) tk.getAt(5, q_des);
        if (nTok > 6) tk.getAt(6, v_set);
        if (nTok > 7) tk.getAt(7, sh_mx);
        if (nTok > 8) tk.getAt(8, tr_mx);
        if (nTok > 9) tk.getAt(9, vt_mn);
        if (nTok > 10) tk.getAt(10, vt_mx);
        if (nTok > 11) tk.getAt(11, vs_mx);
        if (nTok > 12) tk.getAt(12, i_mx);
        if (nTok > 13) tk.getAt(13, lin_x);
        if (nTok > 14) tk.getAt(14, rm_pct);
        if (nTok > 15) tk.getAt(15, owner);
        if (nTok > 16) tk.getAt(16, set1);
        if (nTok > 17) tk.getAt(17, set2);
        if (nTok > 18) tk.getAt(18, vs_ref);
    }

    void psFACTs::linkBuses(const psBuses& busMgr) 
    {
        for (auto& fd : m_devices) {
            fd.i_idx = busMgr.toInternal(fd.i);
            if (fd.j > 0) {
                fd.j_idx = busMgr.toInternal(fd.j);
            }
            // Master/Slave 관계 정합성 체크 (N, N+1 관계)
            // 구현 로직 추가 가능
        }
    }
} // namespace Entity
} // namespace powerEngine
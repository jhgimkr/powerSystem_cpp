
#include "powerEngine/entities/psTRs.hpp"
#include "powerEngine/entities/psBuses.hpp"

namespace powerEngine {
namespace Entity {
    void TransformerWinding::parse(const std::string& line, Util::Tokenizer& tk) {
            tk.init(line, ',');
            tk.getAt(0, windv);  
            tk.getAt(1, nomv);  
            tk.getAt(2, ang);
            tk.getAt(3, rata);   
            tk.getAt(4, ratb);   
            tk.getAt(5, ratc);
            tk.getAt(6, control_mode);    
            tk.getAt(7, control_bus_id);
            tk.getAt(8, tap_max);    
            tk.getAt(9, tap_min);
            tk.getAt(10, v_max);   
            tk.getAt(11, v_min);
            tk.getAt(12, no_of_tap);   
            tk.getAt(13, tab_imp_table);
            tk.getAt(14, cr);    
            tk.getAt(15, cx);
    }
        
    void TransformerWinding::print(std::ostream& os) const 
    {
            os << "windv : " << std::right << std::setw(12) << std::fixed << std::setprecision(6) << windv
                <<" nomv :" << std::right << std::setw(8) << std::fixed << std::setprecision(3) << nomv
                <<" ang : " << std::right << std::setw(8) << std::fixed << std::setprecision(3)<< ang
                <<" mode : " <<  std::right << std::setw(8) << control_mode
                <<" ctl bus :" << std::right << std::setw(8) << control_bus_id
                <<" tap max : " << std::right << std::setw(12) << std::fixed << std::setprecision(6) << tap_max
                <<" tap min : " << std::right << std::setw(12) << std::fixed << std::setprecision(6) << tap_min
                <<" vmax : " << std::right << std::setw(12) << std::fixed << std::setprecision(6) << v_max
                <<" vmin : " << std::right << std::setw(12) << std::fixed << std::setprecision(6) << v_min 
                << "\n";
    }
       
    void Transformer::parseRecord1(const std::string& line, Util::Tokenizer& tk) 
        {
            tk.init(line, ',');
            tk.getAt(0, from_bus_id); 
            tk.getAt(1, to_bus_id); 
            tk.getAt(2, ter_bus_id); // k가 0이면 2권선
            tk.getAt(3, ckt); 
            tk.getAt(4, cw); 
            tk.getAt(5, cz);
            tk.getAt(6, cm); 
            tk.getAt(7, mag1); 
            tk.getAt(8, mag2);
            tk.getAt(9, nmetr); 
            tk.getAt(10, name); 
            tk.getAt(11, status);
            tk.getAt(10, oi); 
            tk.getAt(11, fi);          
            // 이름 정제
            if (!name.empty() && name.front() == '\'') {
                name.erase(0, 1);
                if (!name.empty() && name.back() == '\'') name.pop_back();
            }
    }

        
    void Transformer::parseRecord2(const std::string& line, Util::Tokenizer& tk) 
        {
            tk.init(line, ',');
            tk.getAt(0, r12); 
            tk.getAt(1, x12); 
            tk.getAt(2, sbase12);
            
            // 3권선인 경우에만 추가 데이터 존재
            if (isThreeWinding()) {
                tk.getAt(3, r23); 
                tk.getAt(4, x23); 
                tk.getAt(5, sbase23);
                tk.getAt(6, r31); 
                tk.getAt(7, x31); 
                tk.getAt(8, sbase31);
                tk.getAt(9, vmstar); 
                tk.getAt(10, anstar);
            }
        }
    void Transformer::prepareImpedance(double systemBaseMVA) 
    {
        std::complex<double> z12_pu, z23_pu, z31_pu;

        // 1. CZ 코드에 따른 Winding-to-Winding 임피던스의 System Base pu 환산
        auto convertToSystemPu = [&](double R, double X, double sbase_winding, int cz_code) {
            std::complex<double> z_res;
            
            if (cz_code == 1) {
                // CZ = 1: 이미 System Base pu임 (환산 불요)
                z_res = {R, X};
            } 
            else if (cz_code == 2) {
                // CZ = 2: Machine Base pu -> System Base pu 환산
                // Z_sys = Z_mach * (S_sys / S_mach)
                double scale = systemBaseMVA / sbase_winding;
                z_res = std::complex<double>(R, X) * scale;
            } 
            else if (cz_code == 3) {
                // CZ = 3: R은 Load Loss (Watts), X는 Impedance Magnitude (pu on SBASE1-2)
                // R_pu = (Loss_watts / 1e6) / S_base_winding
                double r_pu_mach = (R / 1.0e6) / sbase_winding;
                // X_pu_mach = sqrt(Z_mag^2 - R_pu^2)
                double x_pu_mach = std::sqrt(std::max(0.0, std::pow(X, 2) - std::pow(r_pu_mach, 2)));
                
                double scale = systemBaseMVA / sbase_winding;
                z_res = std::complex<double>(r_pu_mach, x_pu_mach) * scale;
            }
            return z_res;
        };

        // 각 권선 간 임피던스 환산
        z12_pu = convertToSystemPu(r12, x12, sbase12, cz);
        
        if (isThreeWinding()) {
            z23_pu = convertToSystemPu(r23, x23, sbase23, cz);
            z31_pu = convertToSystemPu(r31, x31, sbase31, cz);

            // 2. Star (Y) 결선 임피던스로 변환 (Star-Delta Transformation)
            z1_star = 0.5 * (z12_pu + z31_pu - z23_pu);
            z2_star = 0.5 * (z12_pu + z23_pu - z31_pu);
            z3_star = 0.5 * (z23_pu + z31_pu - z12_pu);
        } else {
            // 2권선 변압기는 z12_pu가 전체 임피던스임 (Star 변환 불요, 바로 사용)
            z1_star = z12_pu;
            z2_star = 0.0;
            z3_star = 0.0;
        }
    }    
       
    void Transformer::print(std::ostream& os) const 
        { 
            os << "TR | fr " << std::right << std::setw(6) << from_bus_id << " : " << from_bus_idx
               << "| to " << std::right << std::setw(6) << to_bus_id << " : " << to_bus_idx  
               << "| tr " <<std::right << std::setw(6) << ter_bus_id << " : " << ter_bus_idx 
               << "| r12 " << std::right << std::setw(12) << std::fixed << std::setprecision(6) << r12
               << "| x12 " << std::right << std::setw(12) << std::fixed << std::setprecision(6)<< x12
               << "| sbase12 " << std::right << std::setw(12) << std::fixed << std::setprecision(2)<< sbase12 <<"\n";  
            if (isThreeWinding()) {
                os << "| r23 " << std::right << std::setw(12) << std::fixed << std::setprecision(6)<< r23
                    << "| x23 " << std::right << std::setw(12) << std::fixed << std::setprecision(6)<< x23
                    << "| sbase23 " << std::right << std::setw(12) << std::fixed << std::setprecision(2)<< sbase23   
                    << "| r31 " << std::right << std::setw(12) << std::fixed << std::setprecision(6)<< r31
                    << "| x31 " << std::right << std::setw(12) << std::fixed << std::setprecision(6)<< x31
                    << "| sbase31 " << std::right << std::setw(12) << std::fixed << std::setprecision(2)<< sbase31 <<"\n"; 
            }            
            windings[0].print(os);
            windings[1].print(os);
            if (isThreeWinding()) windings[2].print(os);

    }
    void psTRs::addTransformer(const std::vector<std::string>& lines, Util::Tokenizer& tk) 
    {
        if (lines.size() < 4) return;

        Transformer tr;
        
        // 1. 기본 정보 및 k값 확인 (Record 1)
        tr.parseRecord1(lines[0], tk);

        // 2. 임피던스 정보 (Record 2)
        tr.parseRecord2(lines[1], tk);

        // 3. 권선 데이터 (Record 3, 4, [5])
        // windings[0], [1], [2]는 앞서 만든 TransformerWinding의 parse를 사용
        tr.windings[0].parse(lines[2], tk);
        tr.windings[1].parse(lines[3], tk);
        
        if (tr.isThreeWinding() && lines.size() >= 5) {
            tr.windings[2].parse(lines[4], tk);
        }

        m_transformers.push_back(std::move(tr));
    }

    void psTRs::linkBuses(const psBuses& busMgr) 
    {
        for (auto& tr : m_transformers) {
            // 1. 기본 접속 모선 인덱스 매핑
            tr.from_bus_idx = busMgr.toInternal(tr.from_bus_id);
            tr.to_bus_idx = busMgr.toInternal(tr.to_bus_id);
            
            // 3권선인 경우에만 K 모선 매핑
            if (tr.isThreeWinding()) {
                tr.ter_bus_idx = busMgr.toInternal(tr.ter_bus_id);
                if (tr.ter_bus_idx == -1) {
                    std::cerr << "[Error] Transformer Winding 3 Bus " << tr.ter_bus_id << " not found.\n";
                }
            }

            // 기본 접속 모선 유효성 체크
            if (tr.from_bus_idx == -1 || tr.to_bus_idx == -1) {
                std::cerr << "[Error] Transformer at Bus " << tr.from_bus_id << "-" << tr.to_bus_id << " link failed.\n";
                tr.status = 0; // 연결 실패 시 운전 정지 처리
            }

            // 2. 각 권선별 제어 대상 모선(CONT) 인덱스 매핑
            // 변압기는 각 권선마다 독립적으로 다른 모선의 전압을 제어할 수 있습니다.
            for (int w = 0; w < 3; ++w) {
                // 3권선이 아닌데 3번째 권선을 체크하지 않도록 방지
                if (w == 2 && !tr.isThreeWinding()) break;

                int contId = tr.windings[w].control_bus_id;
                if (contId != 0) {
                    // PSS/E 명세: CONT가 음수면 Winding 1측, 양수면 2/3측 의미 (절댓값으로 검색)
                    tr.windings[w].control_bus_idx = busMgr.toInternal(std::abs(contId));
                    
                    if (tr.windings[w].control_bus_idx == -1) {
                        std::cerr << "[Warning] Transformer Winding " << (w + 1) 
                                << " control bus " << contId << " not found.\n";
                    }
                }
            }
        }
    }

    void psTRs::prepareForAnalysis(psBuses& busMgr, double systemBaseMVA) 
    {
        for (auto& tr : m_transformers) {
            // [Step 1] 단위 환산 및 Star 임피던스 계산
            tr.prepareImpedance(systemBaseMVA);

            // [Step 2] 3권선인 경우 가상 모선(Star Point) 추가
            if (tr.isThreeWinding()) {
                std::string starBusName = "'" + tr.name + "_STAR'";
                
                // BusManager에 가상 모선을 추가하고 생성된 인덱스를 저장
                // VMSTAR, ANSTAR는 Record 2에서 읽어온 가상 모선 초기 전압값
                tr.star_bus_idx = busMgr.addVirtualBus(starBusName, tr.vmstar, tr.anstar);
                
                // 생성된 가상 모선에 소속 정보(Area, Zone) 동기화
                const Bus& busI = busMgr.getBus(tr.from_bus_idx);
                Bus& starBus = busMgr.getBus(tr.star_bus_idx);
                
                starBus.area = busI.area;
                starBus.zone = busI.zone;
                starBus.base_kv = busI.base_kv; // 보통 1번 권선 전압을 기준으로 설정
            }
        }
    }

    void psTRs::adjustTap(
        std::vector<Bus>& buses,
        std::vector<Transformer>& transformers,
        const std::vector<double>& xq_bus,
        double v_eps, double tap_eps, int itc, int iprint) 
    {
        if (iprint > 0) std::cout << "SUBROUTINE ADJTAP (LTC Tap Adjustment)\n";

        for (auto& xfmr : transformers) {
            // 1. 최소/최대 탭이 같으면 조정 불가능
            if (xfmr.tap_min >= xfmr.tap_max) continue;

            int n = xfmr.from_bus_idx;
            int k = xfmr.control_bus_idx;
            double v_ltc = buses[k].v_mag; // 현재 제어 대상 모선 전압
            double tap_delta = 0.0;

            // 2. 탭 조정 방향 결정 (Sensitivity 및 Limit 체크)
            if (xfmr.tap <= xfmr.tap_min) {
                // 최소 탭인데 이미 전압이 충분하거나 방향이 반대면 스킵
                if (!xfmr.side_to && v_ltc >= xfmr.v_target) continue;
                if (xfmr.side_to && v_ltc <= xfmr.v_target) continue;
                tap_delta = v_eps;
            } 
            else if (xfmr.tap >= xfmr.tap_max) {
                // 최대 탭인데 이미 전압이 충분하거나 방향이 반대면 스킵
                if (!xfmr.side_to && v_ltc <= xfmr.v_target) continue;
                if (xfmr.side_to && v_ltc >= xfmr.v_target) continue;
                tap_delta = -v_eps;
            } 
            else {
                // 일반적인 경우: 감도계수(XQ)를 이용하여 탭 변화량 계산
                tap_delta = xq_bus[n] / tap_eps;
                if (!xfmr.side_to) tap_delta = -tap_delta;
            }

            // 3. 탭 업데이트 및 출력
            double new_tap = xfmr.tap + tap_delta;

            if (iprint > 0) {
                printf("XFMR %3d BUS:%d V:%.4f TGT:%.4f TAP:%.4f MIN:%.4f MAX:%.4f\n",
                    itc, buses[n].id, v_ltc, xfmr.v_target, new_tap, xfmr.tap_min, xfmr.tap_max);
            }

            // 4. 전압 보정 로직
            if (new_tap <= xfmr.tap_min) {
                xfmr.tap = xfmr.tap_min;
            } 
            else if (new_tap >= xfmr.tap_max) {
                xfmr.tap = xfmr.tap_max;
            } 
            else {
                xfmr.tap = new_tap;
                // 제어 대상 모선과 변압기 위치 모선이 다른 경우 전압 비율 보정
                if (n != k) {
                    if (std::abs(v_ltc - xfmr.v_target) > tap_eps) {
                        buses[n].v_mag = buses[n].v_mag * (xfmr.v_target / v_ltc);
                    }
                }
                buses[k].v_mag = xfmr.v_target;
            }
        }
    }
    
} // namespace Entity
} // namespace powerEngine
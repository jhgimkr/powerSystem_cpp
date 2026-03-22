
#include <cmath>
#include <iostream>
#include <fstream>
#include <iomanip>
#include <algorithm> // 💡 std::sort 사용을 위해 추가
#include "powerEngine/maths/BpaSparseSolver.hpp"
#include "powerEngine/utils/Logger.hpp"

namespace powerEngine {
namespace Math {
    // 💡 1. 2x2 블록 역행렬 계산
    bool BpaSparseSolver::invert22(Matrix22& d) 
    {
        double det = d(0, 0) * d(1, 1) - d(0, 1) * d(1, 0);
        if (std::abs(det) < 1e-15) return false; 
        
        double invDet = 1.0 / det;
        double tmp00 = d(1, 1) * invDet;
        d(0, 1) = -d(0, 1) * invDet;
        d(1, 0) = -d(1, 0) * invDet;
        d(1, 1) = d(0, 0) * invDet;
        d(0, 0) = tmp00;
        return true;
    }
    
    void BpaSparseSolver::resetMatrix() 
    {
        // 회원님의 Matrix22 구조체에 있는 setZero()를 이용해 모든 방을 0으로 닦아냅니다.
        for (auto& mat : m_diag) mat.setZero();
        for (auto& mat : m_upper) mat.setZero();
        for (auto& mat : m_lower) mat.setZero();
    }

    // 💡 2. 외부에서 대각 원소 데이터 입력
    void BpaSparseSolver::setDiagonalElement(int node, const Matrix22& val) 
    {
        // analyzePattern에서 이미 크기를 맞췄으므로 바로 대입
        if (node < m_diag.size()) {
            m_diag[node] = val;
        }
    }

    // 💡 3. 외부에서 비대각 원소 데이터 입력 (Upper/Lower 자동 판별)
    void BpaSparseSolver::setMatrixElement(int row, int col, const Matrix22& val) 
    {
        int u = row, v = col;
        bool is_upper = true;

        // 희소 행렬은 Upper(자기보다 나중에 소거되는 노드) 기준으로 저장되어 있으므로,
        // 필요시 row와 col을 스왑하여 탐색합니다.
        if (m_mxs[row] > m_mxs[col]) {
            u = col;
            v = row;
            is_upper = false;
        }

        int start = m_jcx[u];
        int end = m_jcx[u + 1];

        for (int k = start; k < end; ++k) {
            if (m_jcn[k] == v) {
                if (is_upper) {
                    m_upper[k] = val;
                } else {
                    m_lower[k] = val;
                }
                return;
            }
        }
     
        LOG_ERROR(" Sparse Matrix: No connection between node %d and %d \n", row, col);    

    }

    // 💡 4. 네트워크 구조 분석 및 소거 순서 결정 (ORDER 1, 2, 3)
    void BpaSparseSolver::analyzePattern(int numBuses, const std::vector<std::pair<int, int>>& connections) 
    {
        m_numNodes = numBuses; 

        std::vector<std::unordered_set<int>> adj(numBuses);
        std::vector<std::unordered_set<int>> factored_adj(numBuses); // Fill-in 기억용

        for (const auto& conn : connections) {
            if (conn.first == conn.second) continue;
            adj[conn.first].insert(conn.second);
            adj[conn.second].insert(conn.first);
            
            factored_adj[conn.first].insert(conn.second);
            factored_adj[conn.second].insert(conn.first);
        }

        std::vector<int> mms;
        mms.reserve(numBuses); 
        std::vector<int> mxs(numBuses);
        std::vector<bool> eliminated(numBuses, false);

        // --- ORDER 2 (Tinney Scheme 2: 소거 순서 결정) ---
        for (int step = 0; step < numBuses; ++step) {
            int minDegree = numBuses + 1;
            int targetNode = -1;

            for (int i = 0; i < numBuses; ++i) {
                if (!eliminated[i]) {
                    int currentDegree = adj[i].size();
                    if (currentDegree < minDegree) {
                        minDegree = currentDegree;
                        targetNode = i;
                    }
                }
            }

            if (targetNode == -1) break;

            mms.push_back(targetNode);
            mxs[targetNode] = step;
            eliminated[targetNode] = true;

            std::vector<int> neighbors(adj[targetNode].begin(), adj[targetNode].end());
            
            for (size_t i = 0; i < neighbors.size(); ++i) {
                int u = neighbors[i];
                adj[u].erase(targetNode); 

                for (size_t j = i + 1; j < neighbors.size(); ++j) {
                    int v = neighbors[j];
                    adj[u].insert(v);
                    adj[v].insert(u);
                    
                    factored_adj[u].insert(v);
                    factored_adj[v].insert(u);
                }
            }
            adj[targetNode].clear();
        }
        
        m_mms = std::move(mms);
        m_mxs = std::move(mxs);   

        // =========================================================
        // 💡 --- ORDER 3 (최종 희소 행렬 Upper 압축 저장 세팅) ---
        // =========================================================
        m_jcx.assign(m_numNodes + 1, 0);
        m_jcn.clear();

        for (int i = 0; i < m_numNodes; ++i) {
            m_jcx[i] = m_jcn.size();
            
            std::vector<int> upper_neighbors;
            for (int neighbor : factored_adj[i]) {
                // 자기보다 나중에 소거되는 노드(Upper)만 저장합니다.
                if (m_mxs[neighbor] > m_mxs[i]) {
                    upper_neighbors.push_back(neighbor);
                }
            }
            
            // 캐시 메모리 히트율 최적화를 위해 소거 순서대로 정렬
            std::sort(upper_neighbors.begin(), upper_neighbors.end(), [&](int a, int b) {
                return m_mxs[a] < m_mxs[b];
            });
            
            for (int neighbor : upper_neighbors) {
                m_jcn.push_back(neighbor);
            }
        }
        m_jcx[m_numNodes] = m_jcn.size(); // 마지막 행 포인터 닫기

        // 배열 크기 확정 및 0으로 초기화
        int nnz = m_jcn.size();
        m_diag.assign(m_numNodes, Matrix22()); // 2x2 0행렬로 세팅된다고 가정
        m_upper.assign(nnz, Matrix22());
        m_lower.assign(nnz, Matrix22());

        
    //    std::cout << "[Info] m_numNodes : " << m_numNodes << std::endl;
    //    std::cout << "[Info] m_jcn size : " << nnz << std::endl;  
        // 1. m_jcx 출력 (Row Pointers, 크기: 노드 수 + 1)
    //    std::cout << "[Info] m_jcx (row point): ";
    /*    for (int idx : m_jcx) {
            std::cout << idx << " ";
        }
        std::cout << "\n";

        // 2. m_jcn 출력 (Column Indices, 크기: 비대각 원소 수)
        std::cout << "[Info] m_jcn (column index): ";
        for (int col : m_jcn) {
            std::cout << col << " ";
        }
        std::cout << "\n";      
        // 1. m_mms 배열 출력
        std::cout << "[Info] m_mms (Nodes by Elimination Order): ";
        for (int node : m_mms) {
            std::cout << node << " ";
        }
        std::cout << std::endl;

        // 2. m_mxs 배열 출력
        std::cout << "[Info] m_mxs (Elimination Step of Each Node): ";
        for (int step : m_mxs) {
            std::cout << step << " ";
        }
        std::cout << std::endl;
    */
    }

    // 💡 5. 자코비안 행렬 L-U 분해
    bool BpaSparseSolver::factorize() 
    {
        int n = m_numNodes;

        for (int step = 0; step < n; ++step) {
            int i = m_mms[step]; 

            // (A) 대각 블록 역행렬화
            if (!invert22(m_diag[i])) { 
                m_diag[i](0, 0) = 1e10; m_diag[i](1, 1) = 1e10;
                return false; 
            }

            int i_start = m_jcx[i];
            int i_end = m_jcx[i + 1];

            // (B) 현재 행(i)의 Upper 정규화
            for (int k = i_start; k < i_end; ++k) {
                Matrix22 A_ij = m_upper[k];
                m_upper[k](0, 0) = m_diag[i](0, 0) * A_ij(0, 0) + m_diag[i](0, 1) * A_ij(1, 0);
                m_upper[k](0, 1) = m_diag[i](0, 0) * A_ij(0, 1) + m_diag[i](0, 1) * A_ij(1, 1);
                m_upper[k](1, 0) = m_diag[i](1, 0) * A_ij(0, 0) + m_diag[i](1, 1) * A_ij(1, 0);
                m_upper[k](1, 1) = m_diag[i](1, 0) * A_ij(0, 1) + m_diag[i](1, 1) * A_ij(1, 1);
            }

            // (C) 하위 행(m) 업데이트 (Elimination)
            for (int k = i_start; k < i_end; ++k) {
                int m = m_jcn[k]; 
                Matrix22 L_mi = m_lower[k];

                // C-1. 대각 블록 업데이트: D_mm = D_mm - L_mi * U_im
                m_diag[m](0, 0) -= (L_mi(0, 0) * m_upper[k](0, 0) + L_mi(0, 1) * m_upper[k](1, 0));
                m_diag[m](0, 1) -= (L_mi(0, 0) * m_upper[k](0, 1) + L_mi(0, 1) * m_upper[k](1, 1));
                m_diag[m](1, 0) -= (L_mi(1, 0) * m_upper[k](0, 0) + L_mi(1, 1) * m_upper[k](1, 0));
                m_diag[m](1, 1) -= (L_mi(1, 0) * m_upper[k](0, 1) + L_mi(1, 1) * m_upper[k](1, 1));

                // C-2. 비대각 블록 업데이트: A_mj = A_mj - L_mi * U_ij
                for (int j_ptr = i_start; j_ptr < i_end; ++j_ptr) {
                    int j = m_jcn[j_ptr];
                    if (m_mxs[j] <= m_mxs[m]) continue; 

                    int target_idx = -1;
                    for (int m_ptr = m_jcx[m]; m_ptr < m_jcx[m + 1]; ++m_ptr) {
                        if (m_jcn[m_ptr] == j) {
                            target_idx = m_ptr;
                            break;
                        }
                    }

                    if (target_idx != -1) {
                        m_upper[target_idx](0, 0) -= (L_mi(0, 0) * m_upper[j_ptr](0, 0) + L_mi(0, 1) * m_upper[j_ptr](1, 0));
                        m_upper[target_idx](0, 1) -= (L_mi(0, 0) * m_upper[j_ptr](0, 1) + L_mi(0, 1) * m_upper[j_ptr](1, 1));
                        m_upper[target_idx](1, 0) -= (L_mi(1, 0) * m_upper[j_ptr](0, 0) + L_mi(1, 1) * m_upper[j_ptr](1, 0));
                        m_upper[target_idx](1, 1) -= (L_mi(1, 0) * m_upper[j_ptr](0, 1) + L_mi(1, 1) * m_upper[j_ptr](1, 1));

                        m_lower[target_idx](0, 0) -= (m_lower[j_ptr](0, 0) * m_upper[k](0, 0) + m_lower[j_ptr](0, 1) * m_upper[k](1, 0));
                        m_lower[target_idx](0, 1) -= (m_lower[j_ptr](0, 0) * m_upper[k](0, 1) + m_lower[j_ptr](0, 1) * m_upper[k](1, 1));
                        m_lower[target_idx](1, 0) -= (m_lower[j_ptr](1, 0) * m_upper[k](0, 0) + m_lower[j_ptr](1, 1) * m_upper[k](1, 0));
                        m_lower[target_idx](1, 1) -= (m_lower[j_ptr](1, 0) * m_upper[k](0, 1) + m_lower[j_ptr](1, 1) * m_upper[k](1, 1));
                    }
                }
            }
        }
        return true;
    }

    // 💡 6. 전진/후진 대입
    void BpaSparseSolver::solve(std::vector<double>& mismatchP, std::vector<double>& mismatchQ) 
    {
        int mn = m_numNodes;

        // --- FORWARD SUBSTITUTION ---
        for (int nn = 0; nn < mn; ++nn) {
            int ns = m_mms[nn]; 

            double p_new = m_diag[ns](0, 0) * mismatchP[ns] + m_diag[ns](0, 1) * mismatchQ[ns];
            double q_new = m_diag[ns](1, 0) * mismatchP[ns] + m_diag[ns](1, 1) * mismatchQ[ns];
            
            mismatchP[ns] = p_new;
            mismatchQ[ns] = q_new;

            int start = m_jcx[ns];
            int end = m_jcx[ns + 1];
            for (int i = start; i < end; ++i) {
                int nt = m_jcn[i]; 
                mismatchP[nt] -= (m_lower[i](0, 0) * p_new + m_lower[i](0, 1) * q_new);
                mismatchQ[nt] -= (m_lower[i](1, 0) * p_new + m_lower[i](1, 1) * q_new);
            }
        }

        // --- BACKWARD SUBSTITUTION ---
        for (int j = 1; j <= mn; ++j) {
            int ns = m_mms[mn - j]; 

            int start = m_jcx[ns];
            int end = m_jcx[ns + 1];

            for (int i = start; i < end; ++i) {
                int nt = m_jcn[i];
                mismatchP[ns] -= (m_upper[i](0, 0) * mismatchP[nt] + m_upper[i](0, 1) * mismatchQ[nt]);
                mismatchQ[ns] -= (m_upper[i](1, 0) * mismatchP[nt] + m_upper[i](1, 1) * mismatchQ[nt]);
            }
        }
    }
// 💡 7. 자코비안 행렬 텍스트 파일 출력 (엑셀 등에서 확인하기 편하도록 포맷팅)
    void BpaSparseSolver::exportJacobianToFile(const std::string& filename) const 
    {
        std::ofstream outFile(filename);
        if (!outFile.is_open()) {
            LOG_ERROR(" Cannot open file to write Jacobian: %s", filename.c_str());
            return;
        }

        outFile << "======================================================================\n";
        outFile << "                 Jacobian Matrix (Sparse 2x2 Blocks)                  \n";
        outFile << "======================================================================\n";
        outFile << std::fixed << std::setprecision(6); // 소수점 아래 6자리 고정

        for (int i = 0; i < m_numNodes; ++i) {
            outFile << "\n[ Node " << std::setw(3) << i << " ]--------------------------------------------------\n";
            
            // 1. 대각 원소 (Diagonal Block) 출력
            outFile << "  Diag[ " << std::setw(3) << i << ", " << std::setw(3) << i << " ]:\n";
            outFile << "    [ " << std::setw(12) << m_diag[i](0, 0) << ", " << std::setw(12) << m_diag[i](0, 1) << " ]\n";
            outFile << "    [ " << std::setw(12) << m_diag[i](1, 0) << ", " << std::setw(12) << m_diag[i](1, 1) << " ]\n";

            // 2. 비대각 원소 (Upper & Lower Blocks) 출력
            int start = m_jcx[i];
            int end = m_jcx[i + 1];

            for (int k = start; k < end; ++k) {
                int j = m_jcn[k];
                
                // 해당 위치의 Upper Block 출력
                outFile << "  Upper (Row " << std::setw(3) << i << " -> Col " << std::setw(3) << j << "):\n";
                outFile << "    [ " << std::setw(12) << m_upper[k](0, 0) << ", " << std::setw(12) << m_upper[k](0, 1) << " ]\n";
                outFile << "    [ " << std::setw(12) << m_upper[k](1, 0) << ", " << std::setw(12) << m_upper[k](1, 1) << " ]\n";
                
                // 해당 위치의 Lower Block 출력
                outFile << "  Lower (Row " << std::setw(3) << j << " -> Col " << std::setw(3) << i << "):\n";
                outFile << "    [ " << std::setw(12) << m_lower[k](0, 0) << ", " << std::setw(12) << m_lower[k](0, 1) << " ]\n";
                outFile << "    [ " << std::setw(12) << m_lower[k](1, 0) << ", " << std::setw(12) << m_lower[k](1, 1) << " ]\n";
            }
        }
        LOG_INFO(" Jacobian matrix exported to %s" , filename.c_str() );        
        outFile.close();

    }
} // namespace Math
} // namespace powerEngine
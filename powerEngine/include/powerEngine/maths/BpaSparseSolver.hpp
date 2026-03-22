#pragma once
#include <vector>
#include <unordered_set>
#include <utility>
#include "../utils/Tokenizer.hpp" 
#include "math_utils.hpp"

namespace powerEngine {
namespace Math {
    class BpaSparseSolver {
    public:
        BpaSparseSolver() = default;
        ~BpaSparseSolver() = default;

        void resetMatrix(); // 💡 자코비안 초기화용 함수 추가
        // 1. 초기화 및 순서화 (Ordering & Symbolic Factorization)
        // 네트워크의 연결 상태만 받고 메모리 할당 및 mms, mxs 생성
        // (네트워크 구조가 바뀌지 않으면 프로그램 시작 시 1번만 호출)
        void analyzePattern(int numBuses, const std::vector<std::pair<int, int>>& connections);

        // 2. 값 채우기 (행렬 조립 시 호출)
        // Jacobian 조립 단계에서 외부에서 호출하여 L, U, D 값을 채움
        void setMatrixElement(int row, int col, const Matrix22& val);
        void setDiagonalElement(int node, const Matrix22& val);

        // 3. 수치적 분해 (Numerical Factorization)
        // (뉴턴-랩슨 매 Iteration마다 호출)
        bool factorize();

        // 4. 전진/후진 대입을 통한 해 도출 (Solve)
        // (factorize 직후 매 Iteration마다 호출)
        // mismatchP, mismatchQ 배열을 참조로 받아 업데이트(In-place) 수행
        void solve(std::vector<double>& mismatchP, std::vector<double>& mismatchQ);

        // 💡 7. 디버깅용: 자코비안 행렬을 텍스트 파일로 예쁘게 출력
        void exportJacobianToFile(const std::string& filename) const;
    private:
        // [수학적 뼈대 - Ordering에서 생성]
        int m_numNodes = 0;
        std::vector<int> m_mms;
        std::vector<int> m_mxs;
        std::vector<int> m_jcx;
        std::vector<int> m_jcn;

        // [수학적 값 - Factorize와 Solve에서 사용]
        std::vector<Matrix22> m_diag;
        std::vector<Matrix22> m_upper;
        std::vector<Matrix22> m_lower;

        // 💡 내부 헬퍼 함수 (구현은 .cpp 파일에 BpaSparseSolver::invert22 로 존재함)
        bool invert22(Matrix22& d);
    };
} // namespace Math
} // namespace powerEngine
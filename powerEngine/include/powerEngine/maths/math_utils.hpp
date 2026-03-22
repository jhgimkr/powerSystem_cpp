#pragma once

namespace powerEngine {
namespace Math {
    // 2x2 블록 행렬 구조체 (Eigen 라이브러리 초경량화 대체품)
    struct Matrix22 {
        double m[2][2] = {{0.0, 0.0}, {0.0, 0.0}};

        // 모든 원소를 0으로 초기화
        void setZero() { 
            m[0][0] = m[0][1] = m[1][0] = m[1][1] = 0.0; 
        }
        
        // 데이터 쓰기 접근 (예: mat(0, 1) = 5.0;)
        double& operator()(int r, int c) { 
            return m[r][c]; 
        }
        
        // 데이터 읽기 전용 접근 (예: double val = mat(0, 1);)
        const double& operator()(int r, int c) const { 
            return m[r][c]; 
        }
    };
} // namespace Math
} // namespace LoadFlow
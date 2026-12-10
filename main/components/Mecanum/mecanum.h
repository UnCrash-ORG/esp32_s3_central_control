//
// Created by 35264 on 2026/12/4.
//

#ifndef SIM_HOST_PY_MECANUM_H
#define SIM_HOST_PY_MECANUM_H

#include <numbers>

namespace robot::Mecanum
{
    struct mecanum_t
    {
        float v_fl;
        float v_fr;
        float v_rl;
        float v_rr;
    };
    class mecanum
    {
        public:
        const float K;
        const float PERIMETER_M;
        mecanum(float W, float H, float D);
        [[nodiscard]] mecanum_t calc(float target_vx, float target_vy, float target_omega) const;
    };
}
#endif //SIM_HOST_PY_MECANUM_H


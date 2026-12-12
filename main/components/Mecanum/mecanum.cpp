//
// Created by 35264 on 2026/12/4.
//

#include "mecanum.h"

using namespace robot::Mecanum;

mecanum::mecanum(const float W, const float H, const float D) :
    K(H / 2 + W / 2),
    PERIMETER_M(std::numbers::pi_v<float> * D)
{
}

mecanum_t mecanum::calc(const float target_vx, const float target_vy, const float target_omega_rad) const
{
    return {
        .v_fl = (target_vx - target_vy - target_omega_rad * K) / PERIMETER_M,
        .v_fr = (target_vx + target_vy + target_omega_rad * K) / PERIMETER_M,
        .v_rl = (target_vx + target_vy - target_omega_rad * K) / PERIMETER_M,
        .v_rr = (target_vx - target_vy + target_omega_rad * K) / PERIMETER_M,
    };
}

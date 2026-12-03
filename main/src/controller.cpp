//
// Created by 35264 on 2026/11/7.
//

#include "include/my_tasks.h"
#include "include/pid_storage.h"
#include "mutex"
#include "numbers"

constexpr float DIAMETER_WHEEL_M = 0.8;
constexpr float PERIMETER_WHEEL_M = DIAMETER_WHEEL_M * std::numbers::pi_v<float>;
constexpr float K = 1; //TODO: Wait to be measured
constexpr TickType_t FREQ_MS = pdMS_TO_TICKS(10);

[[ noreturn ]] void robot::tasks::controller_task(void* pvParameter)
{
    espp::Pid::Config yaw_pid_config{};
    ESP_ERROR_CHECK(pid_storage::load(pid_storage::Controller::yaw, yaw_pid_config));
    auto yaw_controller = espp::Pid(yaw_pid_config);

    TickType_t xLastWakeTime = xTaskGetTickCount();

    while (true)
    {
        const auto sharing_contents = static_cast<tasks::sharing_contents*>(pvParameter);
        {
            auto lock = std::lock_guard(sharing_contents->sharing_variables.controller_mutex);

            // Prevent catch-up spin after resuming from a long pause
            const TickType_t now_tick = xTaskGetTickCount();
            if (now_tick - xLastWakeTime > FREQ_MS * 2)
            {
                xLastWakeTime = now_tick;
            }

            // Apply updated Yaw PID parameters if modified via web API
            if (sharing_contents->sharing_variables.yaw_pid_dirty.exchange(false, std::memory_order_acquire))
            {
                std::lock_guard yaw_lock(sharing_contents->sharing_variables.yaw_pid_mutex);
                yaw_controller.set_config(sharing_contents->sharing_variables.yaw_pid_config);
            }

            const auto imu_data = sharing_contents->devices.imu.get_data();
            const auto pitch = imu_data.pitch_rad;

            //Entering CRITICAL
            sharing_contents->sharing_variables.target_speed_mutex.lock();
            const float target_vx = sharing_contents->sharing_variables.target_vx_m;
            const float target_vy = sharing_contents->sharing_variables.target_vy_m;
            const float target_yaw_rad = sharing_contents->sharing_variables.target_yaw_rad;
            sharing_contents->sharing_variables.target_speed_mutex.unlock();
            //Leaving CRITICAL

            //Calc the omega
            const auto yaw_e = target_yaw_rad - imu_data.yaw_rad;
            const auto target_omega_rad = yaw_controller.update(yaw_e);

            const float v_fl_rps = (target_vx - target_vy - target_omega_rad * K) / PERIMETER_WHEEL_M;
            const float v_fr_rps = (target_vx + target_vy + target_omega_rad * K) / PERIMETER_WHEEL_M;
            const float v_rl_rps = (target_vx + target_vy - target_omega_rad * K) / PERIMETER_WHEEL_M;
            const float v_rr_rps = (target_vx - target_vy + target_omega_rad * K) / PERIMETER_WHEEL_M;

            sharing_contents->devices.motors[0].control_task(v_fl_rps, pitch);
            sharing_contents->devices.motors[1].control_task(v_fr_rps, pitch);
            sharing_contents->devices.motors[2].control_task(v_rl_rps, pitch);
            sharing_contents->devices.motors[3].control_task(v_rr_rps, pitch);
        }
        xTaskDelayUntil(&xLastWakeTime, FREQ_MS);
    }
}

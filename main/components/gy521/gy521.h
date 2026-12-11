//
// Created by 35264 on 2026/11/7.
//

#ifndef ROBOT_GY521_H
#define ROBOT_GY521_H



#include "soc/gpio_num.h"
#include "mpu6050.h"
#include "components/MahonyAHRS/MahonyAHRS.h"
#include <atomic>
#include "mutex"

namespace robot::gy521
{
    constexpr int CORRECTION_SAMPLES = 300;
    constexpr int MIN_UPDATE_INTERVAL_US = 2000;
    constexpr uint32_t I2C_CLOCK_SPEED_HZ = 400000;
    constexpr float G = 9.80665f;
    constexpr float DEG_TO_RAD = std::numbers::pi_v<float> / 180.0f;
    constexpr float DEFAULT_ACCEL_DEADZONE_MPS2 = 0.3f; // ~0.01 g
    constexpr float DEFAULT_GYRO_DEADZONE_RAD = 0.01f;  // ~0.57 deg/s
    constexpr float ACCEL_GATE_TOLERANCE_G = 0.15f;     // Skip AHRS accel feedback when ||a|-1g| > tolerance
    constexpr int I2C_TRANS_QUEUE_LENGTH = 0;

    constexpr long long MAX_CONTROLLER_PERIOS_US = 50 * 1000;

    struct gy521_data_t
    {
        float ax_m;
        float ay_m;
        float az_m;
        float gx_rad;
        float gy_rad;
        float gz_rad;
        float yaw_rad;
        float pitch_rad;
        float roll_rad;
    };

    struct gy521_config_t
    {
        gpio_num_t gy521_scl;
        gpio_num_t gy521_sda;
        bool enable_interrupt = true;
        float rotate_angle = 0;
        bool reverse_z_axis = false;
        float accel_deadzone_mps2 = DEFAULT_ACCEL_DEADZONE_MPS2;
        float gyro_deadzone_rad = DEFAULT_GYRO_DEADZONE_RAD;
    };

    class gy521: private Mahony
    {
    public:
        explicit gy521(const gy521_config_t& config);
        gy521_data_t get_data();
        gy521_data_t peek_data();
        void reset_ahrs();
        void set_rotate_angle(float rotate_angle_rad);
        float get_rotate_angle() const;
        void set_deadzone(float accel_deadzone_mps2, float gyro_deadzone_rad);
        float get_accel_deadzone() const;
        float get_gyro_deadzone() const;
        void start_calibration();
        bool is_calibrating() const;
        void cal();

    private:
        gy521_config_t config;
        mpu6050_handle_t mpu6050_handle{};
        i2c_master_bus_handle_t i2c_handle{};
        uint64_t last_seen = 0;
        float correction_ax = 0;
        float correction_ay = 0;
        float correction_az = 0;
        float correction_gx = 0;
        float correction_gy = 0;
        float correction_gz = 0;
        std::atomic<int> calib_samples_remaining{0};
        double calib_sum_ax = 0;
        double calib_sum_ay = 0;
        double calib_sum_az = 0;
        double calib_sum_gx = 0;
        double calib_sum_gy = 0;
        double calib_sum_gz = 0;
        gy521_data_t buffer{};
        std::mutex global_read_lock;
        std::mutex cache_lock;

        std::atomic<float> current_rotate_angle{0.0f};
        std::atomic<float> accel_deadzone_g{0.0f};
        std::atomic<float> gyro_deadzone_dps{0.0f};
        float angle_sin = 0.0f;
        float angle_cos = 1.0f;
        static inline float apply_deadzone(float value, float threshold);
        inline mpu6050_accel_value_t transform(const mpu6050_accel_value_t& value) const;
        inline mpu6050_gyro_value_t transform(const mpu6050_gyro_value_t& value) const;
    };
} // robot

#endif //ROBOT_GY521_H

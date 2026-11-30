//
// Created by 35264 on 2026/11/7.
//

#include "gy521.h"

#include <cmath>

#include "esp_timer.h"
#include <driver/gpio.h>
#include "freertos/FreeRTOS.h"

namespace robot
{
    gy521::gy521(const gy521_config_t& config)
        : config(config),
          current_rotate_angle(config.rotate_angle),
          angle_sin(std::sin(config.rotate_angle)),
          angle_cos(std::cos(config.rotate_angle))
    {
        const i2c_master_bus_config_t i2c_bus_config{
            .i2c_port = -1,
            .sda_io_num = config.gy521_sda,
            .scl_io_num = config.gy521_scl,
            .clk_source = I2C_CLK_SRC_DEFAULT,
            .glitch_ignore_cnt = 7,
            .intr_priority = 0,
            .trans_queue_depth = I2C_TRANS_QUEUE_LENGTH,
            .flags = {
                .enable_internal_pullup = true,
                .allow_pd = false
            }
        };
        ESP_ERROR_CHECK(i2c_new_master_bus(&i2c_bus_config, &i2c_handle));
        constexpr mpu6050_info_t mpu_info = {
            .address = MPU6050_DEFAULT_ADDR,
            .clock_speed = I2C_CLOCK_SPEED_HZ,
        };
        constexpr mpu6050_config_t mpu_cfg = {
            .accel_fs = ACCEL_FS_8G,
            .gyro_fs = GYRO_FS_2000DPS,
            .wake_auto = true,
        };
        ESP_ERROR_CHECK(mpu6050_create(i2c_handle, mpu_info, &mpu6050_handle));
        ESP_ERROR_CHECK(mpu6050_config(&mpu6050_handle, mpu_cfg));

        //Set DLPF = 42 Hz
        constexpr uint8_t dlpf_data[2] = {0x1A, 0x03};
        i2c_master_transmit(mpu6050_handle.dev_handle, dlpf_data, sizeof(dlpf_data), 100);
        //Set output freq = 100 Hz
        constexpr uint8_t div_data[2] = {0x19, 0x09};
        i2c_master_transmit(mpu6050_handle.dev_handle, div_data, sizeof(div_data), 100);
        if (config.enable_interrupt)
        {
            //Set data ready interrupt parameters(Pull-Push, 50us)
            constexpr uint8_t int_pin_data[2] = {0x37, 0x00};
            i2c_master_transmit(mpu6050_handle.dev_handle, int_pin_data, sizeof(int_pin_data), 100);
            constexpr uint8_t int_en_data[2] = {0x38, 0x01};
            //Enable data ready interrupt
            i2c_master_transmit(mpu6050_handle.dev_handle, int_en_data, sizeof(int_en_data), 100);
        }
        cal();
    }

    /**
     *
     * @return A tuple that contains ax, ay,az, gx, gy, gz
     */
    gy521_data_t gy521::get_data()
    {
        auto lock = std::lock_guard(global_read_lock);
        if (esp_timer_get_time() - last_seen > MIN_UPDATE_INTERVAL_US)
        {
            mpu6050_accel_value_t accel_value{};
            mpu6050_gyro_value_t gyro_value{};
            if (mpu6050_get_all(mpu6050_handle, &accel_value, &gyro_value, nullptr) != ESP_OK)
            {
                return peek_data();
            }

            if (const int rem = calib_samples_remaining.load(); rem > 0)
            {
                calib_sum_ax += accel_value.accel_x;
                calib_sum_ay += accel_value.accel_y;
                calib_sum_az += accel_value.accel_z;
                calib_sum_gx += gyro_value.gyro_x;
                calib_sum_gy += gyro_value.gyro_y;
                calib_sum_gz += gyro_value.gyro_z;
                if (rem == 1)
                {
                    const float expected_raw_az = config.reverse_z_axis ? -1.0f : 1.0f;
                    correction_ax = static_cast<float>(calib_sum_ax / CORRECTION_SAMPLES);
                    correction_ay = static_cast<float>(calib_sum_ay / CORRECTION_SAMPLES);
                    correction_az = static_cast<float>(calib_sum_az / CORRECTION_SAMPLES) - expected_raw_az;
                    correction_gx = static_cast<float>(calib_sum_gx / CORRECTION_SAMPLES);
                    correction_gy = static_cast<float>(calib_sum_gy / CORRECTION_SAMPLES);
                    correction_gz = static_cast<float>(calib_sum_gz / CORRECTION_SAMPLES);
                }
                calib_samples_remaining.store(rem - 1);
            }

            accel_value.accel_x -= correction_ax;
            accel_value.accel_y -= correction_ay;
            accel_value.accel_z -= correction_az;
            gyro_value.gyro_x -= correction_gx;
            gyro_value.gyro_y -= correction_gy;
            gyro_value.gyro_z -= correction_gz;

            accel_value = transform(accel_value);
            gyro_value = transform(gyro_value);

            const uint64_t now_us = esp_timer_get_time();
            if (unlikely(last_seen == 0))
            {
                last_seen = now_us;
                return gy521_data_t{};
            }
            const auto duration = static_cast<float>(now_us - last_seen) / 1e6f;
            last_seen = now_us;

            updateIMU(
                gyro_value.gyro_x,
                gyro_value.gyro_y,
                gyro_value.gyro_z,
                accel_value.accel_x * G,
                accel_value.accel_y * G,
                accel_value.accel_z * G,
                duration);
            const auto data = gy521_data_t{
                .ax_m = accel_value.accel_x * G,
                .ay_m = accel_value.accel_y * G,
                .az_m = accel_value.accel_z * G,
                .gx_rad = gyro_value.gyro_x * DEG_TO_RAD,
                .gy_rad = gyro_value.gyro_y * DEG_TO_RAD,
                .gz_rad = gyro_value.gyro_z * DEG_TO_RAD,
                .yaw_rad = getYawRadians(),
                .pitch_rad = getPitchRadians(),
                .roll_rad = getRollRadians()
            };
            {
                std::lock_guard cache_guard(cache_lock);
                buffer = data;
            }
            return data;
        }
        return peek_data();
    }

    gy521_data_t gy521::peek_data()
    {
        std::lock_guard cache_guard(cache_lock);
        return buffer;
    }

    void gy521::reset_ahrs()
    {
        auto lock = std::lock_guard(global_read_lock);
        static_cast<Mahony&>(*this) = Mahony{};
        last_seen = esp_timer_get_time();
        {
            std::lock_guard cache_guard(cache_lock);
            buffer.yaw_rad = 0.0f;
            buffer.pitch_rad = 0.0f;
            buffer.roll_rad = 0.0f;
        }
    }

    void gy521::set_rotate_angle(const float rotate_angle_rad)
    {
        auto lock = std::lock_guard(global_read_lock);
        config.rotate_angle = rotate_angle_rad;
        current_rotate_angle.store(rotate_angle_rad);
        // Recompute and cache sin/cos once on angle update so 100Hz transform() stays trig-free
        angle_sin = std::sin(rotate_angle_rad);
        angle_cos = std::cos(rotate_angle_rad);
        static_cast<Mahony&>(*this) = Mahony{};
        last_seen = esp_timer_get_time();
        {
            std::lock_guard cache_guard(cache_lock);
            buffer.yaw_rad = 0.0f;
            buffer.pitch_rad = 0.0f;
            buffer.roll_rad = 0.0f;
        }
    }

    float gy521::get_rotate_angle() const
    {
        return current_rotate_angle.load();
    }

    void gy521::start_calibration()
    {
        auto lock = std::lock_guard(global_read_lock);
        calib_sum_ax = 0.0;
        calib_sum_ay = 0.0;
        calib_sum_az = 0.0;
        calib_sum_gx = 0.0;
        calib_sum_gy = 0.0;
        calib_sum_gz = 0.0;
        calib_samples_remaining.store(CORRECTION_SAMPLES);
    }

    bool gy521::is_calibrating() const
    {
        return calib_samples_remaining.load() > 0;
    }

    void gy521::cal()
    {
        auto lock = std::lock_guard(global_read_lock);
        double sum_ax = 0.0;
        double sum_ay = 0.0;
        double sum_az = 0.0;
        double sum_gx = 0.0;
        double sum_gy = 0.0;
        double sum_gz = 0.0;
        for (int i = 0; i < CORRECTION_SAMPLES; i++)
        {
            vTaskDelay(pdMS_TO_TICKS(10));
            mpu6050_accel_value_t accel_value{};
            mpu6050_gyro_value_t gyro_value{};
            ESP_ERROR_CHECK(mpu6050_get_all(mpu6050_handle, &accel_value, &gyro_value, nullptr));
            sum_ax += accel_value.accel_x;
            sum_ay += accel_value.accel_y;
            sum_az += accel_value.accel_z;
            sum_gx += gyro_value.gyro_x;
            sum_gy += gyro_value.gyro_y;
            sum_gz += gyro_value.gyro_z;
        }
        const float expected_raw_az = config.reverse_z_axis ? -1.0f : 1.0f;
        correction_ax = static_cast<float>(sum_ax / CORRECTION_SAMPLES);
        correction_ay = static_cast<float>(sum_ay / CORRECTION_SAMPLES);
        correction_az = static_cast<float>(sum_az / CORRECTION_SAMPLES) - expected_raw_az;
        correction_gx = static_cast<float>(sum_gx / CORRECTION_SAMPLES);
        correction_gy = static_cast<float>(sum_gy / CORRECTION_SAMPLES);
        correction_gz = static_cast<float>(sum_gz / CORRECTION_SAMPLES);
        last_seen = esp_timer_get_time();
    }

    mpu6050_accel_value_t gy521::transform(const mpu6050_accel_value_t& value) const
    {
        const auto ax = value.accel_x * angle_cos - value.accel_y * angle_sin;
        const auto ay = (value.accel_x * angle_sin + value.accel_y * angle_cos) * (
            config.reverse_z_axis ? -1.0f : 1.0f);
        const auto az = value.accel_z * (config.reverse_z_axis ? -1.0f : 1.0f);
        return mpu6050_accel_value_t{
            .accel_x = ax,
            .accel_y = ay,
            .accel_z = az
        };
    }

    mpu6050_gyro_value_t gy521::transform(const mpu6050_gyro_value_t& value) const
    {
        const auto gx = value.gyro_x * angle_cos - value.gyro_y * angle_sin;
        const auto gy = (value.gyro_x * angle_sin + value.gyro_y * angle_cos) * (config.reverse_z_axis ? -1.0f : 1.0f);
        const auto gz = value.gyro_z * (config.reverse_z_axis ? -1.0f : 1.0f);
        return mpu6050_gyro_value_t{
            .gyro_x = gx,
            .gyro_y = gy,
            .gyro_z = gz
        };
    }
} // robot

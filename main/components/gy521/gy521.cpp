//
// Created by 35264 on 2026/11/7.
//

#include "gy521.h"

#include <algorithm>
#include <cmath>

#include "esp_timer.h"
#include <driver/gpio.h>
#include "freertos/FreeRTOS.h"

using namespace robot::gy521;

gy521::gy521(const gy521_config_t& config)
    : config(config),
      current_rotate_angle(config.rotate_angle),
      accel_deadzone_g(std::max(0.0f, config.accel_deadzone_mps2) / G),
      gyro_deadzone_dps(std::max(0.0f, config.gyro_deadzone_rad) / DEG_TO_RAD),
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

    //Set DLPF = 21 Hz to attenuate Mecanum wheel / motor vibration
    constexpr uint8_t dlpf_data[2] = {0x1A, 0x04};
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

        const float accel_dz_g = accel_deadzone_g.load(std::memory_order_relaxed);
        const float gyro_dz_dps = gyro_deadzone_dps.load(std::memory_order_relaxed);
        accel_value.accel_x = apply_deadzone(accel_value.accel_x, accel_dz_g);
        accel_value.accel_y = apply_deadzone(accel_value.accel_y, accel_dz_g);
        accel_value.accel_z = apply_deadzone(accel_value.accel_z, accel_dz_g);
        gyro_value.gyro_x = apply_deadzone(gyro_value.gyro_x, gyro_dz_dps);
        gyro_value.gyro_y = apply_deadzone(gyro_value.gyro_y, gyro_dz_dps);
        gyro_value.gyro_z = apply_deadzone(gyro_value.gyro_z, gyro_dz_dps);

        const uint64_t now_us = esp_timer_get_time();
        //Protect when first running
        if (unlikely(last_seen == 0))
        {
            last_seen = now_us;
            return peek_data();
        }
        //Protect when had been paused for a long time
        if (unlikely(now_us - last_seen > MAX_CONTROLLER_PERIOS_US))
        {
            last_seen = now_us;
            return peek_data();
        }

        const auto duration = static_cast<float>(now_us - last_seen) / 1e6f;
        last_seen = now_us;

        // Gate accelerometer correction in Mahony AHRS when vibration or linear acceleration
        // pulls |a| significantly away from 1g, preventing attitude spikes and yaw drift.
        const float accel_norm_g = std::sqrt(
            accel_value.accel_x * accel_value.accel_x +
            accel_value.accel_y * accel_value.accel_y +
            accel_value.accel_z * accel_value.accel_z);
        const bool accel_valid_for_ahrs = std::fabs(accel_norm_g - 1.0f) <= ACCEL_GATE_TOLERANCE_G;

        updateIMU(
            gyro_value.gyro_x,
            gyro_value.gyro_y,
            gyro_value.gyro_z,
            accel_valid_for_ahrs ? accel_value.accel_x * G : 0.0f,
            accel_valid_for_ahrs ? accel_value.accel_y * G : 0.0f,
            accel_valid_for_ahrs ? accel_value.accel_z * G : 0.0f,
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

void gy521::set_deadzone(const float accel_deadzone_mps2, const float gyro_deadzone_rad)
{
    auto lock = std::lock_guard(global_read_lock);
    const float clamped_accel = std::max(0.0f, accel_deadzone_mps2);
    const float clamped_gyro = std::max(0.0f, gyro_deadzone_rad);
    config.accel_deadzone_mps2 = clamped_accel;
    config.gyro_deadzone_rad = clamped_gyro;
    accel_deadzone_g.store(clamped_accel / G, std::memory_order_relaxed);
    gyro_deadzone_dps.store(clamped_gyro / DEG_TO_RAD, std::memory_order_relaxed);
}

float gy521::get_accel_deadzone() const
{
    return accel_deadzone_g.load(std::memory_order_relaxed) * G;
}

float gy521::get_gyro_deadzone() const
{
    return gyro_deadzone_dps.load(std::memory_order_relaxed) * DEG_TO_RAD;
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

float gy521::apply_deadzone(const float value, const float threshold)
{
    return (threshold > 0.0f && std::fabs(value) < threshold) ? 0.0f : value;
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

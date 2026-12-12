#include "include/pid_storage.h"

#include <array>
#include <numbers>
#include "nvs_flash.h"
#include "nvs_handle.hpp"

namespace robot::pid_storage
{
    namespace
    {
        struct Values
        {
            float kp, ki, kd;
            float integrator_min, integrator_max;
            float output_min, output_max;
        };

        constexpr const char* NVS_NAMESPACE = "pid";
        constexpr std::array keys = {"motor1", "motor2", "motor3", "motor4", "yaw"};
        constexpr const char* IMU_ROTATE_KEY = "imu_rot_rad";
        constexpr float DEFAULT_IMU_ROTATE_RAD = std::numbers::pi_v<float> / 2.0f;

        // Fill in kp, ki, kd, integrator_min, integrator_max, output_min, output_max.
        // These defaults are written only when the corresponding NVS record is absent.
        constexpr std::array<Values, 5> defaults = {{
            {0, 0, 0, 0, 0, 0, 0}, // Motor 1
            {0, 0, 0, 0, 0, 0, 0}, // Motor 2
            {0, 0, 0, 0, 0, 0, 0}, // Motor 3
            {0, 0, 0, 0, 0, 0, 0}, // Motor 4
            {0, 0, 0, 0, 0, 0, 0}, // Yaw
        }};

        template <typename T>
        esp_err_t read_blob(nvs::NVSHandle& handle, const char* key, T& out)
        {
            size_t size = 0;
            esp_err_t err = handle.get_item_size(nvs::ItemType::BLOB, key, size);
            if (err != ESP_OK) return err;
            if (size != sizeof(T)) return ESP_ERR_NVS_INVALID_LENGTH;
            return handle.get_blob(key, &out, sizeof(T));
        }
    }

    esp_err_t initialize()
    {
        esp_err_t err = nvs_flash_init();
        if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
        {
            err = nvs_flash_erase();
            if (err != ESP_OK) return err;
            err = nvs_flash_init();
        }
        if (err != ESP_OK) return err;

        const auto handle = nvs::open_nvs_handle(NVS_NAMESPACE, NVS_READWRITE, &err);
        if (err != ESP_OK) return err;

        for (size_t i = 0; i < keys.size(); ++i)
        {
            size_t size = 0;
            err = handle->get_item_size(nvs::ItemType::BLOB, keys[i], size);
            if (err == ESP_ERR_NVS_NOT_FOUND)
                err = handle->set_blob(keys[i], &defaults[i], sizeof(Values));
            else if (err == ESP_OK && size != sizeof(Values))
                err = ESP_ERR_NVS_INVALID_LENGTH;

            if (err != ESP_OK) return err;
        }

        size_t rot_size = 0;
        err = handle->get_item_size(nvs::ItemType::BLOB, IMU_ROTATE_KEY, rot_size);
        if (err == ESP_ERR_NVS_NOT_FOUND || (err == ESP_OK && rot_size != sizeof(float)))
            err = handle->set_blob(IMU_ROTATE_KEY, &DEFAULT_IMU_ROTATE_RAD, sizeof(float));
        if (err != ESP_OK) return err;

        return handle->commit();
    }

    esp_err_t load(const Controller controller, espp::Pid::Config& config)
    {
        const auto index = static_cast<size_t>(controller);
        if (index >= keys.size()) return ESP_ERR_INVALID_ARG;

        esp_err_t err = ESP_OK;
        const auto handle = nvs::open_nvs_handle(NVS_NAMESPACE, NVS_READONLY, &err);
        if (err != ESP_OK) return err;

        Values values{};
        err = read_blob(*handle, keys[index], values);
        if (err != ESP_OK) return err;

        config.kp = values.kp;
        config.ki = values.ki;
        config.kd = values.kd;
        config.integrator_min = values.integrator_min;
        config.integrator_max = values.integrator_max;
        config.output_min = values.output_min;
        config.output_max = values.output_max;
        return ESP_OK;
    }

    esp_err_t save(const Controller controller, const espp::Pid::Config& config)
    {
        const auto index = static_cast<size_t>(controller);
        if (index >= keys.size()) return ESP_ERR_INVALID_ARG;

        esp_err_t err = ESP_OK;
        const auto handle = nvs::open_nvs_handle(NVS_NAMESPACE, NVS_READWRITE, &err);
        if (err != ESP_OK) return err;

        const Values values{
            .kp = config.kp,
            .ki = config.ki,
            .kd = config.kd,
            .integrator_min = config.integrator_min,
            .integrator_max = config.integrator_max,
            .output_min = config.output_min,
            .output_max = config.output_max,
        };
        err = handle->set_blob(keys[index], &values, sizeof(values));
        if (err != ESP_OK) return err;
        return handle->commit();
    }

    esp_err_t load_imu_rotation(float& rotate_angle_rad)
    {
        esp_err_t err = ESP_OK;
        const auto handle = nvs::open_nvs_handle(NVS_NAMESPACE, NVS_READONLY, &err);
        if (err != ESP_OK) return err;

        float val = DEFAULT_IMU_ROTATE_RAD;
        err = read_blob(*handle, IMU_ROTATE_KEY, val);
        if (err != ESP_OK) return err;

        rotate_angle_rad = val;
        return ESP_OK;
    }

    esp_err_t save_imu_rotation(const float rotate_angle_rad)
    {
        esp_err_t err = ESP_OK;
        const auto handle = nvs::open_nvs_handle(NVS_NAMESPACE, NVS_READWRITE, &err);
        if (err != ESP_OK) return err;

        err = handle->set_blob(IMU_ROTATE_KEY, &rotate_angle_rad, sizeof(rotate_angle_rad));
        if (err != ESP_OK) return err;
        return handle->commit();
    }
}

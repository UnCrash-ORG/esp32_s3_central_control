#include "web_api_http.h"
#include "web_api_common.h"
#include "web_api_json.h"

#include <array>
#include <cmath>
#include <cstdio>
#include <mutex>
#include <numbers>
#include <string_view>

#include "esp_app_desc.h"
#include "esp_log.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"

namespace robot::web_api
{
    namespace
    {
        // OPTIONS /* : CORS preflight handler
        esp_err_t options_handler(httpd_req_t* req)
        {
            set_cors_headers(req);
            httpd_resp_set_hdr(req, "Access-Control-Max-Age", "86400");
            httpd_resp_set_status(req, "204 No Content");
            return httpd_resp_send(req, nullptr, 0);
        }

        // GET /api/info : Firmware metadata, partition info, WiFi RSSI, and heap status
        esp_err_t get_info_handler(httpd_req_t* req)
        {
            const esp_app_desc_t* app_desc = esp_app_get_description();
            const esp_partition_t* running = esp_ota_get_running_partition();
            const esp_partition_t* next_ota = esp_ota_get_next_update_partition(nullptr);
            const int rssi = get_connected_client_rssi();

            const uint64_t uptime_ms = static_cast<uint64_t>(esp_timer_get_time()) / 1000ULL;
            const uint32_t free_heap = esp_get_free_heap_size();

            char json[512]{};
            std::snprintf(
                json,
                sizeof(json),
                R"({"ok":true,"project_name":"%s","version":"%s","compile_date":"%s","compile_time":"%s","idf_version":"%s","running_partition":"%s","next_ota_partition":"%s","ota_slot_size":%lu,"uptime_ms":%llu,"free_heap":%lu,"rssi":%d,"ip":"%s"})",
                app_desc ? app_desc->project_name : "Robot",
                app_desc ? app_desc->version : "unknown",
                app_desc ? app_desc->date : "",
                app_desc ? app_desc->time : "",
                app_desc ? app_desc->idf_ver : "",
                running ? running->label : "unknown",
                next_ota ? next_ota->label : "unknown",
                static_cast<unsigned long>(next_ota ? next_ota->size : 0),
                static_cast<unsigned long long>(uptime_ms),
                static_cast<unsigned long>(free_heap),
                rssi,
                g_ip_addr_str
            );
            return send_json_response(req, "200 OK", json);
        }

        // GET /api/telemetry : Single-shot JSON snapshot (kept for manual CLI/REST inspection)
        esp_err_t get_telemetry_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            const auto imu = ctx->devices.imu.peek_data();
            const float battery_v = safe_float(ctx->sharing_variables.battery_voltage_v.load());
            const std::array<float, 4> motors_rps = {
                safe_float(ctx->devices.motors[0].get_now_rps()),
                safe_float(ctx->devices.motors[1].get_now_rps()),
                safe_float(ctx->devices.motors[2].get_now_rps()),
                safe_float(ctx->devices.motors[3].get_now_rps()),
            };
            const uint64_t ts_ms = static_cast<uint64_t>(esp_timer_get_time()) / 1000ULL;

            char json[512]{};
            std::snprintf(
                json,
                sizeof(json),
                R"({"timestamp_ms":%llu,"imu":{"ax":%.4f,"ay":%.4f,"az":%.4f,"gx":%.4f,"gy":%.4f,"gz":%.4f,"yaw":%.4f,"pitch":%.4f,"roll":%.4f},"battery_voltage":%.3f,"motors_rps":[%.4f,%.4f,%.4f,%.4f]})",
                static_cast<unsigned long long>(ts_ms),
                safe_float(imu.ax_m),
                safe_float(imu.ay_m),
                safe_float(imu.az_m),
                safe_float(imu.gx_rad),
                safe_float(imu.gy_rad),
                safe_float(imu.gz_rad),
                safe_float(imu.yaw_rad),
                safe_float(imu.pitch_rad),
                safe_float(imu.roll_rad),
                battery_v,
                motors_rps[0],
                motors_rps[1],
                motors_rps[2],
                motors_rps[3]
            );
            return send_json_response(req, "200 OK", json);
        }

        // GET /api/pid : Read current persisted PID configs for all 4 BDC motors and Yaw controller
        esp_err_t get_pid_handler(httpd_req_t* req)
        {
            std::array<espp::Pid::Config, 4> configs{};
            espp::Pid::Config yaw_cfg{};
            {
                std::lock_guard lock(g_pid_mutex);
                for (size_t i = 0; i < MOTOR_CONTROLLERS.size(); ++i)
                {
                    if (robot::pid_storage::load(MOTOR_CONTROLLERS[i], configs[i]) != ESP_OK)
                    {
                        return send_json_error(req, "500 Internal Server Error", "Failed to load PID from NVS");
                    }
                }
                if (robot::pid_storage::load(robot::pid_storage::Controller::yaw, yaw_cfg) != ESP_OK)
                {
                    return send_json_error(req, "500 Internal Server Error", "Failed to load Yaw PID from NVS");
                }
            }

            char json[1280]{};
            int offset = std::snprintf(json, sizeof(json), R"({"ok":true,"motors":[)");
            for (size_t i = 0; i < configs.size(); ++i)
            {
                const auto& c = configs[i];
                offset += std::snprintf(
                    json + offset,
                    sizeof(json) - static_cast<size_t>(offset),
                    R"(%s{"id":%u,"kp":%.6g,"ki":%.6g,"kd":%.6g,"integrator_min":%.6g,"integrator_max":%.6g,"output_min":%.6g,"output_max":%.6g})",
                    (i == 0) ? "" : ",",
                    static_cast<unsigned>(i + 1),
                    safe_float(c.kp),
                    safe_float(c.ki),
                    safe_float(c.kd),
                    safe_float(c.integrator_min),
                    safe_float(c.integrator_max),
                    safe_float(c.output_min),
                    safe_float(c.output_max)
                );
            }
            std::snprintf(
                json + offset,
                sizeof(json) - static_cast<size_t>(offset),
                R"(],"yaw":{"kp":%.6g,"ki":%.6g,"kd":%.6g,"integrator_min":%.6g,"integrator_max":%.6g,"output_min":%.6g,"output_max":%.6g}})",
                safe_float(yaw_cfg.kp),
                safe_float(yaw_cfg.ki),
                safe_float(yaw_cfg.kd),
                safe_float(yaw_cfg.integrator_min),
                safe_float(yaw_cfg.integrator_max),
                safe_float(yaw_cfg.output_min),
                safe_float(yaw_cfg.output_max)
            );
            return send_json_response(req, "200 OK", json);
        }

        // PUT /api/pid/{1..4|yaw} : Update a single BDC motor or Yaw PID config and persist to NVS
        esp_err_t put_single_pid_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            constexpr std::string_view prefix = "/api/pid/";
            const std::string_view uri(req->uri);
            if (!uri.starts_with(prefix))
            {
                return send_json_error(req, "400 Bad Request", "Invalid PID target");
            }
            const std::string_view target = uri.substr(prefix.size());

            char body[512]{};
            size_t body_len = 0;
            if (!read_request_body(req, body, sizeof(body), body_len))
            {
                return send_json_error(req, "400 Bad Request", "Invalid request body");
            }

            const JsonPtr root = parse_json(std::string_view(body, body_len));
            if (!root)
            {
                return send_json_error(req, "400 Bad Request", "Malformed JSON body");
            }

            espp::Pid::Config new_cfg{};
            const char* err_msg = nullptr;
            if (!parse_pid_object(root.get(), new_cfg, err_msg))
            {
                return send_json_error(req, "400 Bad Request", err_msg);
            }

            if (target == "yaw")
            {
                {
                    std::lock_guard lock(g_pid_mutex);
                    const esp_err_t err = robot::pid_storage::save(robot::pid_storage::Controller::yaw, new_cfg);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Failed to save Yaw PID to NVS: %s", esp_err_to_name(err));
                        return send_json_error(req, "500 Internal Server Error", "Failed to persist Yaw PID to NVS");
                    }
                    {
                        std::lock_guard yaw_lock(ctx->sharing_variables.yaw_pid_mutex);
                        ctx->sharing_variables.yaw_pid_config = new_cfg;
                    }
                    ctx->sharing_variables.yaw_pid_dirty.store(true, std::memory_order_release);
                }

                ESP_LOGI(
                    TAG,
                    "Updated & persisted Yaw PID: kp=%.4f ki=%.4f kd=%.4f int=[%.2f,%.2f] out=[%.2f,%.2f]",
                    new_cfg.kp,
                    new_cfg.ki,
                    new_cfg.kd,
                    new_cfg.integrator_min,
                    new_cfg.integrator_max,
                    new_cfg.output_min,
                    new_cfg.output_max
                );
                return send_json_response(req, "200 OK", R"({"ok":true,"id":"yaw","persisted":true})");
            }

            if (target.size() != 1 || target[0] < '1' || target[0] > '4')
            {
                return send_json_error(req, "400 Bad Request", "PID target must be 1..4 or yaw");
            }
            const size_t motor_idx = static_cast<size_t>(target[0] - '1');

            {
                std::lock_guard lock(g_pid_mutex);
                const esp_err_t err = robot::pid_storage::save(MOTOR_CONTROLLERS[motor_idx], new_cfg);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Failed to save motor %u PID to NVS: %s", static_cast<unsigned>(motor_idx + 1),
                             esp_err_to_name(err));
                    return send_json_error(req, "500 Internal Server Error", "Failed to persist PID to NVS");
                }
                ctx->devices.motors[motor_idx].temporary_override_pid(new_cfg);
            }

            ESP_LOGI(
                TAG,
                "Updated & persisted Motor %u PID: kp=%.4f ki=%.4f kd=%.4f int=[%.2f,%.2f] out=[%.2f,%.2f]",
                static_cast<unsigned>(motor_idx + 1),
                new_cfg.kp,
                new_cfg.ki,
                new_cfg.kd,
                new_cfg.integrator_min,
                new_cfg.integrator_max,
                new_cfg.output_min,
                new_cfg.output_max
            );

            char resp[128]{};
            std::snprintf(resp, sizeof(resp), R"({"ok":true,"id":%u,"persisted":true})",
                          static_cast<unsigned>(motor_idx + 1));
            return send_json_response(req, "200 OK", resp);
        }

        // PUT /api/pid : Batch update all 4 BDC motors' PID configs (and optional Yaw PID) and persist to NVS
        esp_err_t put_all_pid_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            char body[2048]{};
            size_t body_len = 0;
            if (!read_request_body(req, body, sizeof(body), body_len))
            {
                return send_json_error(req, "400 Bad Request", "Invalid request body");
            }

            const JsonPtr root = parse_json(std::string_view(body, body_len));
            if (!root)
            {
                return send_json_error(req, "400 Bad Request", "Malformed JSON body");
            }

            const cJSON* motors_arr = cJSON_IsArray(root.get())
                                          ? root.get()
                                          : cJSON_GetObjectItemCaseSensitive(root.get(), "motors");
            if (!cJSON_IsArray(motors_arr))
            {
                return send_json_error(req, "400 Bad Request", "Expected 'motors' array with 4 objects");
            }
            if (cJSON_GetArraySize(motors_arr) != 4)
            {
                return send_json_error(req, "400 Bad Request", "Expected exactly 4 motor PID configs");
            }

            std::array<espp::Pid::Config, 4> new_configs{};
            for (int i = 0; i < 4; ++i)
            {
                const cJSON* item = cJSON_GetArrayItem(motors_arr, i);
                const char* err_msg = nullptr;
                if (!parse_pid_object(item, new_configs[static_cast<size_t>(i)], err_msg))
                {
                    return send_json_error(req, "400 Bad Request", err_msg);
                }
            }

            bool has_yaw = false;
            espp::Pid::Config new_yaw_cfg{};
            if (cJSON_IsObject(root.get()))
            {
                const cJSON* yaw_obj = cJSON_GetObjectItemCaseSensitive(root.get(), "yaw");
                if (yaw_obj != nullptr && !cJSON_IsNull(yaw_obj))
                {
                    const char* yaw_err = nullptr;
                    if (!parse_pid_object(yaw_obj, new_yaw_cfg, yaw_err))
                    {
                        return send_json_error(req, "400 Bad Request", yaw_err);
                    }
                    has_yaw = true;
                }
            }

            {
                std::lock_guard lock(g_pid_mutex);
                for (size_t i = 0; i < 4; ++i)
                {
                    const esp_err_t err = robot::pid_storage::save(MOTOR_CONTROLLERS[i], new_configs[i]);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Failed to save motor %u PID to NVS: %s", static_cast<unsigned>(i + 1),
                                 esp_err_to_name(err));
                        return send_json_error(req, "500 Internal Server Error", "Failed to persist PID to NVS");
                    }
                    ctx->devices.motors[i].temporary_override_pid(new_configs[i]);
                }
                if (has_yaw)
                {
                    const esp_err_t err = robot::pid_storage::save(robot::pid_storage::Controller::yaw, new_yaw_cfg);
                    if (err != ESP_OK)
                    {
                        ESP_LOGE(TAG, "Failed to save Yaw PID to NVS: %s", esp_err_to_name(err));
                        return send_json_error(req, "500 Internal Server Error", "Failed to persist Yaw PID to NVS");
                    }
                    {
                        std::lock_guard yaw_lock(ctx->sharing_variables.yaw_pid_mutex);
                        ctx->sharing_variables.yaw_pid_config = new_yaw_cfg;
                    }
                    ctx->sharing_variables.yaw_pid_dirty.store(true, std::memory_order_release);
                }
            }

            ESP_LOGI(TAG, "Updated & persisted all 4 BDC motor PID configs%s", has_yaw ? " + Yaw PID" : "");
            return send_json_response(req, "200 OK",
                                      has_yaw
                                          ? R"({"ok":true,"count":5,"yaw":true,"persisted":true})"
                                          : R"({"ok":true,"count":4,"yaw":false,"persisted":true})");
        }

        // GET /api/control/target : Read current target velocity (vx, vy, yaw_rad)
        esp_err_t get_control_target_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            float vx = 0.0f;
            float vy = 0.0f;
            float yaw_rad = 0.0f;
            {
                std::lock_guard lock(ctx->sharing_variables.target_speed_mutex);
                vx = safe_float(ctx->sharing_variables.target_vx_m);
                vy = safe_float(ctx->sharing_variables.target_vy_m);
                yaw_rad = safe_float(ctx->sharing_variables.target_yaw_rad);
            }
            const float yaw_deg = yaw_rad * (180.0f / std::numbers::pi_v<float>);

            char resp[192]{};
            std::snprintf(
                resp,
                sizeof(resp),
                R"({"ok":true,"vx":%.4f,"vy":%.4f,"yaw_rad":%.6f,"yaw_deg":%.3f})",
                vx,
                vy,
                yaw_rad,
                yaw_deg
            );
            return send_json_response(req, "200 OK", resp);
        }

        // PUT /api/control/target : Remotely update target velocity (vx, vy, yaw_rad / yaw_deg)
        esp_err_t put_control_target_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            char body[256]{};
            size_t body_len = 0;
            if (!read_request_body(req, body, sizeof(body), body_len))
            {
                return send_json_error(req, "400 Bad Request", "Invalid request body");
            }

            const JsonPtr root = parse_json(std::string_view(body, body_len));
            if (!root)
            {
                return send_json_error(req, "400 Bad Request", "Malformed JSON body");
            }

            float req_vx = 0.0f;
            float req_vy = 0.0f;
            float req_yaw_rad = 0.0f;
            float req_yaw_deg = 0.0f;

            const bool has_vx = get_json_float(root.get(), "vx", req_vx);
            const bool has_vy = get_json_float(root.get(), "vy", req_vy);
            const bool has_yaw_rad = get_json_float(root.get(), "yaw_rad", req_yaw_rad);
            const bool has_yaw_deg = !has_yaw_rad && get_json_float(root.get(), "yaw_deg", req_yaw_deg);
            if (has_yaw_deg)
            {
                req_yaw_rad = req_yaw_deg * (std::numbers::pi_v<float> / 180.0f);
            }

            if (!has_vx && !has_vy && !has_yaw_rad && !has_yaw_deg)
            {
                return send_json_error(req, "400 Bad Request", "Expected at least one of vx, vy, yaw_rad, yaw_deg");
            }

            float cur_vx = 0.0f;
            float cur_vy = 0.0f;
            float cur_yaw_rad = 0.0f;
            {
                std::lock_guard lock(ctx->sharing_variables.target_speed_mutex);
                if (has_vx) ctx->sharing_variables.target_vx_m = req_vx;
                if (has_vy) ctx->sharing_variables.target_vy_m = req_vy;
                if (has_yaw_rad || has_yaw_deg) ctx->sharing_variables.target_yaw_rad = req_yaw_rad;

                cur_vx = safe_float(ctx->sharing_variables.target_vx_m);
                cur_vy = safe_float(ctx->sharing_variables.target_vy_m);
                cur_yaw_rad = safe_float(ctx->sharing_variables.target_yaw_rad);
            }
            const float cur_yaw_deg = cur_yaw_rad * (180.0f / std::numbers::pi_v<float>);

            ESP_LOGI(TAG, "Target velocity updated: vx=%.3f m/s, vy=%.3f m/s, yaw=%.3f rad (%.1f deg)",
                     cur_vx, cur_vy, cur_yaw_rad, cur_yaw_deg);

            char resp[192]{};
            std::snprintf(
                resp,
                sizeof(resp),
                R"({"ok":true,"vx":%.4f,"vy":%.4f,"yaw_rad":%.6f,"yaw_deg":%.3f})",
                cur_vx,
                cur_vy,
                cur_yaw_rad,
                cur_yaw_deg
            );
            return send_json_response(req, "200 OK", resp);
        }

        // GET /api/control/state : Query whether ControllerTask is running or paused
        esp_err_t get_control_state_handler(httpd_req_t* req)
        {
            const bool running = !g_controller_paused.load();
            return send_json_response(req, "200 OK",
                                      running ? R"({"ok":true,"running":true})" : R"({"ok":true,"running":false})");
        }

        // PUT /api/control/state : Pause or resume ControllerTask via controller_mutex
        esp_err_t put_control_state_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            char body[128]{};
            size_t body_len = 0;
            if (!read_request_body(req, body, sizeof(body), body_len))
            {
                return send_json_error(req, "400 Bad Request", "Invalid request body");
            }

            const JsonPtr root = parse_json(std::string_view(body, body_len));
            bool want_running = true;
            if (!root || !get_json_bool(root.get(), "running", want_running))
            {
                return send_json_error(req, "400 Bad Request", "Expected boolean field 'running'");
            }

            const bool currently_paused = g_controller_paused.load();
            if (!want_running && !currently_paused)
            {
                ctx->sharing_variables.controller_mutex.lock();
                for (auto& motor : ctx->devices.motors)
                {
                    motor.stop();
                }
                g_controller_paused.store(true);
                ESP_LOGI(TAG, "ControllerTask PAUSED via Web API (motors coasted)");
            }
            else if (want_running && currently_paused)
            {
                g_controller_paused.store(false);
                ctx->sharing_variables.controller_mutex.unlock();
                ESP_LOGI(TAG, "ControllerTask RESUMED via Web API");
            }

            const bool now_running = !g_controller_paused.load();
            return send_json_response(req, "200 OK",
                                      now_running
                                          ? R"({"ok":true,"running":true})"
                                          : R"({"ok":true,"running":false})");
        }

        // GET /api/imu/config : Read current IMU mounting rotation angle (in radians and degrees)
        esp_err_t get_imu_config_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }
            const float rad = safe_float(ctx->devices.imu.get_rotate_angle());
            const float deg = rad * (180.0f / std::numbers::pi_v<float>);

            char resp[160]{};
            std::snprintf(
                resp,
                sizeof(resp),
                R"({"ok":true,"rotate_angle_rad":%.6f,"rotate_angle_deg":%.3f})",
                rad,
                deg
            );
            return send_json_response(req, "200 OK", resp);
        }

        // PUT /api/imu/config : Update IMU mounting rotation angle, refresh trig cache, and persist to NVS
        esp_err_t put_imu_config_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }

            char body[256]{};
            size_t body_len = 0;
            if (!read_request_body(req, body, sizeof(body), body_len))
            {
                return send_json_error(req, "400 Bad Request", "Invalid request body");
            }

            const JsonPtr root = parse_json(std::string_view(body, body_len));
            if (!root)
            {
                return send_json_error(req, "400 Bad Request", "Malformed JSON body");
            }

            float angle_rad = 0.0f;
            float angle_deg = 0.0f;
            if (get_json_float(root.get(), "rotate_angle_rad", angle_rad))
            {
                // Direct radian value provided
            }
            else if (get_json_float(root.get(), "rotate_angle_deg", angle_deg))
            {
                angle_rad = angle_deg * (std::numbers::pi_v<float> / 180.0f);
            }
            else
            {
                return send_json_error(req, "400 Bad Request", "Expected rotate_angle_deg or rotate_angle_rad");
            }

            if (!std::isfinite(angle_rad) || std::abs(angle_rad) > 2.0f * std::numbers::pi_v<float> + 0.01f)
            {
                return send_json_error(req, "400 Bad Request", "Rotation angle must be within [-360, 360] deg");
            }

            {
                std::lock_guard lock(g_pid_mutex);
                const esp_err_t err = robot::pid_storage::save_imu_rotation(angle_rad);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "Failed to persist IMU rotation to NVS: %s", esp_err_to_name(err));
                    return send_json_error(req, "500 Internal Server Error", "Failed to persist IMU rotation to NVS");
                }
                ctx->devices.imu.set_rotate_angle(angle_rad);
            }

            const float saved_deg = angle_rad * (180.0f / std::numbers::pi_v<float>);
            ESP_LOGI(TAG, "Updated & persisted IMU rotate_angle: %.2f deg (%.6f rad)", saved_deg, angle_rad);

            char resp[192]{};
            std::snprintf(
                resp,
                sizeof(resp),
                R"({"ok":true,"rotate_angle_rad":%.6f,"rotate_angle_deg":%.3f,"persisted":true})",
                angle_rad,
                saved_deg
            );
            return send_json_response(req, "200 OK", resp);
        }

        // POST /api/imu/reset_ahrs : Zero out Mahony AHRS attitude quaternion and integral terms
        esp_err_t post_reset_ahrs_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }
            ctx->devices.imu.reset_ahrs();
            ESP_LOGI(TAG, "AHRS attitude quaternion reset to identity");
            return send_json_response(req, "200 OK", R"({"ok":true,"message":"AHRS reset"})");
        }

        // POST /api/imu/calibrate : Trigger non-blocking 300-sample level accelerometer & gyroscope bias calibration
        esp_err_t post_calibrate_imu_handler(httpd_req_t* req)
        {
            auto* ctx = static_cast<robot::tasks::sharing_contents*>(req->user_ctx);
            if (ctx == nullptr)
            {
                return send_json_error(req, "500 Internal Server Error", "Missing context");
            }
            if (ctx->devices.imu.is_calibrating())
            {
                return send_json_error(req, "409 Conflict", "IMU calibration already in progress");
            }
            ctx->devices.imu.start_calibration();
            ESP_LOGI(TAG, "Started non-blocking 6-axis IMU calibration (%d samples)",
                     robot::gy521::CORRECTION_SAMPLES);

            char resp[128]{};
            std::snprintf(
                resp,
                sizeof(resp),
                R"({"ok":true,"samples":%d,"duration_ms":%d})",
                robot::gy521::CORRECTION_SAMPLES,
                robot::gy521::CORRECTION_SAMPLES * 10
            );
            return send_json_response(req, "200 OK", resp);
        }
    }

    esp_err_t register_http_routes(httpd_handle_t server, robot::tasks::sharing_contents* ctx)
    {
        const std::array<httpd_uri_t, 14> routes = {
            {
                {
                    .uri = "/api/info",
                    .method = HTTP_GET,
                    .handler = get_info_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/telemetry",
                    .method = HTTP_GET,
                    .handler = get_telemetry_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/pid",
                    .method = HTTP_GET,
                    .handler = get_pid_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/pid",
                    .method = HTTP_PUT,
                    .handler = put_all_pid_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/pid/*",
                    .method = HTTP_PUT,
                    .handler = put_single_pid_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/control/target",
                    .method = HTTP_GET,
                    .handler = get_control_target_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/control/target",
                    .method = HTTP_PUT,
                    .handler = put_control_target_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/control/state",
                    .method = HTTP_GET,
                    .handler = get_control_state_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/control/state",
                    .method = HTTP_PUT,
                    .handler = put_control_state_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/imu/config",
                    .method = HTTP_GET,
                    .handler = get_imu_config_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/imu/config",
                    .method = HTTP_PUT,
                    .handler = put_imu_config_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/imu/reset_ahrs",
                    .method = HTTP_POST,
                    .handler = post_reset_ahrs_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/api/imu/calibrate",
                    .method = HTTP_POST,
                    .handler = post_calibrate_imu_handler,
                    .user_ctx = ctx,
                },
                {
                    .uri = "/*",
                    .method = HTTP_OPTIONS,
                    .handler = options_handler,
                    .user_ctx = nullptr,
                },
            }
        };

        for (const auto& route : routes)
        {
            const esp_err_t err = httpd_register_uri_handler(server, &route);
            if (err != ESP_OK)
            {
                return err;
            }
        }
        return ESP_OK;
    }
}

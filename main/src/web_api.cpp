#include "include/my_tasks.h"
#include "include/pid_storage.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <numbers>
#include <string_view>

#include "esp_app_desc.h"
#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "lwip/sockets.h"

namespace
{
    constexpr const char* TAG = "web_api";

    // ======================== Hardcoded SoftAP Configuration ========================
    // ESP32 broadcasts its own 2.4GHz WiFi hotspot (default gateway IP: 192.168.4.1).
#ifndef ROBOT_WIFI_SSID
#define ROBOT_WIFI_SSID "Robot"
#endif

#ifndef ROBOT_WIFI_PASS
#define ROBOT_WIFI_PASS "12345678"
#endif

    constexpr uint8_t WIFI_AP_CHANNEL = 6;
    constexpr uint8_t WIFI_AP_MAX_CONN = 4;

    constexpr uint8_t ESP_APP_IMAGE_MAGIC = 0xE9;
    constexpr size_t OTA_RECV_BUF_SIZE = 4096;
    constexpr int OTA_MAX_TIMEOUT_RETRIES = 3;

    constexpr uint32_t WS_TELEMETRY_MAGIC = 0x52425431U; // "RBT1"
    constexpr uint32_t WS_DEFAULT_INTERVAL_MS = 33; // ~30 Hz default push rate
    constexpr uint32_t WS_MIN_INTERVAL_MS = 15; // Max ~66 Hz
    constexpr uint32_t WS_MAX_INTERVAL_MS = 1000; // Min 1 Hz
    constexpr size_t MAX_HTTPD_CLIENTS = 8;

    // 64-byte little-endian binary telemetry frame sent over WebSocket (/ws)
    struct __attribute__ ((packed)) WsTelemetryPacket
    {
        uint32_t magic;
        uint32_t timestamp_ms;
        float ax;
        float ay;
        float az;
        float gx;
        float gy;
        float gz;
        float yaw;
        float pitch;
        float roll;
        float battery_voltage;
        float motors_rps[4];
    };
    static_assert(sizeof(WsTelemetryPacket) == 64, "WsTelemetryPacket must be 64 bytes");

    httpd_handle_t s_httpd_server = nullptr;
    std::atomic<bool> s_ota_in_progress{false};
    std::atomic<bool> s_pending_reboot{false};
    std::atomic<bool> s_ws_work_queued{false};
    std::atomic<uint32_t> s_ws_interval_ms{WS_DEFAULT_INTERVAL_MS};
    std::atomic<bool> s_controller_paused{false};
    char s_ip_addr_str[16] = "192.168.4.1";
    std::mutex s_pid_mutex;

    float safe_float(const float val)
    {
        return std::isfinite(val) ? val : 0.0f;
    }

    void configure_ws_socket_low_latency(const int sockfd)
    {
        if (sockfd < 0) return;
        int nodelay = 1;
        lwip_setsockopt(sockfd, IPPROTO_TCP, TCP_NODELAY, &nodelay, sizeof(nodelay));

        // Prevent a dead client socket from stalling the httpd thread during RF dropouts
        timeval snd_timeout{
            .tv_sec = 0,
            .tv_usec = 250000,
        };
        lwip_setsockopt(sockfd, SOL_SOCKET, SO_SNDTIMEO, &snd_timeout, sizeof(snd_timeout));
    }

    void mark_ota_partition_valid_if_needed()
    {
        const esp_partition_t* running = esp_ota_get_running_partition();
        esp_ota_img_states_t ota_state{};
        if (running != nullptr && esp_ota_get_state_partition(running, &ota_state) == ESP_OK)
        {
            if (ota_state == ESP_OTA_IMG_PENDING_VERIFY)
            {
                ESP_LOGI(TAG, "OTA pending verify on '%s', marking app valid", running->label);
                esp_ota_mark_app_valid_cancel_rollback();
            }
        }
    }

    int get_connected_client_rssi()
    {
        wifi_sta_list_t sta_list{};
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK && sta_list.num > 0)
        {
            return sta_list.sta[0].rssi;
        }
        return 0;
    }

    void wifi_event_handler(void* /*arg*/, const esp_event_base_t event_base, const int32_t event_id,
                            void* /*event_data*/)
    {
        if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED)
        {
            ESP_LOGI(TAG, "Station joined SoftAP '%s'", ROBOT_WIFI_SSID);
        }
        else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED)
        {
            ESP_LOGI(TAG, "Station left SoftAP '%s'", ROBOT_WIFI_SSID);
        }
    }

    // ======================== CORS & JSON Response Helpers ========================
    void set_cors_headers(httpd_req_t* req)
    {
        httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Methods", "GET, POST, PUT, OPTIONS");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Headers", "Content-Type, X-Requested-With");
        httpd_resp_set_hdr(req, "Access-Control-Allow-Private-Network", "true");
    }

    esp_err_t send_json_response(httpd_req_t* req, const char* status, const char* json_body)
    {
        set_cors_headers(req);
        httpd_resp_set_status(req, status);
        httpd_resp_set_type(req, "application/json; charset=utf-8");
        return httpd_resp_send(req, json_body, HTTPD_RESP_USE_STRLEN);
    }

    esp_err_t send_json_error(httpd_req_t* req, const char* status, const char* message)
    {
        char buf[192]{};
        std::snprintf(buf, sizeof(buf), R"({"ok":false,"error":"%s"})", message);
        return send_json_response(req, status, buf);
    }

    // ======================== Minimal JSON Parser ========================
    void skip_ws(std::string_view sv, size_t& pos)
    {
        while (pos < sv.size() && std::isspace(static_cast<unsigned char>(sv[pos])))
        {
            ++pos;
        }
    }

    bool extract_json_float(std::string_view obj_sv, std::string_view key, float& out_val)
    {
        size_t pos = 0;
        skip_ws(obj_sv, pos);
        if (pos >= obj_sv.size() || obj_sv[pos] != '{') return false;
        ++pos;

        while (pos < obj_sv.size())
        {
            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size() || obj_sv[pos] == '}') break;
            if (obj_sv[pos] == ',')
            {
                ++pos;
                continue;
            }
            if (obj_sv[pos] != '"') return false;
            ++pos;

            const size_t key_start = pos;
            while (pos < obj_sv.size() && obj_sv[pos] != '"')
            {
                if (obj_sv[pos] == '\\') ++pos;
                ++pos;
            }
            if (pos >= obj_sv.size()) return false;
            const std::string_view current_key = obj_sv.substr(key_start, pos - key_start);
            ++pos; // Skip closing quote

            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size() || obj_sv[pos] != ':') return false;
            ++pos;
            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size()) return false;

            if (current_key == key)
            {
                // Copy numeric token into null-terminated buffer for strtof
                char num_buf[48]{};
                size_t len = 0;
                while (pos + len < obj_sv.size() && len < sizeof(num_buf) - 1)
                {
                    const char c = obj_sv[pos + len];
                    if (c == ',' || c == '}' || c == ']' || std::isspace(static_cast<unsigned char>(c))) break;
                    num_buf[len++] = c;
                }
                if (len == 0) return false;
                char* end_ptr = nullptr;
                const float parsed = std::strtof(num_buf, &end_ptr);
                if (end_ptr != num_buf + len || !std::isfinite(parsed)) return false;
                out_val = parsed;
                return true;
            }

            // Skip non-matching value token
            if (obj_sv[pos] == '"')
            {
                ++pos;
                while (pos < obj_sv.size() && obj_sv[pos] != '"')
                {
                    if (obj_sv[pos] == '\\') ++pos;
                    ++pos;
                }
                if (pos < obj_sv.size()) ++pos;
            }
            else if (obj_sv[pos] == '{' || obj_sv[pos] == '[')
            {
                const char open_ch = obj_sv[pos];
                const char close_ch = (open_ch == '{') ? '}' : ']';
                int depth = 0;
                while (pos < obj_sv.size())
                {
                    if (obj_sv[pos] == open_ch) ++depth;
                    else if (obj_sv[pos] == close_ch && --depth == 0)
                    {
                        ++pos;
                        break;
                    }
                    ++pos;
                }
            }
            else
            {
                while (pos < obj_sv.size() && obj_sv[pos] != ',' && obj_sv[pos] != '}')
                {
                    ++pos;
                }
            }
        }
        return false;
    }

    bool extract_json_bool(std::string_view obj_sv, std::string_view key, bool& out_val)
    {
        size_t pos = 0;
        skip_ws(obj_sv, pos);
        if (pos >= obj_sv.size() || obj_sv[pos] != '{') return false;
        ++pos;

        while (pos < obj_sv.size())
        {
            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size() || obj_sv[pos] == '}') break;
            if (obj_sv[pos] == ',')
            {
                ++pos;
                continue;
            }
            if (obj_sv[pos] != '"') return false;
            ++pos;

            const size_t key_start = pos;
            while (pos < obj_sv.size() && obj_sv[pos] != '"')
            {
                if (obj_sv[pos] == '\\') ++pos;
                ++pos;
            }
            if (pos >= obj_sv.size()) return false;
            const std::string_view current_key = obj_sv.substr(key_start, pos - key_start);
            ++pos;

            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size() || obj_sv[pos] != ':') return false;
            ++pos;
            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size()) return false;

            if (current_key == key)
            {
                if (obj_sv.substr(pos).starts_with("true"))
                {
                    out_val = true;
                    return true;
                }
                if (obj_sv.substr(pos).starts_with("false"))
                {
                    out_val = false;
                    return true;
                }
                return false;
            }

            if (obj_sv[pos] == '"')
            {
                ++pos;
                while (pos < obj_sv.size() && obj_sv[pos] != '"')
                {
                    if (obj_sv[pos] == '\\') ++pos;
                    ++pos;
                }
                if (pos < obj_sv.size()) ++pos;
            }
            else if (obj_sv[pos] == '{' || obj_sv[pos] == '[')
            {
                const char open_ch = obj_sv[pos];
                const char close_ch = (open_ch == '{') ? '}' : ']';
                int depth = 0;
                while (pos < obj_sv.size())
                {
                    if (obj_sv[pos] == open_ch) ++depth;
                    else if (obj_sv[pos] == close_ch && --depth == 0)
                    {
                        ++pos;
                        break;
                    }
                    ++pos;
                }
            }
            else
            {
                while (pos < obj_sv.size() && obj_sv[pos] != ',' && obj_sv[pos] != '}')
                {
                    ++pos;
                }
            }
        }
        return false;
    }

    bool extract_json_object(std::string_view obj_sv, std::string_view key, std::string_view& out_obj)
    {
        size_t pos = 0;
        skip_ws(obj_sv, pos);
        if (pos >= obj_sv.size() || obj_sv[pos] != '{') return false;
        ++pos;

        while (pos < obj_sv.size())
        {
            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size() || obj_sv[pos] == '}') break;
            if (obj_sv[pos] == ',')
            {
                ++pos;
                continue;
            }
            if (obj_sv[pos] != '"') return false;
            ++pos;

            const size_t key_start = pos;
            while (pos < obj_sv.size() && obj_sv[pos] != '"')
            {
                if (obj_sv[pos] == '\\') ++pos;
                ++pos;
            }
            if (pos >= obj_sv.size()) return false;
            const std::string_view current_key = obj_sv.substr(key_start, pos - key_start);
            ++pos;

            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size() || obj_sv[pos] != ':') return false;
            ++pos;
            skip_ws(obj_sv, pos);
            if (pos >= obj_sv.size()) return false;

            if (current_key == key)
            {
                if (obj_sv[pos] != '{') return false;
                const size_t start = pos;
                int depth = 0;
                while (pos < obj_sv.size())
                {
                    if (obj_sv[pos] == '{') ++depth;
                    else if (obj_sv[pos] == '}' && --depth == 0)
                    {
                        out_obj = obj_sv.substr(start, pos - start + 1);
                        return true;
                    }
                    ++pos;
                }
                return false;
            }

            if (obj_sv[pos] == '"')
            {
                ++pos;
                while (pos < obj_sv.size() && obj_sv[pos] != '"')
                {
                    if (obj_sv[pos] == '\\') ++pos;
                    ++pos;
                }
                if (pos < obj_sv.size()) ++pos;
            }
            else if (obj_sv[pos] == '{' || obj_sv[pos] == '[')
            {
                const char open_ch = obj_sv[pos];
                const char close_ch = (open_ch == '{') ? '}' : ']';
                int depth = 0;
                while (pos < obj_sv.size())
                {
                    if (obj_sv[pos] == open_ch) ++depth;
                    else if (obj_sv[pos] == close_ch && --depth == 0)
                    {
                        ++pos;
                        break;
                    }
                    ++pos;
                }
            }
            else
            {
                while (pos < obj_sv.size() && obj_sv[pos] != ',' && obj_sv[pos] != '}')
                {
                    ++pos;
                }
            }
        }
        return false;
    }

    bool parse_pid_object(std::string_view obj_sv, espp::Pid::Config& cfg, const char*& err_msg)
    {
        if (!extract_json_float(obj_sv, "kp", cfg.kp) ||
            !extract_json_float(obj_sv, "ki", cfg.ki) ||
            !extract_json_float(obj_sv, "kd", cfg.kd) ||
            !extract_json_float(obj_sv, "integrator_min", cfg.integrator_min) ||
            !extract_json_float(obj_sv, "integrator_max", cfg.integrator_max) ||
            !extract_json_float(obj_sv, "output_min", cfg.output_min) ||
            !extract_json_float(obj_sv, "output_max", cfg.output_max))
        {
            err_msg = "Missing or invalid PID numeric fields";
            return false;
        }
        if (cfg.integrator_min > cfg.integrator_max)
        {
            err_msg = "integrator_min must be <= integrator_max";
            return false;
        }
        if (cfg.output_min > cfg.output_max)
        {
            err_msg = "output_min must be <= output_max";
            return false;
        }
        return true;
    }

    bool read_request_body(httpd_req_t* req, char* buf, const size_t buf_cap, size_t& out_len)
    {
        if (req->content_len <= 0 || req->content_len >= buf_cap)
        {
            return false;
        }
        size_t total = 0;
        while (total < req->content_len)
        {
            const int received = httpd_req_recv(req, buf + total, req->content_len - total);
            if (received <= 0)
            {
                if (received == HTTPD_SOCK_ERR_TIMEOUT) continue;
                return false;
            }
            total += static_cast<size_t>(received);
        }
        buf[total] = '\0';
        out_len = total;
        return true;
    }

    constexpr std::array<robot::pid_storage::Controller, 4> MOTOR_CONTROLLERS = {
        robot::pid_storage::Controller::motor1,
        robot::pid_storage::Controller::motor2,
        robot::pid_storage::Controller::motor3,
        robot::pid_storage::Controller::motor4,
    };

    // ======================== WebSocket Handler & Async Broadcaster ========================

    // GET /ws : WebSocket endpoint (receives rate config and ping frames; telemetry is pushed in binary)
    esp_err_t ws_handler(httpd_req_t* req)
    {
        const int sockfd = httpd_req_to_sockfd(req);
        if (req->method == HTTP_GET)
        {
            configure_ws_socket_low_latency(sockfd);
            ESP_LOGI(TAG, "WebSocket client connected (fd=%d)", sockfd);
            return ESP_OK;
        }

        httpd_ws_frame_t ws_pkt{};
        ws_pkt.type = HTTPD_WS_TYPE_TEXT;
        esp_err_t ret = httpd_ws_recv_frame(req, &ws_pkt, 0);
        if (ret != ESP_OK) return ret;

        if (ws_pkt.len == 0 || ws_pkt.len > 256)
        {
            return ESP_OK;
        }

        std::array<uint8_t, 257> payload_buf{};
        ws_pkt.payload = payload_buf.data();
        ret = httpd_ws_recv_frame(req, &ws_pkt, ws_pkt.len);
        if (ret != ESP_OK) return ret;
        payload_buf[ws_pkt.len] = 0;

        if (ws_pkt.type == HTTPD_WS_TYPE_TEXT)
        {
            const std::string_view msg(reinterpret_cast<const char*>(payload_buf.data()), ws_pkt.len);

            float req_interval = 0.0f;
            if (extract_json_float(msg, "interval_ms", req_interval))
            {
                const auto clamped = std::clamp(
                    static_cast<uint32_t>(std::lround(req_interval)),
                    WS_MIN_INTERVAL_MS,
                    WS_MAX_INTERVAL_MS
                );
                s_ws_interval_ms.store(clamped);
            }

            float ping_id = 0.0f;
            if (extract_json_float(msg, "ping", ping_id))
            {
                const int rssi = get_connected_client_rssi();
                char pong_json[96]{};
                const int pong_len = std::snprintf(
                    pong_json,
                    sizeof(pong_json),
                    R"({"pong":%.0f,"rssi":%d})",
                    ping_id,
                    rssi
                );
                httpd_ws_frame_t resp_pkt{};
                resp_pkt.final = true;
                resp_pkt.type = HTTPD_WS_TYPE_TEXT;
                resp_pkt.payload = reinterpret_cast<uint8_t*>(pong_json);
                resp_pkt.len = static_cast<size_t>(pong_len);
                return httpd_ws_send_frame(req, &resp_pkt);
            }
        }
        return ESP_OK;
    }

    bool has_active_ws_clients(httpd_handle_t server, int* out_ws_fds, size_t& out_count)
    {
        out_count = 0;
        if (server == nullptr) return false;

        std::array < int, MAX_HTTPD_CLIENTS > client_fds{};
        size_t fds_count = client_fds.size();
        if (httpd_get_client_list(server, &fds_count, client_fds.data()) != ESP_OK)
        {
            return false;
        }

        for (size_t i = 0; i < fds_count; ++i)
        {
            if (httpd_ws_get_fd_info(server, client_fds[i]) == HTTPD_WS_CLIENT_WEBSOCKET)
            {
                out_ws_fds[out_count++] = client_fds[i];
            }
        }
        return out_count > 0;
    }

    // Executed inside httpd context via httpd_queue_work (zero heap allocs per frame)
    void ws_broadcast_work_cb(void* arg)
    {
        struct QueueFlagReset
        {
            ~QueueFlagReset() { s_ws_work_queued.store(false); }
        } reset_guard;

        auto* ctx = static_cast<robot::tasks::sharing_contents*>(arg);
        httpd_handle_t server = s_httpd_server;
        if (ctx == nullptr || server == nullptr || s_ota_in_progress.load())
        {
            return;
        }

        std::array < int, MAX_HTTPD_CLIENTS > ws_fds{};
        size_t ws_count = 0;
        if (!has_active_ws_clients(server, ws_fds.data(), ws_count))
        {
            return;
        }

        const uint64_t now_ms = static_cast<uint64_t>(esp_timer_get_time()) / 1000ULL;
        const auto imu = ctx->devices.imu.peek_data();
        WsTelemetryPacket pkt{
            .magic = WS_TELEMETRY_MAGIC,
            .timestamp_ms = static_cast<uint32_t>(now_ms),
            .ax = safe_float(imu.ax_m),
            .ay = safe_float(imu.ay_m),
            .az = safe_float(imu.az_m),
            .gx = safe_float(imu.gx_rad),
            .gy = safe_float(imu.gy_rad),
            .gz = safe_float(imu.gz_rad),
            .yaw = safe_float(imu.yaw_rad),
            .pitch = safe_float(imu.pitch_rad),
            .roll = safe_float(imu.roll_rad),
            .battery_voltage = safe_float(ctx->sharing_variables.battery_voltage_v.load()),
            .motors_rps = {
                safe_float(ctx->devices.motors[0].get_now_rps()),
                safe_float(ctx->devices.motors[1].get_now_rps()),
                safe_float(ctx->devices.motors[2].get_now_rps()),
                safe_float(ctx->devices.motors[3].get_now_rps()),
            },
        };

        httpd_ws_frame_t frame{};
        frame.final = true;
        frame.fragmented = false;
        frame.type = HTTPD_WS_TYPE_BINARY;
        frame.payload = reinterpret_cast<uint8_t*>(&pkt);
        frame.len = sizeof(pkt);

        for (size_t i = 0; i < ws_count; ++i)
        {
            if (httpd_ws_send_frame_async(server, ws_fds[i], &frame) != ESP_OK)
            {
                httpd_sess_trigger_close(server, ws_fds[i]);
            }
        }
    }

    // ======================== HTTP RESTful Route Handlers ========================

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
            s_ip_addr_str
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
            std::lock_guard lock(s_pid_mutex);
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

        espp::Pid::Config new_cfg{};
        const char* err_msg = nullptr;
        if (!parse_pid_object(std::string_view(body, body_len), new_cfg, err_msg))
        {
            return send_json_error(req, "400 Bad Request", err_msg);
        }

        if (target == "yaw")
        {
            {
                std::lock_guard lock(s_pid_mutex);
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
            std::lock_guard lock(s_pid_mutex);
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

        const std::string_view sv(body, body_len);
        const size_t arr_open = sv.find('[');
        const size_t arr_close = sv.rfind(']');
        if (arr_open == std::string_view::npos || arr_close == std::string_view::npos || arr_close <= arr_open)
        {
            return send_json_error(req, "400 Bad Request", "Expected 'motors' array with 4 objects");
        }

        std::array<espp::Pid::Config, 4> new_configs{};
        size_t motor_count = 0;
        size_t pos = arr_open + 1;
        while (pos < arr_close && motor_count < 4)
        {
            const size_t obj_start = sv.find('{', pos);
            if (obj_start == std::string_view::npos || obj_start >= arr_close) break;

            int depth = 0;
            size_t obj_end = obj_start;
            while (obj_end < arr_close)
            {
                if (sv[obj_end] == '{') ++depth;
                else if (sv[obj_end] == '}' && --depth == 0) break;
                ++obj_end;
            }
            if (depth != 0 || obj_end >= arr_close)
            {
                return send_json_error(req, "400 Bad Request", "Malformed JSON object in motors array");
            }

            const char* err_msg = nullptr;
            if (!parse_pid_object(sv.substr(obj_start, obj_end - obj_start + 1), new_configs[motor_count], err_msg))
            {
                return send_json_error(req, "400 Bad Request", err_msg);
            }
            ++motor_count;
            pos = obj_end + 1;
        }

        if (motor_count != 4)
        {
            return send_json_error(req, "400 Bad Request", "Expected exactly 4 motor PID configs");
        }

        bool has_yaw = false;
        espp::Pid::Config new_yaw_cfg{};
        std::string_view yaw_sv{};
        if (extract_json_object(sv, "yaw", yaw_sv))
        {
            const char* yaw_err = nullptr;
            if (!parse_pid_object(yaw_sv, new_yaw_cfg, yaw_err))
            {
                return send_json_error(req, "400 Bad Request", yaw_err);
            }
            has_yaw = true;
        }

        {
            std::lock_guard lock(s_pid_mutex);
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

        const std::string_view sv(body, body_len);
        float req_vx = 0.0f;
        float req_vy = 0.0f;
        float req_yaw_rad = 0.0f;
        float req_yaw_deg = 0.0f;

        const bool has_vx = extract_json_float(sv, "vx", req_vx);
        const bool has_vy = extract_json_float(sv, "vy", req_vy);
        const bool has_yaw_rad = extract_json_float(sv, "yaw_rad", req_yaw_rad);
        const bool has_yaw_deg = !has_yaw_rad && extract_json_float(sv, "yaw_deg", req_yaw_deg);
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
        const bool running = !s_controller_paused.load();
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

        bool want_running = true;
        if (!extract_json_bool(std::string_view(body, body_len), "running", want_running))
        {
            return send_json_error(req, "400 Bad Request", "Expected boolean field 'running'");
        }

        const bool currently_paused = s_controller_paused.load();
        if (!want_running && !currently_paused)
        {
            ctx->sharing_variables.controller_mutex.lock();
            for (auto& motor : ctx->devices.motors)
            {
                motor.stop();
            }
            s_controller_paused.store(true);
            ESP_LOGI(TAG, "ControllerTask PAUSED via Web API (motors coasted)");
        }
        else if (want_running && currently_paused)
        {
            s_controller_paused.store(false);
            ctx->sharing_variables.controller_mutex.unlock();
            ESP_LOGI(TAG, "ControllerTask RESUMED via Web API");
        }

        const bool now_running = !s_controller_paused.load();
        return send_json_response(req, "200 OK",
                                  now_running ? R"({"ok":true,"running":true})" : R"({"ok":true,"running":false})");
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

        const std::string_view sv(body, body_len);
        float angle_rad = 0.0f;
        float angle_deg = 0.0f;
        if (extract_json_float(sv, "rotate_angle_rad", angle_rad))
        {
            // Direct radian value provided
        }
        else if (extract_json_float(sv, "rotate_angle_deg", angle_deg))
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
            std::lock_guard lock(s_pid_mutex);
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
        ESP_LOGI(TAG, "Started non-blocking 6-axis IMU calibration (%d samples)", robot::gy521::CORRECTION_SAMPLES);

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

    // POST /api/ota : Stream raw .bin firmware image (application/octet-stream) to next OTA slot
    esp_err_t post_ota_handler(httpd_req_t* req)
    {
        bool expected = false;
        if (!s_ota_in_progress.compare_exchange_strong(expected, true))
        {
            return send_json_error(req, "409 Conflict", "OTA update already in progress");
        }

        struct OtaGuard
        {
            ~OtaGuard() { s_ota_in_progress.store(false); }
        } guard;

        const esp_partition_t* update_partition = esp_ota_get_next_update_partition(nullptr);
        if (update_partition == nullptr)
        {
            return send_json_error(req, "500 Internal Server Error", "No OTA partition available");
        }

        if (req->content_len <= sizeof(esp_app_desc_t))
        {
            return send_json_error(req, "400 Bad Request", "Firmware binary is empty or too small");
        }
        if (req->content_len > update_partition->size)
        {
            return send_json_error(req, "413 Content Too Large", "Firmware exceeds OTA partition size");
        }

        ESP_LOGI(
            TAG,
            "Starting OTA update to partition '%s' (offset 0x%lx, image size %u bytes)",
            update_partition->label,
            static_cast<unsigned long>(update_partition->address),
            static_cast<unsigned>(req->content_len)
        );

        auto buf = std::make_unique<char[]>(OTA_RECV_BUF_SIZE);
        esp_ota_handle_t ota_handle = 0;
        bool ota_begun = false;
        size_t total_received = 0;
        int timeout_retries = 0;

        while (total_received < req->content_len)
        {
            const size_t remaining = req->content_len - total_received;
            const size_t to_read = (remaining < OTA_RECV_BUF_SIZE) ? remaining : OTA_RECV_BUF_SIZE;
            const int received = httpd_req_recv(req, buf.get(), to_read);

            if (received <= 0)
            {
                if (received == HTTPD_SOCK_ERR_TIMEOUT && ++timeout_retries <= OTA_MAX_TIMEOUT_RETRIES)
                {
                    continue;
                }
                if (ota_begun) esp_ota_abort(ota_handle);
                ESP_LOGE(TAG, "OTA socket receive failed at %u / %u bytes", static_cast<unsigned>(total_received),
                         static_cast<unsigned>(req->content_len));
                return send_json_error(req, "408 Request Timeout", "OTA transfer interrupted");
            }
            timeout_retries = 0;

            if (!ota_begun)
            {
                if (static_cast<uint8_t>(buf[0]) != ESP_APP_IMAGE_MAGIC)
                {
                    ESP_LOGE(TAG, "Invalid firmware magic byte: 0x%02X (expected 0xE9)", static_cast<uint8_t>(buf[0]));
                    return send_json_error(req, "400 Bad Request",
                                           "Invalid ESP32 firmware .bin header (magic != 0xE9)");
                }
                const esp_err_t err = esp_ota_begin(update_partition, OTA_WITH_SEQUENTIAL_WRITES, &ota_handle);
                if (err != ESP_OK)
                {
                    ESP_LOGE(TAG, "esp_ota_begin failed: %s", esp_err_to_name(err));
                    return send_json_error(req, "500 Internal Server Error", "esp_ota_begin failed");
                }
                ota_begun = true;
            }

            const esp_err_t write_err = esp_ota_write(ota_handle, buf.get(), static_cast<size_t>(received));
            if (write_err != ESP_OK)
            {
                esp_ota_abort(ota_handle);
                ESP_LOGE(TAG, "esp_ota_write failed: %s", esp_err_to_name(write_err));
                return send_json_error(req, "500 Internal Server Error", "esp_ota_write failed");
            }

            total_received += static_cast<size_t>(received);
        }

        esp_err_t err = esp_ota_end(ota_handle);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_ota_end validation failed: %s", esp_err_to_name(err));
            return send_json_error(req, "400 Bad Request", "Firmware validation failed in esp_ota_end");
        }

        err = esp_ota_set_boot_partition(update_partition);
        if (err != ESP_OK)
        {
            ESP_LOGE(TAG, "esp_ota_set_boot_partition failed: %s", esp_err_to_name(err));
            return send_json_error(req, "500 Internal Server Error", "Failed to set new boot partition");
        }

        ESP_LOGI(TAG, "OTA update complete (%u bytes written to '%s'). Scheduling reboot...",
                 static_cast<unsigned>(total_received), update_partition->label);

        char resp[192]{};
        std::snprintf(
            resp,
            sizeof(resp),
            R"({"ok":true,"partition":"%s","bytes":%u,"message":"OTA success, rebooting"})",
            update_partition->label,
            static_cast<unsigned>(total_received)
        );
        const esp_err_t send_err = send_json_response(req, "200 OK", resp);
        s_pending_reboot.store(true);
        return send_err;
    }
}

bool robot::tasks::connect_wifi()
{
    // Confirm the running OTA partition on first boot after update to prevent bootloader rollback
    mark_ota_partition_valid_if_needed();

    if (std::strlen(ROBOT_WIFI_SSID) == 0)
    {
        ESP_LOGW(TAG, "ROBOT_WIFI_SSID is empty, skipping SoftAP and web_api_task");
        return false;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_t* ap_netif = esp_netif_create_default_wifi_ap();
    if (ap_netif == nullptr)
    {
        ESP_LOGE(TAG, "Failed to create default WiFi SoftAP netif");
        return false;
    }

    const wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (esp_wifi_init(&init_cfg) != ESP_OK)
    {
        ESP_LOGE(TAG, "esp_wifi_init failed, skipping web_api_task");
        esp_netif_destroy_default_wifi(ap_netif);
        return false;
    }

    ESP_ERROR_CHECK(esp_event_handler_instance_register(
        WIFI_EVENT,
        ESP_EVENT_ANY_ID,
        &wifi_event_handler,
        nullptr,
        nullptr
    ));

    wifi_config_t wifi_cfg{};
    const size_t ssid_len = std::min(std::strlen(ROBOT_WIFI_SSID), sizeof(wifi_cfg.ap.ssid) - 1);
    std::memcpy(wifi_cfg.ap.ssid, ROBOT_WIFI_SSID, ssid_len);
    wifi_cfg.ap.ssid_len = static_cast<uint8_t>(ssid_len);
    wifi_cfg.ap.channel = WIFI_AP_CHANNEL;
    wifi_cfg.ap.max_connection = WIFI_AP_MAX_CONN;
    wifi_cfg.ap.beacon_interval = 100;
    wifi_cfg.ap.dtim_period = 1;

    const size_t pass_len = std::strlen(ROBOT_WIFI_PASS);
    if (pass_len == 0)
    {
        wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }
    else if (pass_len < 8)
    {
        ESP_LOGW(TAG, "SoftAP password shorter than 8 chars; falling back to OPEN auth");
        wifi_cfg.ap.authmode = WIFI_AUTH_OPEN;
    }
    else
    {
        std::strncpy(reinterpret_cast<char*>(wifi_cfg.ap.password), ROBOT_WIFI_PASS, sizeof(wifi_cfg.ap.password) - 1);
        wifi_cfg.ap.authmode = WIFI_AUTH_WPA2_PSK;
        wifi_cfg.ap.pmf_cfg.required = false;
    }

    if (esp_wifi_set_mode(WIFI_MODE_AP) != ESP_OK ||
        esp_wifi_set_config(WIFI_IF_AP, &wifi_cfg) != ESP_OK ||
        esp_wifi_start() != ESP_OK)
    {
        ESP_LOGE(TAG, "Failed to start SoftAP '%s', web_api_task will NOT start", ROBOT_WIFI_SSID);
        esp_wifi_deinit();
        esp_netif_destroy_default_wifi(ap_netif);
        return false;
    }

    // Use 20MHz bandwidth & zero modem sleep for clean direct-link RF stability and lowest latency
    esp_wifi_set_bandwidth(WIFI_IF_AP, WIFI_BW20);
    esp_wifi_set_ps(WIFI_PS_NONE);

    esp_netif_ip_info_t ip_info{};
    if (esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK)
    {
        std::snprintf(s_ip_addr_str, sizeof(s_ip_addr_str), IPSTR, IP2STR(&ip_info.ip));
    }

    ESP_LOGI(TAG, "SoftAP '%s' started! Connect laptop WiFi and open gateway IP: %s", ROBOT_WIFI_SSID, s_ip_addr_str);
    return true;
}

[[noreturn]] void robot::tasks::web_api_task(void* pvParameter)
{
    auto* sharing_context = static_cast<sharing_contents*>(pvParameter);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.stack_size = 8192;
    config.task_priority = WEB_API_TASK_PRIORITY;
    config.core_id = 1; // Pin httpd to Core 1 so Core 0 stays dedicated to ControllerTask
    config.max_open_sockets = 7;
    config.max_uri_handlers = 24;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 10;
    config.send_wait_timeout = 5;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_handle_t server = nullptr;
    const esp_err_t start_err = httpd_start(&server, &config);
    if (start_err == ESP_OK)
    {
        s_httpd_server = server;

        const httpd_uri_t ws_route = {
            .uri = "/ws",
            .method = HTTP_GET,
            .handler = ws_handler,
            .user_ctx = sharing_context,
            .is_websocket = true,
            .handle_ws_control_frames = false,
            .supported_subprotocol = nullptr,
        };
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &ws_route));

        const std::array<httpd_uri_t, 14> rest_routes = {
            {
                {
                    .uri = "/api/info",
                    .method = HTTP_GET,
                    .handler = get_info_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/telemetry",
                    .method = HTTP_GET,
                    .handler = get_telemetry_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/pid",
                    .method = HTTP_GET,
                    .handler = get_pid_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/pid",
                    .method = HTTP_PUT,
                    .handler = put_all_pid_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/pid/*",
                    .method = HTTP_PUT,
                    .handler = put_single_pid_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/control/target",
                    .method = HTTP_GET,
                    .handler = get_control_target_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/control/target",
                    .method = HTTP_PUT,
                    .handler = put_control_target_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/control/state",
                    .method = HTTP_GET,
                    .handler = get_control_state_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/control/state",
                    .method = HTTP_PUT,
                    .handler = put_control_state_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/imu/config",
                    .method = HTTP_GET,
                    .handler = get_imu_config_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/imu/config",
                    .method = HTTP_PUT,
                    .handler = put_imu_config_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/imu/reset_ahrs",
                    .method = HTTP_POST,
                    .handler = post_reset_ahrs_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/imu/calibrate",
                    .method = HTTP_POST,
                    .handler = post_calibrate_imu_handler,
                    .user_ctx = sharing_context,
                },
                {
                    .uri = "/api/ota",
                    .method = HTTP_POST,
                    .handler = post_ota_handler,
                    .user_ctx = sharing_context,
                },
            }
        };

        for (const auto& route : rest_routes)
        {
            ESP_ERROR_CHECK(httpd_register_uri_handler(server, &route));
        }

        const httpd_uri_t cors_options_route = {
            .uri = "/*",
            .method = HTTP_OPTIONS,
            .handler = options_handler,
            .user_ctx = nullptr,
        };
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &cors_options_route));

        ESP_LOGI(TAG, "WebSocket & REST server started at ws://%s/ws", s_ip_addr_str);
    }
    else
    {
        ESP_LOGE(TAG, "Failed to start HTTP/WS server: %s", esp_err_to_name(start_err));
    }

    while (true)
    {
        if (s_pending_reboot.load())
        {
            // Allow HTTP 200 response TCP packets to flush before rebooting into new firmware
            vTaskDelay(pdMS_TO_TICKS(800));
            ESP_LOGI(TAG, "Rebooting into updated OTA firmware...");
            esp_restart();
        }

        if (s_httpd_server != nullptr && !s_ota_in_progress.load())
        {
            std::array < int, MAX_HTTPD_CLIENTS > ws_fds{};
            size_t ws_count = 0;
            if (has_active_ws_clients(s_httpd_server, ws_fds.data(), ws_count))
            {
                bool expected = false;
                if (s_ws_work_queued.compare_exchange_strong(expected, true))
                {
                    if (httpd_queue_work(s_httpd_server, ws_broadcast_work_cb, sharing_context) != ESP_OK)
                    {
                        s_ws_work_queued.store(false);
                    }
                }
            }
        }

        const uint32_t interval_ms = s_ws_interval_ms.load();
        vTaskDelay(pdMS_TO_TICKS(interval_ms));
    }
}

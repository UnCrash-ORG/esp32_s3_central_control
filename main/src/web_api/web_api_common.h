#ifndef ROBOT_WEB_API_COMMON_H
#define ROBOT_WEB_API_COMMON_H

#include "include/pid_storage.h"

#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <mutex>

#include "esp_err.h"
#include "esp_http_server.h"

namespace robot::web_api
{
    inline constexpr const char* TAG = "web_api";

    inline constexpr std::array<robot::pid_storage::Controller, 4> MOTOR_CONTROLLERS = {
        robot::pid_storage::Controller::motor1,
        robot::pid_storage::Controller::motor2,
        robot::pid_storage::Controller::motor3,
        robot::pid_storage::Controller::motor4,
    };

    // Shared runtime state across Web API modules
    extern httpd_handle_t g_httpd_server;
    extern std::atomic<bool> g_ota_in_progress;
    extern std::atomic<bool> g_pending_reboot;
    extern std::atomic<bool> g_controller_paused;
    extern char g_ip_addr_str[16];
    extern std::mutex g_pid_mutex;

    inline float safe_float(const float val)
    {
        return std::isfinite(val) ? val : 0.0f;
    }

    int get_connected_client_rssi();

    // CORS & HTTP response helpers
    void set_cors_headers(httpd_req_t * req);
    esp_err_t send_json_response(httpd_req_t* req, const char* status, const char* json_body);
    esp_err_t send_json_error(httpd_req_t* req, const char* status, const char* message);
    bool read_request_body(httpd_req_t* req, char* buf, size_t buf_cap, size_t& out_len);
}

#endif // ROBOT_WEB_API_COMMON_H
